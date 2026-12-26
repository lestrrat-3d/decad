package boredshaft

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/r3"
)

// Model is a bored shaft in its own coordinates: the axis is Z and it starts at zero.
type Model struct {
	Radius, Height iv
	Cuts           []Cut
	frame          axes
	scale          float64
	flats          []flat
}

// Model proves p and reads it in the shaft's coordinates.
func (p Payload) Model() (Model, error) {
	// The mesh of a bored pipe is the Boolean's: a model states one wall only.
	if p.tube != nil {
		return Model{}, errMiss
	}
	return p.model()
}

// model is Model of the outer wall, which of a pipe states the bores as they cross that wall.
func (p Payload) model() (Model, error) {
	frame, radius, cuts, err := p.cuts()
	if err != nil {
		return Model{}, err
	}
	s, _ := seatOf(p.Shaft)
	flats := flatsOf(nil, p.Shaft)
	for _, t := range p.Tools {
		flats = flatsOf(flats, t.Prism)
	}
	return Model{Radius: radius, Height: s.height, Cuts: cuts, frame: frame, scale: charge(p.Shaft, frame, radius), flats: flats}, nil
}

// Wall is the wall that p's bores cross among the faces of a larger solid. ok is false where p's shaft is the whole solid.
func (p Payload) Wall() (face int, ok bool) {
	if p.host == nil {
		return 0, false
	}
	return p.host.wall, true
}

// Local is the place of the world point p in the shaft's coordinates, to rounding.
func (m Model) Local(p r3.Vec) r3.Vec {
	d := p.Sub(m.frame.Origin)
	return r3.NewVec(d.Dot(m.frame.X), d.Dot(m.frame.Y), d.Dot(m.frame.Z))
}

// World is a held point and a bound on its distance from every true point that at encloses.
func (m Model) World(at [3]iv) (r3.Vec, float64) { return m.frame.world(at, m.scale) }

// OnEnd is World for a point of a flat end. Where that end lies across one of the world's axes the held point has the
// coordinate that the bar's own record holds there, so a flat face of a later operand can lie in exactly the same plane.
func (m Model) OnEnd(at [3]iv) (r3.Vec, float64) {
	held, moved := m.World(at)
	c := [3]float64{held.X, held.Y, held.Z}
	for _, f := range m.flats {
		if off := math.Abs(c[f.axis] - f.at); off <= moved {
			c[f.axis] = f.at
			return r3.NewVec(c[0], c[1], c[2]), intervaljet.Up(moved + off)
		}
	}
	return held, moved
}

// flat is an end of a bar that lies across a world axis, at the coordinate at.
type flat struct {
	axis int
	at   float64
}

// flatsOf adds the two ends of pp to flats, where its axis is exactly one of the world's.
func flatsOf(flats []flat, pp prismrecord.Payload) []flat {
	u, v := pp.Dir(1, 0, 0), pp.Dir(0, 1, 0)
	across := [3]bool{u.X == 0 && v.X == 0, u.Y == 0 && v.Y == 0, u.Z == 0 && v.Z == 0}
	for axis, ok := range across {
		if !ok {
			continue
		}
		for _, z := range [2]float64{pp.Z0, pp.Z1} {
			o := pp.Point(0, 0, z)
			flats = append(flats, flat{axis: axis, at: [3]float64{o.X, o.Y, o.Z}[axis]})
		}
	}
	return flats
}
