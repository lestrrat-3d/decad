package boredshaft

import "github.com/lestrrat-3d/r3"

// Model is a bored shaft in its own coordinates: the axis is Z and it starts at zero.
type Model struct {
	Radius, Height iv
	Cuts           []Cut
	frame          axes
	scale          float64
}

// Model proves p and reads it in the shaft's coordinates.
func (p Payload) Model() (Model, error) {
	frame, radius, cuts, err := p.cuts()
	if err != nil {
		return Model{}, err
	}
	cu, cv, _, _ := circle(p.Shaft)
	defect, _, _ := lift(p.Shaft, cu, cv)
	return Model{Radius: radius, Height: wide(p.Shaft.Z1-p.Shaft.Z0, 4*defect), Cuts: cuts,
		frame: frame, scale: charge(p.Shaft, frame, radius)}, nil
}

// World is a held point and a bound on its distance from every true point that at encloses.
func (m Model) World(at [3]iv) (r3.Vec, float64) { return m.frame.world(at, m.scale) }
