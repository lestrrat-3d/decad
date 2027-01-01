// Package toolsite reads an end face of a straight prism in the prism's own coordinates, so a round tool raised on the
// face can be built in those coordinates and placed as the prism is (agent-docs/boss-design.md §2.1).
package toolsite

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// parallelTol is the largest length of a cross product of two unit vectors that names the same line.
const parallelTol = 1e-9

// Site is an end face in record coordinates. The face lies Level along the prism's normal from Frame's plane. Frame
// holds the prism's own origin and the face's axes, Outward is the face's outward unit normal, and Xform places record
// coordinates in the world.
type Site struct {
	Frame   r3.Frame
	Outward r3.Vec
	Level   float64
	Xform   r3.Transform
}

// Cap returns the site of the end face of body's prism whose outward normal in the world is outward. ok is false, and
// the caller reads the face in the world, where body is no straight prism, where the face is no end of it, and where the
// world reading is already the prism's own: a prism in place on a coordinate plane.
func Cap(body *topo.Body, outward r3.Vec) (Site, bool) {
	p, ok := body.Payload.(prismrecord.Payload)
	if !ok || p.Xform == r3.Identity() && axis(p.Frame.U()) && axis(p.Frame.V()) {
		return Site{}, false
	}
	back, err := p.Xform.Inverse()
	if err != nil {
		return Site{}, false
	}
	want, n := back.ApplyDir(outward), p.Frame.N()
	if n.Cross(want).Len() > parallelTol {
		return Site{}, false
	}
	start := n.Dot(want) < 0
	level := p.Z1
	if start {
		level = p.Z0
	}
	own := p
	own.Xform = r3.Identity()
	frame, err := own.CapFrame(level, start)
	if err != nil {
		return Site{}, false
	}
	origin, err := r3.NewFrame(p.Frame.Origin(), frame.U(), frame.V())
	if err != nil {
		return Site{}, false
	}
	site := Site{Frame: origin, Outward: n, Level: level, Xform: p.Xform}
	if start {
		site.Outward = n.Scale(-1)
	}
	// Level is measured along Frame's normal, which the start cap's axes turn against the prism's.
	if origin.N().Dot(n) < 0 {
		site.Level = -level
	}
	return site, true
}

// Pillar returns a round tool's centre in Frame's coordinates and the level its sweep starts from, for the world centre
// at. The sweep starts embed behind the face and runs height + embed out of it. Every number returned is exact: ok is
// false, and the caller reads the face in the world, where the placement turns an axis of Frame off the coordinate axes,
// or where the centre, the start level or the sweep's length is no float. A rounded one of them is taken as stated and
// moves the tool with no bound on it.
func (s Site) Pillar(at r3.Vec, embed, height float64) (float64, float64, float64, bool) {
	u, v, ok := s.centre(at)
	if !ok {
		return 0, 0, 0, false
	}
	// Outward is Frame's normal or its opposite.
	behind := embed
	if s.Outward.Dot(s.Frame.N()) < 0 {
		behind = -embed
	}
	start := s.Level - behind
	if !exactSum(s.Level, -behind, start) || !exactSum(height, embed, height+embed) {
		return 0, 0, 0, false
	}
	return u, v, start, true
}

// centre solves at = Xform(origin + u U + v V + Level N) for u and v in rationals. at's offset along the face's normal
// is not read.
func (s Site) centre(at r3.Vec) (float64, float64, bool) {
	// A placement's columns are the images of the coordinate axes, which ApplyDir returns unrounded.
	cols := [3]r3.Vec{
		s.Xform.ApplyDir(r3.Vec{X: 1}), s.Xform.ApplyDir(r3.Vec{Y: 1}), s.Xform.ApplyDir(r3.Vec{Z: 1}),
	}
	// turned is the placement's matrix applied to p, with no rounding.
	turned := func(p [3]*big.Rat) [3]*big.Rat {
		out := [3]*big.Rat{new(big.Rat), new(big.Rat), new(big.Rat)}
		for i, c := range cols {
			for j, x := range rats(c) {
				out[j].Add(out[j], x.Mul(x, p[i]))
			}
		}
		return out
	}
	u, v, n := turned(rats(s.Frame.U())), turned(rats(s.Frame.V())), turned(rats(s.Frame.N()))
	if !signedAxis(u) || !signedAxis(v) || !signedAxis(n) {
		return 0, 0, false
	}
	// d is at less the world image of the face frame's own origin.
	origin, level := rats(s.Frame.Origin()), new(big.Rat).SetFloat64(s.Level)
	for i, x := range rats(s.Frame.N()) {
		origin[i].Add(origin[i], x.Mul(x, level))
	}
	d := rats(at)
	for i, x := range turned(origin) {
		d[i].Sub(d[i], x)
		d[i].Sub(d[i], new(big.Rat).SetFloat64(component(s.Xform.Translation(), i)))
	}
	dot := func(axis [3]*big.Rat) (float64, bool) {
		sum := new(big.Rat)
		for i := range d {
			sum.Add(sum, new(big.Rat).Mul(axis[i], d[i]))
		}
		return sum.Float64()
	}
	x, exactX := dot(u)
	y, exactY := dot(v)
	return x, y, exactX && exactY
}

// rats returns v's components as rationals. A record, a placement and a site's centre are all finite.
func rats(v r3.Vec) [3]*big.Rat {
	var out [3]*big.Rat
	for i := range out {
		out[i] = new(big.Rat).SetFloat64(component(v, i))
	}
	return out
}

func component(v r3.Vec, i int) float64 { return [3]float64{v.X, v.Y, v.Z}[i] }

// signedAxis reports whether v is a coordinate axis or its opposite, exactly.
func signedAxis(v [3]*big.Rat) bool {
	zeros, units := 0, 0
	for _, x := range v {
		switch {
		case x.Sign() == 0:
			zeros++
		case x.IsInt() && x.Num().CmpAbs(big.NewInt(1)) == 0:
			units++
		}
	}
	return zeros == 2 && units == 1
}

// exactSum reports whether sum is a + b with no rounding.
func exactSum(a, b, sum float64) bool {
	x, y, z := new(big.Rat).SetFloat64(a), new(big.Rat).SetFloat64(b), new(big.Rat).SetFloat64(sum)
	return x != nil && y != nil && z != nil && x.Add(x, y).Cmp(z) == 0
}

// axis reports whether v lies exactly along a coordinate axis.
func axis(v r3.Vec) bool {
	return v.X == 0 && v.Y == 0 || v.Y == 0 && v.Z == 0 || v.Z == 0 && v.X == 0
}
