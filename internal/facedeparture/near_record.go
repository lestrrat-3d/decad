package facedeparture

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stitchflux"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// recordGap adds up how far a tag lies off a record, every term an upper bound in millimetres.
type recordGap struct {
	origin proofbound.IvVec3
	axis   proofbound.IvVec3
	defect *big.Rat
	sum    *big.Rat
}

// recordGapOf bounds, in millimetres, how far the curved tag of f lies from the wall its revolve record sweeps, over
// the recorded run. A turn or a mirror rounds the tag, and the record keeps the exact image
// (agent-docs/step-export-design.md "Geometry contract"). ok is false for a cap of a partial sweep.
//
// The record's basis G is the image of an orthonormal frame under a placement held in floats. With e the sum of the
// magnitudes of GᵀG − I and e < 1, an orthonormal frame R lies within e of G, so the recorded surface lies within e·D of
// the true surface of revolution about R's third axis, D bounding a point's distance from the record's origin. Turning
// that axis onto the tag's moves a point at distance d from the turning centre by at most d times the chord between them.
func recordGapOf(f *topo.Face) (float64, bool) {
	r := f.Denoted
	if r == nil || !r.Valid || r.Cap {
		return 0, false
	}
	g := recordGap{origin: r.Origin, axis: r.Basis[2], defect: new(big.Rat), sum: new(big.Rat)}
	for i := range 3 {
		for j := range 3 {
			dot := proofbound.IvVec3Dot(r.Basis[i], r.Basis[j])
			if i == j {
				dot = proofbound.IntervalSub(dot, proofbound.PointInterval(big.NewRat(1, 1)))
			}
			g.defect.Add(g.defect, proofbound.IntervalAbsUpper(dot))
		}
	}
	if g.defect.Cmp(big.NewRat(1, 2)) >= 0 {
		return 0, false
	}
	ok := false
	switch s := f.Surface.(type) {
	case surfacegeom.Torus:
		major, okMajor := stitchflux.RatMillimetres(s.Major)
		minor, okMinor := stitchflux.RatMillimetres(s.Minor)
		if !r.Circular || !okMajor || !okMinor {
			return 0, false
		}
		reach := new(big.Rat).Add(major, minor)
		g.length(r.Centre[1], major)
		g.length(r.Radius, minor)
		ok = g.point(s.Center, r.Centre[0]) && g.tilt(s.Axis, reach)
		g.stretch(r.Centre[0], reach)
	case surfacegeom.Sphere:
		radius, okRadius := stitchflux.RatMillimetres(s.Radius)
		if !r.Circular || !okRadius {
			return 0, false
		}
		g.length(r.Centre[1], new(big.Rat))
		g.length(r.Radius, radius)
		ok = g.point(s.Center, r.Centre[0])
		g.stretch(r.Centre[0], radius)
	case surfacegeom.Cylinder:
		radius, okRadius := stitchflux.RatMillimetres(s.Radius)
		if r.Circular || !okRadius || len(r.Ends) == 0 {
			return 0, false
		}
		ok = g.wall(r.Ends, s.Origin, s.Axis, radius)
	case surfacegeom.Cone:
		if r.Circular || len(r.Ends) == 0 {
			return 0, false
		}
		ok = g.cone(r.Ends, s)
	}
	return ratUp(g.sum), ok
}

// length charges the gap between a recorded length and the tag's.
func (g *recordGap) length(recorded proofbound.RatInterval, tag *big.Rat) {
	g.sum.Add(g.sum, proofbound.IntervalAbsUpper(proofbound.IntervalSub(recorded, proofbound.PointInterval(tag))))
}

// stretch charges the frame defect over a surface that keeps within reach of the axis point at z.
func (g *recordGap) stretch(z proofbound.RatInterval, reach *big.Rat) {
	d := new(big.Rat).Add(proofbound.IntervalAbsUpper(z), reach)
	g.sum.Add(g.sum, d.Mul(d, g.defect))
}

// at is the recorded axis point at z.
func (g *recordGap) at(z proofbound.RatInterval) proofbound.IvVec3 {
	return proofbound.IvVec3Add(g.origin, proofbound.IvVec3Mul(g.axis, z))
}

// point charges the distance between a held point and the recorded axis point at z.
func (g *recordGap) point(held r3.Vec, z proofbound.RatInterval) bool {
	p, ok := proofbound.IvVec3Of(held)
	if ok {
		g.sum.Add(g.sum, normUpper(proofbound.IvVec3Sub(g.at(z), p)))
	}
	return ok
}

// tilt charges the turn between a held axis and the recorded one, whichever way the held one runs, over reach.
func (g *recordGap) tilt(held r3.Vec, reach *big.Rat) bool {
	a, ok := proofbound.IvVec3Of(held)
	if !ok {
		return false
	}
	chord := normUpper(proofbound.IvVec3Sub(a, g.axis))
	if back := normUpper(proofbound.IvVec3Add(a, g.axis)); back.Cmp(chord) < 0 {
		chord = back
	}
	one := proofbound.PointInterval(big.NewRat(1, 1))
	chord.Add(chord, proofbound.IntervalAbsUpper(proofbound.IntervalSub(proofbound.IvVec3NormSq(a), one)))
	chord.Add(chord, g.defect)
	g.sum.Add(g.sum, chord.Mul(chord, reach))
	return true
}

// wall charges a cylinder: both ends of every recorded run against the tag's radius, and the recorded axis there
// against the tag's line.
func (g *recordGap) wall(ends [][2][2]proofbound.RatInterval, origin, axis r3.Vec, radius *big.Rat) bool {
	o, okOrigin := proofbound.IvVec3Of(origin)
	a, okAxis := proofbound.IvVec3Of(axis)
	if !okOrigin || !okAxis || !g.tilt(axis, radius) {
		return false
	}
	for _, run := range ends {
		for _, end := range run {
			g.length(end[1], radius)
			// tilt has charged how far a is from unit length, and it is far below a half here.
			off := normUpper(proofbound.IvVec3Cross(proofbound.IvVec3Sub(g.at(end[0]), o), a))
			g.sum.Add(g.sum, off.Mul(off, big.NewRat(2, 1)))
			g.stretch(end[0], radius)
		}
	}
	return true
}

// cone charges a cone: at both ends of every recorded run, the recorded radius against the tag's at that height and the
// recorded axis there against the tag's line. A run that ends in its tip also moves the tip along the axis, by what the radius
// there misses over the slope. The slope's enclosure keeps clear of zero, and no recorded end lies past the tag's tip by
// more than is charged.
func (g *recordGap) cone(ends [][2][2]proofbound.RatInterval, s surfacegeom.Cone) bool {
	o, okOrigin := proofbound.IvVec3Of(s.Origin)
	a, okAxis := proofbound.IvVec3Of(s.Axis)
	radius, okRadius := stitchflux.RatMillimetres(s.Radius)
	angle, err := s.HalfAngle.In(units.Radian)
	held := new(big.Rat).SetFloat64(angle)
	if !okOrigin || !okAxis || !okRadius || err != nil || held == nil || held.Sign() <= 0 {
		return false
	}
	slope, ok := proofbound.RadTanSpan(proofbound.PointInterval(held))
	if !ok || slope.Lo.Sign() <= 0 {
		return false
	}
	reach := new(big.Rat)
	for _, run := range ends {
		for _, end := range run {
			at := proofbound.IvVec3Sub(g.at(end[0]), o)
			height := proofbound.IvVec3Dot(at, a)
			tag := proofbound.IntervalAdd(proofbound.PointInterval(radius), proofbound.IntervalMul(height, slope))
			miss := proofbound.IntervalAbsUpper(proofbound.IntervalSub(end[1], tag))
			g.sum.Add(g.sum, miss)
			if end[1].Lo.Sign() <= 0 && end[1].Hi.Sign() >= 0 {
				g.sum.Add(g.sum, miss.Quo(miss, slope.Lo))
			}
			off := normUpper(proofbound.IvVec3Cross(at, a))
			g.sum.Add(g.sum, off.Mul(off, big.NewRat(2, 1)))
			rho := proofbound.IntervalAbsUpper(end[1])
			g.stretch(end[0], rho)
			if rho.Cmp(reach) > 0 {
				reach = rho
			}
		}
	}
	return g.tilt(s.Axis, reach)
}

// normUpper bounds a vector's length by the sum of its coordinates' magnitudes.
func normUpper(v proofbound.IvVec3) *big.Rat {
	sum := new(big.Rat)
	for _, c := range v {
		sum.Add(sum, proofbound.IntervalAbsUpper(c))
	}
	return sum
}
