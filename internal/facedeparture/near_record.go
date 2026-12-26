package facedeparture

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stitchflux"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// recordGapMax is the most, in millimetres, by which a full revolve face's tag may lie off its record and still be
// written as the surface. A turn or a mirror rounds the tag, and the record keeps the exact image
// (agent-docs/step-export-design.md "Geometry contract").
const recordGapMax = 1e-11

// recordGap adds up how far a tag lies off a record, every term an upper bound in millimetres.
type recordGap struct {
	origin proofbound.IvVec3
	axis   proofbound.IvVec3
	defect *big.Rat
	sum    *big.Rat
}

// tagNearRecord reports whether f, a full wall or flat end of a revolve, lies within recordGapMax of its record's
// surface, a flat or cylindrical one with its circular rims. It is false for a cap of a partial sweep and for a Cone (WrittenConeOf).
//
// The record's basis G is the image of an orthonormal frame under a placement held in floats. With e the sum of the
// magnitudes of GᵀG − I and e < 1, an orthonormal frame R lies within e of G, so the recorded surface lies within e·D of
// the true surface of revolution about R's third axis, D bounding a point's distance from the record's origin. Turning
// that axis onto the tag's moves a point at distance d from the turning centre by at most d times the chord between them.
func tagNearRecord(f *topo.Face) bool {
	r := f.Denoted
	if r == nil || !r.Valid || r.Cap {
		return false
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
		return false
	}
	ok := false
	switch s := f.Surface.(type) {
	case surfacegeom.Torus:
		major, okMajor := stitchflux.RatMillimetres(s.Major)
		minor, okMinor := stitchflux.RatMillimetres(s.Minor)
		if !r.Circular || !okMajor || !okMinor {
			return false
		}
		reach := new(big.Rat).Add(major, minor)
		g.length(r.Centre[1], major)
		g.length(r.Radius, minor)
		ok = g.point(s.Center, r.Centre[0]) && g.tilt(s.Axis, reach)
		g.stretch(r.Centre[0], reach)
	case surfacegeom.Sphere:
		radius, okRadius := stitchflux.RatMillimetres(s.Radius)
		if !r.Circular || !okRadius {
			return false
		}
		g.length(r.Centre[1], new(big.Rat))
		g.length(r.Radius, radius)
		ok = g.point(s.Center, r.Centre[0])
		g.stretch(r.Centre[0], radius)
	case surfacegeom.Cylinder:
		radius, okRadius := stitchflux.RatMillimetres(s.Radius)
		if r.Circular || !okRadius || len(r.Ends) == 0 {
			return false
		}
		ok = g.wall(r.Ends, s.Origin, s.Axis, radius) && rimsNearRecord(f, g, r.Ends)
	case surfacegeom.Plane:
		if r.Circular || len(r.Ends) == 0 {
			return false
		}
		ok = g.flat(r.Ends, s.Frame) && rimsNearRecord(f, g, r.Ends)
	}
	return ok && g.sum.Cmp(new(big.Rat).SetFloat64(recordGapMax)) <= 0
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

// flat charges a plane: the recorded axis point of every end against the tag, and the turn between the two over the
// widest end.
func (g *recordGap) flat(ends [][2][2]proofbound.RatInterval, frame r3.Frame) bool {
	o, okOrigin := proofbound.IvVec3Of(frame.Origin())
	n, okNormal := proofbound.IvVec3Of(frame.N())
	if !okOrigin || !okNormal {
		return false
	}
	reach := new(big.Rat)
	for _, run := range ends {
		for _, end := range run {
			if rho := proofbound.IntervalAbsUpper(end[1]); rho.Cmp(reach) > 0 {
				reach = rho
			}
		}
	}
	for _, run := range ends {
		for _, end := range run {
			off := proofbound.IntervalAbsUpper(proofbound.IvVec3Dot(proofbound.IvVec3Sub(g.at(end[0]), o), n))
			g.sum.Add(g.sum, off.Mul(off, big.NewRat(2, 1)))
			g.stretch(end[0], reach)
		}
	}
	return g.tilt(frame.N(), reach)
}

// rimsNearRecord reports whether every full circle that bounds f lies within recordGapMax of a recorded end's.
func rimsNearRecord(f *topo.Face, g recordGap, ends [][2][2]proofbound.RatInterval) bool {
	for _, loop := range f.Loops {
		for _, ce := range loop.CoEdges {
			rim, ok := ce.Edge.Curve.(surfacegeom.Circle3)
			if !ok {
				continue
			}
			if !g.nearEnd(rim, ends) {
				return false
			}
		}
	}
	return true
}

func (g recordGap) nearEnd(rim surfacegeom.Circle3, ends [][2][2]proofbound.RatInterval) bool {
	radius, ok := stitchflux.RatMillimetres(rim.Radius)
	if !ok {
		return false
	}
	ceiling := new(big.Rat).SetFloat64(recordGapMax)
	for _, run := range ends {
		for _, end := range run {
			gap := recordGap{origin: g.origin, axis: g.axis, defect: g.defect, sum: new(big.Rat)}
			gap.length(end[1], radius)
			gap.stretch(end[0], radius)
			if gap.point(rim.Center, end[0]) && gap.tilt(rim.Axis, radius) && gap.sum.Cmp(ceiling) <= 0 {
				return true
			}
		}
	}
	return false
}

// normUpper bounds a vector's length by the sum of its coordinates' magnitudes.
func normUpper(v proofbound.IvVec3) *big.Rat {
	sum := new(big.Rat)
	for _, c := range v {
		sum.Add(sum, proofbound.IntervalAbsUpper(c))
	}
	return sum
}
