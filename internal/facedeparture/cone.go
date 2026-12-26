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

// coneDepartureMax is the most, in millimetres, by which a written cone may lie
// off the recorded one. No float half-angle equals a recorded slope, so a turned
// cone always departs by a little (agent-docs/step-export-design.md "Geometry
// contract").
const coneDepartureMax = 1e-11

// WrittenCone is a full turned cone wall as a file can state it: placed at the
// centre of one recorded rim with that rim's radius, both exact, and the tag's
// own axis and half-angle. The recorded wall lies within coneDepartureMax of it.
type WrittenCone struct {
	Cone surfacegeom.Cone
	// Tip is the recorded tip, exact, where Pointed.
	Tip     r3.Vec
	Pointed bool
}

// ConeReader is WrittenConeOf for a decad.Face, installed by the root package at
// load time as Reader is.
var ConeReader func(face any) (WrittenCone, bool)

// StatedCone is WrittenConeOf for face, a decad.Face. It answers false before the
// root package has installed ConeReader.
func StatedCone(face any) (WrittenCone, bool) {
	if ConeReader == nil {
		return WrittenCone{}, false
	}
	return ConeReader(face)
}

// WrittenConeOf reads f as a WrittenCone. f must be a full straight wall of a
// revolve record that states no departure, bounded by one circle and a tip or by
// two circles, each a rim of the record with an exact start vertex.
//
// The recorded and the written wall start on the placement rim and are matched
// end to end. With r0 the radius there, h the exact height of the other end along
// the axis and T the tangent of the held half-angle, points of equal height lie
// at most |r0 + h·T − r1| apart, r1 the radius at the other end. A pointed wall
// also moves its tip along the axis, by |h + r0/T|. Both must keep within
// coneDepartureMax at the worse end of T's enclosure.
func WrittenConeOf(f *topo.Face) (WrittenCone, bool) {
	tag, ok := f.Surface.(surfacegeom.Cone)
	if !ok || f.Denoted == nil || f.NormalBound != 0 || f.HeldNormalBound != 0 || f.AxialDelta != 0 ||
		f.ExtentDelta != 0 || len(f.Loops) == 0 || len(f.Loops) > 2 {
		return WrittenCone{}, false
	}
	var rims []surfacegeom.Circle3
	tagged := stitchflux.TaggedFace{Denoted: f.Denoted, Surface: tag}
	for _, loop := range f.Loops {
		if len(loop.CoEdges) != 1 {
			return WrittenCone{}, false
		}
		e := loop.CoEdges[0].Edge
		rim, ok := e.Curve.(surfacegeom.Circle3)
		if !ok || e.Start == nil || e.Start.Bound.Mag() != 0 {
			return WrittenCone{}, false
		}
		rims = append(rims, rim)
		tagged.Curves = append(tagged.Curves, rim)
	}
	// The record's meridian lines meet in one tip, its axis is the tag's, and its rims are the circles.
	if !stitchflux.TagIsDenoted(tagged) {
		return WrittenCone{}, false
	}
	ex, ok := stitchflux.ExactRevolveOf(*f.Denoted)
	if !ok {
		return WrittenCone{}, false
	}
	near, ok := endAtRim(ex, rims[0])
	if !ok {
		return WrittenCone{}, false
	}
	out := WrittenCone{Pointed: len(rims) == 1}
	var far [2]*big.Rat
	if out.Pointed {
		if far, ok = endOnAxis(ex); ok {
			out.Tip, ok = ex.FloatAxisPoint(far[0])
		}
	} else {
		far, ok = endAtRim(ex, rims[1])
	}
	if !ok || !endsBetween(ex, near[0], far[0]) {
		return WrittenCone{}, false
	}
	// The tag's axis is the record's or its negation, and the radius grows along it.
	h := new(big.Rat).Sub(far[0], near[0])
	if !ex.SameAxis(tag.Axis) {
		h.Neg(h)
	}
	if !conesAgree(tag.HalfAngle, near[1], far[1], h, out.Pointed) {
		return WrittenCone{}, false
	}
	out.Cone = surfacegeom.Cone{Origin: rims[0].Center, Axis: tag.Axis, Radius: rims[0].Radius, HalfAngle: tag.HalfAngle}
	return out, true
}

// conesAgree is WrittenConeOf's comparison: r0 and r1 are the recorded radii at
// the placement rim and at height h, zero at a tip.
func conesAgree(halfAngle units.Value, r0, r1, h *big.Rat, pointed bool) bool {
	held, err := halfAngle.In(units.Radian)
	if err != nil {
		return false
	}
	angle := new(big.Rat).SetFloat64(held)
	if angle == nil || angle.Sign() <= 0 || r0.Sign() <= 0 || h.Sign() == 0 {
		return false
	}
	tan, ok := proofbound.RadTanSpan(proofbound.PointInterval(angle))
	if !ok || tan.Lo.Sign() <= 0 {
		return false
	}
	ceiling := new(big.Rat).SetFloat64(coneDepartureMax)
	within := func(x *big.Rat) bool { return new(big.Rat).Abs(x).Cmp(ceiling) <= 0 }
	for _, t := range []*big.Rat{tan.Lo, tan.Hi} {
		written := new(big.Rat).Add(r0, new(big.Rat).Mul(h, t))
		if !within(new(big.Rat).Sub(written, r1)) {
			return false
		}
		if pointed && !within(new(big.Rat).Add(h, new(big.Rat).Quo(r0, t))) {
			return false
		}
		// A frustum's written wall must stop short of the written tip.
		if !pointed && (written.Sign() <= 0 || r1.Sign() <= 0) {
			return false
		}
	}
	return true
}

// endAtRim is the recorded meridian end, height and radius, whose circle rim is.
func endAtRim(ex stitchflux.ExactRevolve, rim surfacegeom.Circle3) ([2]*big.Rat, bool) {
	radius, ok := stitchflux.RatMillimetres(rim.Radius)
	if !ok {
		return [2]*big.Rat{}, false
	}
	for _, seg := range ex.Ends {
		for _, end := range seg {
			if end[1].Cmp(radius) == 0 && ex.AtAxis(rim.Center, end[0]) {
				return end, true
			}
		}
	}
	return [2]*big.Rat{}, false
}

// endOnAxis is the recorded meridian end of radius zero.
func endOnAxis(ex stitchflux.ExactRevolve) ([2]*big.Rat, bool) {
	for _, seg := range ex.Ends {
		for _, end := range seg {
			if end[1].Sign() == 0 {
				return end, true
			}
		}
	}
	return [2]*big.Rat{}, false
}

// endsBetween reports whether every recorded end lies between the heights a and b.
func endsBetween(ex stitchflux.ExactRevolve, a, b *big.Rat) bool {
	for _, seg := range ex.Ends {
		for _, end := range seg {
			if end[0].Cmp(a)*end[0].Cmp(b) > 0 {
				return false
			}
		}
	}
	return true
}
