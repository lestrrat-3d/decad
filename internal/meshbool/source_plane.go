package meshbool

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// SourcePlane is a plane in exact arithmetic that the true piece of a facet
// lies within a stated distance of.
type SourcePlane struct {
	plane slabPlane
	delta float64
	// tilt bounds the sine of the angle between plane and the true plane.
	tilt float64
	// Unproven marks a face whose true piece is not known to lie within delta of plane.
	Unproven bool
}

// SourcePlaneOfFrame is the plane of frame, delta the distance the true piece
// may lie off it.
func SourcePlaneOfFrame(frame r3.Frame, delta float64) (SourcePlane, bool) {
	plane, ok := slabPlaneOf(frame)
	return SourcePlane{plane: plane, delta: delta}, ok && delta >= 0
}

// HoldsCircle reports, exactly, that the circle about center square to axis lies in p, whatever its radius, and that
// the true piece lies on p itself.
func (p SourcePlane) HoldsCircle(center, axis r3.Vec) bool {
	n := p.plane.n
	return p.delta == 0 && proof.DvIsZero(proof.DvCross(n, proof.DyVec(axis))) &&
		proof.DvDot(n, proof.DvSub(proof.DyVec(center), p.plane.o)).IsZero()
}

// SourcePlaneOfCorners is the plane through three held corners of a planar
// face whose true plane passes within each corner's bound of it. reach bounds
// the distance of the true piece from the first corner.
//
// Let P be the plane of the corners, own the largest bound and h the smallest
// height of their triangle. The signed distance from the true plane is affine
// on P and at most own at each corner, so its slope s on P, the sine of the
// angle between the planes, is at most 2·own/h. A true point x has its foot y
// on P within reach of the first corner, so y lies within own + s·reach of the
// true plane, and x within that over cos of the angle of P. For s at most 1/2
// the cosine exceeds 3/4. ok is false for a larger s.
func SourcePlaneOfCorners(corners [3]topo.TrueCorner, reach float64) (SourcePlane, bool) {
	a, b, c := corners[0].At, corners[1].At, corners[2].At
	plane, ok := slabPlaneThrough(a, b, c)
	if !ok || !(reach >= 0) {
		return SourcePlane{}, false
	}
	own := 0.0
	for _, k := range corners {
		if !(k.Bound >= 0) || math.IsInf(k.Bound, 0) {
			return SourcePlane{}, false
		}
		own = max(own, k.Bound)
	}
	longest := 0.0
	for _, e := range [3][2]r3.Vec{{a, b}, {b, c}, {c, a}} {
		longest = max(longest, proofbound.DvLenUpper(proof.DvSub(proof.DyVec(e[1]), proof.DyVec(e[0]))))
	}
	// 1/h is the longest edge over twice the area, the length of plane.n.
	slope := proofbound.ProductUpper(2*own, proofbound.DivUpper(longest, proof.DySqrtDown(plane.nn)))
	if !(slope <= 0.5) {
		return SourcePlane{}, false
	}
	delta := proofbound.DivUpper(proofbound.AbsSumUpper(own, proofbound.ProductUpper(slope, reach)), 0.75)
	return SourcePlane{plane: plane, delta: delta, tilt: slope}, !math.IsInf(delta, 0)
}

// Tilt bounds the sine of the angle between p and the true plane. It is at most 1/2.
func (p SourcePlane) Tilt() float64 { return p.tilt }

// PlaneReading is a SourcePlane in floats, for callers that measure many points: a unit normal and a point of it, each
// component within a few units of rounding, and the distance the SourcePlane states.
type PlaneReading struct {
	Normal, Point r3.Vec
	delta         float64
}

// Reading is p in floats. The normal is divided by its largest component before it is rounded, so no component that counts
// falls below the range of a float.
func (p SourcePlane) Reading() PlaneReading {
	var n, o [3]float64
	largest := new(big.Rat)
	for _, c := range p.plane.n {
		if size := new(big.Rat).Abs(c.Rat()); size.Cmp(largest) > 0 {
			largest = size
		}
	}
	for k := range n {
		n[k], _ = new(big.Rat).Quo(p.plane.n[k].Rat(), largest).Float64()
		o[k], _ = p.plane.o[k].Rat().Float64()
	}
	normal := r3.Vec{X: n[0], Y: n[1], Z: n[2]}
	return PlaneReading{Normal: normal.Scale(1 / normal.Len()), Point: r3.Vec{X: o[0], Y: o[1], Z: o[2]}, delta: p.delta}
}

// OffUpper bounds the distance of v from the true plane, for v whose foot on the plane lies within the reach it was read
// with. The rounding of the point, the difference, the normal and the product stays below 2^-46 of the coordinates' sum:
// each is a few units of 2^-53 on a term no larger than that sum.
func (p PlaneReading) OffUpper(v r3.Vec) float64 {
	size := 0.0
	for _, c := range [6]float64{v.X, v.Y, v.Z, p.Point.X, p.Point.Y, p.Point.Z} {
		size += math.Abs(c)
	}
	return proofbound.AbsSumUpper(p.Normal.Dot(v.Sub(p.Point)), size*0x1p-46, 0x1p-1000, p.delta)
}

// SineLower is a lower bound of the sine of the angle between the true planes of p and q, or zero where none is proven.
// The true planes differ from p and q by angles of at most 2·Tilt, and a sine changes by no more than its angle.
func (p SourcePlane) SineLower(q SourcePlane) float64 {
	s := p.plane.sine(q.plane) * (1 - 0x1p-40)
	if !(s > 0) || math.IsInf(s, 0) {
		return 0
	}
	cross := proof.DvCross(p.plane.n, q.plane.n)
	held := proof.DyOfFinite(s)
	if proof.DyCmp(proof.DyMul(proof.DyMul(held, held), proof.DyMul(p.plane.nn, q.plane.nn)), proof.DvDot(cross, cross)) > 0 {
		return 0
	}
	return max(0, math.Nextafter(s-proofbound.AbsSumUpper(2*p.tilt, 2*q.tilt), math.Inf(-1)))
}

// Moved is p under the exact map v -> v + move + k·(v - mid). The map keeps the
// normal, and stretches the stated distance by no more than 1 + |k|.
func (p SourcePlane) Moved(move, mid r3.Vec, k float64) (SourcePlane, bool) {
	if !finiteVec(move) || !finiteVec(mid) || math.IsNaN(k) || math.IsInf(k, 0) {
		return SourcePlane{}, false
	}
	from := p.plane.o
	p.plane.o = proof.DvAdd(from, proof.DyVec(move))
	if k != 0 {
		p.plane.o = proof.DvAdd(p.plane.o, proof.DvScale(proof.DvSub(from, proof.DyVec(mid)), proof.DyOfFinite(k)))
		p.delta = proofbound.ProductUpper(p.delta, proofbound.AbsSumUpper(1, math.Abs(k)))
	}
	return p, true
}
