package meshbool

import (
	"math"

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
}

// SourcePlaneOfFrame is the plane of frame, delta the distance the true piece
// may lie off it.
func SourcePlaneOfFrame(frame r3.Frame, delta float64) (SourcePlane, bool) {
	plane, ok := slabPlaneOf(frame)
	return SourcePlane{plane: plane, delta: delta}, ok && delta >= 0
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
	return SourcePlane{plane: plane, delta: delta}, !math.IsInf(delta, 0)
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
