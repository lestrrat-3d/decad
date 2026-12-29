package meshbool

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// sunkFace reports whether face f, source s of operand k of a Union, has a true plane P that lies strictly past the plane Q
// of side, by at most the returned distance, and operand k holds all of the other operand between Q and P
// (agent-docs/coplanar-contact-design.md §20.4). f's held corners lie in Q, and cb is the other operand's cap on Q. The
// Union is then the one with the other operand cut off at P, which touches operand k there.
//
// The proof asks that no other face of operand k comes near the box of cb's held face: near that box operand k's boundary is f
// alone, so the operand fills the side of P under it.
func (ff *FlushFaces) sunkFace(k int, cb, side CapSide, s int, f *flushFace) (float64, bool, error) {
	op, other := ff.ops[k], ff.ops[1-k]
	drawn := f.source.DrawnPlane()
	if !ff.union || drawn == nil || f.source.DenotationMayDiffer {
		return 0, false, nil
	}
	o, n, ok := drawn.At()
	if !ok || !ratIsZero(ratCross(n, side.N)) {
		return 0, false, nil
	}
	off := ratDot(side.N, ratSub(o, side.O))
	if off.Sign() <= 0 {
		return 0, false, nil // a gap, or a plane the side already holds
	}
	eps, ok := distanceUp(off, ratDot(side.N, side.N))
	if !ok {
		return 0, false, nil
	}
	if carrier, err := op.carrierOf(ff.budget, f); err != nil || !carrier {
		return 0, false, err
	}
	for _, t := range f.facets {
		if op.bm.FacetBound[t] < eps {
			return 0, false, nil // the held face's own bound must reach its true plane
		}
	}
	// The prism must reach past P: one that ends before it lies wholly inside operand k, and its far cap would stay in the
	// held Union as a face the true one does not have.
	if past, err := other.farCapBelow(ff.budget, cb.Face, CapSide{O: o, N: cb.N}); err != nil || !past {
		return 0, false, err
	}
	y, ok := other.srcOf(cb.Face)
	if !ok {
		return 0, false, nil
	}
	box, first := [2]r3.Vec{}, true
	reach := 0.0
	for _, t := range other.facetsOf[y] {
		reach = max(reach, other.bm.FacetBound[t])
		for _, v := range other.bm.Tris[t] {
			p := other.bm.Verts[v]
			if first {
				box, first = [2]r3.Vec{p, p}, false
			}
			box[0] = r3.Vec{X: min(box[0].X, p.X), Y: min(box[0].Y, p.Y), Z: min(box[0].Z, p.Z)}
			box[1] = r3.Vec{X: max(box[1].X, p.X), Y: max(box[1].Y, p.Y), Z: max(box[1].Z, p.Z)}
		}
	}
	near := proofbound.AbsSumUpper(reach, proofbound.ProductUpper(4, eps))
	for t, src := range op.bm.Src {
		if err := ff.budget.Step(); err != nil {
			return 0, false, err
		}
		if src == s {
			continue
		}
		g := op.head(src)
		if g == nil || g.source == nil {
			return 0, false, nil
		}
		delta, stated := FaceGateDelta(op.m, op.bm.FaceSurface, g.source)
		slack := proofbound.AbsSumUpper(near, max(delta, op.bm.FacetBound[t]))
		slack = proofbound.AbsSumUpper(slack, proofbound.ProductUpper(slack, 1e-9))
		if !stated || proofbound.IsNonFinite(slack) || BoxesWithin(op.bm.Boxes[t], box, slack) {
			return 0, false, nil
		}
	}
	return eps, true, nil
}

// farCapBelow reports whether near is a cap of a straight prism whose other cap lies strictly below the plane of side: every
// held corner of that cap by more than the cap's bound.
func (op *flushOperand) farCapBelow(budget *proofbound.WorkBudget, near *topo.Face, side CapSide) (bool, error) {
	token, ok := near.PrismConstruction()
	if !ok {
		return false, nil
	}
	far := topo.PrismFaceCapEnd
	switch kind, _, _ := token.Place(); kind {
	case topo.PrismFaceCapStart:
	case topo.PrismFaceCapEnd:
		far = topo.PrismFaceCapStart
	default:
		return false, nil
	}
	for _, s := range op.sourceOrder() {
		f := op.head(s)
		if f == nil || f.source == nil || f.source.Body != near.Body {
			continue
		}
		if t, ok := f.source.PrismConstruction(); ok {
			if kind, _, _ := t.Place(); kind == far {
				return op.clearBelow(budget, side, s)
			}
		}
	}
	return false, nil
}

// distanceUp is a float at least off/sqrt(norm2), for off and norm2 above 0.
func distanceUp(off, norm2 *big.Rat) (float64, bool) {
	q := new(big.Rat).Quo(new(big.Rat).Mul(off, off), norm2)
	f, _ := q.Float64()
	d := math.Sqrt(f)
	for range 64 {
		if proofbound.IsNonFinite(d) {
			return 0, false
		}
		if r := new(big.Rat).SetFloat64(d); d > 0 && new(big.Rat).Mul(r, r).Cmp(q) >= 0 {
			return d, true
		}
		d = math.Nextafter(d, math.Inf(1))
	}
	return 0, false
}
