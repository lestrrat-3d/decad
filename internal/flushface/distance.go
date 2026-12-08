package flushface

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// apartBeyond reports whether the exact distance between the held part and the held edge e, projected to the plane
// that drops axis, exceeds pad. The part is the point box[0] when seg is nil, else the edge seg. Projection never
// lengthens a distance, so the projected distance bounds the true one from below, as the box gap does
// (agent-docs/flush-contact-design.md §4.4.1). A non-finite pad answers false.
func apartBeyond(budget *proofbound.WorkBudget, box [2]r3.Vec, seg, e *Edge, axis int, pad float64) (bool, error) {
	padRat := new(big.Rat)
	if padRat.SetFloat64(pad) == nil {
		return false, nil
	}
	if err := budget.Step(); err != nil {
		return false, err
	}
	c, d := rat2(e.A, axis), rat2(e.B, axis)
	var d2 *big.Rat
	if seg == nil {
		d2 = pointSegDist2(rat2(box[0], axis), c, d)
	} else {
		d2 = segSegDist2(rat2(seg.A, axis), rat2(seg.B, axis), c, d)
	}
	return d2.Cmp(new(big.Rat).Mul(padRat, padRat)) > 0, nil
}

// pointSegDist2 is the exact squared distance from p to the segment (c, d).
func pointSegDist2(p, c, d rv) *big.Rat {
	v, w := sub(d, c), sub(p, c)
	vv := dot2(v, v)
	if vv.Sign() == 0 {
		return dot2(w, w)
	}
	t := new(big.Rat).Quo(dot2(w, v), vv)
	switch {
	case t.Sign() < 0:
		t.SetInt64(0)
	case t.Cmp(big.NewRat(1, 1)) > 0:
		t.SetInt64(1)
	}
	off := rv{
		new(big.Rat).Sub(w[0], new(big.Rat).Mul(t, v[0])),
		new(big.Rat).Sub(w[1], new(big.Rat).Mul(t, v[1])),
	}
	return dot2(off, off)
}

// segSegDist2 is the exact squared distance between the segments (a, b) and (c, d): zero when they meet, else the
// least squared distance from an end of one to the other.
func segSegDist2(a, b, c, d rv) *big.Rat {
	o1, o2 := orient(c, d, a).Sign(), orient(c, d, b).Sign()
	o3, o4 := orient(a, b, c).Sign(), orient(a, b, d).Sign()
	if o1*o2 <= 0 && o3*o4 <= 0 && (o1 != 0 || o2 != 0 || o3 != 0 || o4 != 0) {
		return new(big.Rat)
	}
	best := pointSegDist2(a, c, d)
	for _, q := range []*big.Rat{pointSegDist2(b, c, d), pointSegDist2(c, a, b), pointSegDist2(d, a, b)} {
		if q.Cmp(best) < 0 {
			best = q
		}
	}
	return best
}
