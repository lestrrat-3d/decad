package helicalsweep

import (
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	b "github.com/lestrrat-3d/decad/internal/proofbound"
)

// ringTable multiplies a vector by one factor per ring position. Many factors
// of a ring are equal or equal with the opposite sign, so each size needs one
// product.
type ringTable struct {
	factors []b.RatInterval
	// source is the earliest position whose product serves this one, or the
	// position itself. negated says that the product serves with its sign
	// changed.
	source  []int
	negated []bool
}

// newRingTable finds the repeats by comparing the factors' exact ends. It
// assumes no symmetry of the factors: one without a match gets its own product.
func newRingTable(factors []b.RatInterval) *ringTable {
	t := &ringTable{factors: factors, source: make([]int, len(factors)), negated: make([]bool, len(factors))}
	for j := range factors {
		t.source[j] = j
		opposite := b.IntervalNeg(factors[j])
		for k := range j {
			if t.source[k] != k {
				continue
			}
			same := sameInterval(factors[j], factors[k])
			if same || sameInterval(opposite, factors[k]) {
				t.source[j], t.negated[j] = k, !same
				break
			}
		}
	}
	return t
}

// products returns v times each factor, as b.IvVec3Mul gives it. That product
// is the exact range, so the opposite factor gives the negated product.
// Positions may share numbers, and callers must not write to them.
func (t *ringTable) products(v b.IvVec3) []b.IvVec3 {
	out := make([]b.IvVec3, len(t.source))
	for j, k := range t.source {
		switch {
		case k == j:
			out[j] = b.IvVec3Mul(v, t.factors[j])
		case t.negated[j]:
			out[j] = b.IvVec3{b.IntervalNeg(out[k][0]), b.IntervalNeg(out[k][1]), b.IntervalNeg(out[k][2])}
		default:
			out[j] = out[k]
		}
	}
	return out
}

func sameInterval(x, y b.RatInterval) bool {
	return proofarith.CmpRat(x.Lo, y.Lo) == 0 && proofarith.CmpRat(x.Hi, y.Hi) == 0
}
