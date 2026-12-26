package offset2d

import (
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// roundUsedUp reports whether w is an arc between the straight walks prev and next that an offset by amount on its centre's
// side uses up (agent-docs/modify-design.md §7, the exact test of a swallowed round). Every test is exact over the recorded floats: the arc touches both lines at its ends, both ends lie equally far
// from its centre and no farther than the least amount, and the lines turn by less than half a turn.
func roundUsedUp(prev, w, next survey2d.SideWalk, s float64, amount proofbound.RatInterval) bool {
	if !w.IsCircular() || w.Closed || (w.Th1 > w.Th0) != (s > 0) {
		return false
	}
	least := amount.Lo
	if s < 0 {
		least = new(big.Rat).Neg(amount.Hi)
	}
	if least.Sign() <= 0 {
		return false
	}
	for _, line := range []survey2d.SideWalk{prev, next} {
		if line.Kind != survey2d.WalkLine || line.StartBound != (proofbound.WalkEndBound{}) || line.EndBound != (proofbound.WalkEndBound{}) {
			return false
		}
	}
	if w.StartBound != (proofbound.WalkEndBound{}) || w.EndBound != (proofbound.WalkEndBound{}) ||
		prev.EndU != w.StartU || prev.EndV != w.StartV || w.EndU != next.StartU || w.EndV != next.StartV {
		return false
	}
	in, okIn := ratVec(prev.StartU, prev.StartV, prev.EndU, prev.EndV)
	out, okOut := ratVec(next.StartU, next.StartV, next.EndU, next.EndV)
	first, okFirst := ratVec(w.CU, w.CV, w.StartU, w.StartV)
	last, okLast := ratVec(w.CU, w.CV, w.EndU, w.EndV)
	if !okIn || !okOut || !okFirst || !okLast {
		return false
	}
	// turn is +1 where the material lies left of a walk that runs counter-clockwise about the centre.
	turn := 1
	if s < 0 {
		turn = -1
	}
	radius := first.dot(first)
	return first.dot(in).Sign() == 0 && last.dot(out).Sign() == 0 &&
		first.cross(in).Sign() == turn && last.cross(out).Sign() == turn && in.cross(out).Sign() == turn &&
		radius.Cmp(last.dot(last)) == 0 && radius.Cmp(new(big.Rat).Mul(least, least)) <= 0
}

// ratPair is a vector of the section plane with exact components.
type ratPair struct{ u, v *big.Rat }

func ratVec(fromU, fromV, toU, toV float64) (ratPair, bool) {
	a, b, c, d := proofarith.FloatRat(fromU), proofarith.FloatRat(fromV), proofarith.FloatRat(toU), proofarith.FloatRat(toV)
	if a == nil || b == nil || c == nil || d == nil {
		return ratPair{}, false
	}
	return ratPair{new(big.Rat).Sub(c, a), new(big.Rat).Sub(d, b)}, true
}

func (p ratPair) dot(q ratPair) *big.Rat {
	return new(big.Rat).Add(new(big.Rat).Mul(p.u, q.u), new(big.Rat).Mul(p.v, q.v))
}

func (p ratPair) cross(q ratPair) *big.Rat {
	return new(big.Rat).Sub(new(big.Rat).Mul(p.u, q.v), new(big.Rat).Mul(p.v, q.u))
}
