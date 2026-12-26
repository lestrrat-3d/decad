package offset2d

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// DropRounds returns the closed loop walks without the rounds that a shell's offset by amount uses up
// (agent-docs/modify-design.md §7, "A round no larger than the wall"). s is the offset's sense, +1 into the material. The
// offset of the shorter loop is the offset of the whole one: its two straight walks meet where the round was.
func DropRounds(walks []survey2d.SideWalk, s float64, amount proofbound.RatInterval) []survey2d.SideWalk {
	n := len(walks)
	return dropRounds(walks, func(i int) bool {
		return n > 3 && roundUsedUp(walks[(i+n-1)%n], walks[i], walks[(i+1)%n], s, amount)
	})
}

// DropChainRounds is DropRounds for an open chain. A round at either end of the chain stays.
func DropChainRounds(chain []survey2d.SideWalk, s float64, amount proofbound.RatInterval) []survey2d.SideWalk {
	return dropRounds(chain, func(i int) bool {
		return i > 0 && i < len(chain)-1 && roundUsedUp(chain[i-1], chain[i], chain[i+1], s, amount)
	})
}

func dropRounds(walks []survey2d.SideWalk, used func(int) bool) []survey2d.SideWalk {
	var kept []survey2d.SideWalk
	for i, w := range walks {
		if used(i) {
			if kept == nil {
				kept = append(make([]survey2d.SideWalk, 0, len(walks)), walks[:i]...)
			}
			continue
		}
		if kept != nil {
			kept = append(kept, w)
		}
	}
	if kept == nil {
		return walks
	}
	return kept
}

// roundUsedUp reports whether w is an arc between the straight walks prev and next that an offset by amount on its centre's
// side uses up. Every test is exact over the recorded floats: the arc touches both lines at its ends, both ends lie equally far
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

// OffsetShellSection is OffsetProfile for a shell whose thickness lies within tDelta of t: a round that the wall uses up leaves
// a sharp corner (DropRounds) and is no dropped feature.
func OffsetShellSection(budget *proofbound.WorkBudget, profile momentinput.Profile, s, t, tDelta, tol float64) (momentinput.Profile, error) {
	amount, err := OffsetAmount(s, t, tDelta)
	if err != nil {
		return momentinput.Profile{}, err
	}
	return offsetLoops(budget, profile, s, t, tol, func(walks []survey2d.SideWalk) []survey2d.SideWalk {
		return DropRounds(walks, s, amount)
	})
}
