package stackedrecord

import (
	"math/big"
	"sort"

	"github.com/lestrrat-3d/decad/internal/prismplacement"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// UnionLevel is one distinct boundary level of two stacked operands.
type UnionLevel struct {
	Exact *big.Rat
	Held  float64
	Delta float64
	// Denoted is the exact rational the level denotes on A's axis, nil when
	// its range is wider than one rational.
	Denoted *big.Rat
}

// Denotation records l.Denoted against the level's held float and bound.
func (l UnionLevel) Denotation() prismplacement.LevelDenotation {
	return prismplacement.DenoteLevel(l.Denoted, l.Held, l.Delta)
}

// UnionLevels sorts both operands' slab boundaries on A's axis exactly.
// B's shifted levels round once, with that rounding added to their axial
// displacement. An exact tie keeps A's held value and the larger bound.
// Distinct exact levels that round to one held value cannot form a slab.
//
// Each level is also read as its exact range (prismplacement.LevelRange):
// its denoted rational where the slab records one, else its held level
// widened by its own displacement. Two tied levels merge only when both
// denote one rational, and every pair of neighbouring distinct levels must
// lie strictly in held order across their ranges. Otherwise the held order
// may not be the true one, so ok is false and the pair declines.
func UnionLevels(a, b []Slab, shift *big.Rat) ([]UnionLevel, bool) {
	var levels []rangedLevel
	for _, op := range []struct {
		slabs   []Slab
		shifted bool
	}{{a, false}, {b, true}} {
		var by *big.Rat
		if op.shifted {
			by = shift
		}
		for i, slab := range op.slabs {
			if i == 0 {
				level, ok := rangedLevelOf(slab.Z0, slab.Z0Delta, slab.Z0Denoted, by)
				if !ok {
					return nil, false
				}
				levels = append(levels, level)
			}
			level, ok := rangedLevelOf(slab.Z1, slab.Z1Delta, slab.Z1Denoted, by)
			if !ok {
				return nil, false
			}
			levels = append(levels, level)
		}
	}
	return mergeLevels(levels)
}

// UnionLevelsOfSlabs is UnionLevels for any number of slabs on one axis, each
// with its own interval: the distinct levels of all their ends, under the same
// tie and order rules. An exact tie keeps the first slab's held value.
func UnionLevelsOfSlabs(slabs []Slab) ([]UnionLevel, bool) {
	levels := make([]rangedLevel, 0, 2*len(slabs))
	for _, slab := range slabs {
		z0, ok := rangedLevelOf(slab.Z0, slab.Z0Delta, slab.Z0Denoted, nil)
		if !ok {
			return nil, false
		}
		z1, ok := rangedLevelOf(slab.Z1, slab.Z1Delta, slab.Z1Denoted, nil)
		if !ok {
			return nil, false
		}
		levels = append(levels, z0, z1)
	}
	return mergeLevels(levels)
}

// rangedLevel is a level with the exact range it may lie in.
type rangedLevel struct {
	UnionLevel
	r prismplacement.LevelRange
}

// rangedLevelOf reads one slab end, lifted by shift when shift is not nil.
func rangedLevelOf(z, delta float64, d prismplacement.LevelDenotation, shift *big.Rat) (rangedLevel, bool) {
	exact := proofarith.FloatRat(z)
	lift := new(big.Rat)
	if shift != nil {
		lift = shift
	}
	r, ok := prismplacement.LevelRangeOf(z, delta, d, lift)
	if exact == nil || !ok {
		return rangedLevel{}, false
	}
	held := z
	if shift != nil {
		exact.Add(exact, shift)
		held, _ = exact.Float64()
		if round := proofarith.RationalFloatError(exact, held); round != 0 {
			if delta == 0 {
				delta = round
			} else {
				delta = proofbound.AbsSumUpper(delta, round)
			}
		}
	}
	var denoted *big.Rat
	if r.Lo.Cmp(r.Hi) == 0 {
		denoted = new(big.Rat).Set(r.Lo)
	}
	return rangedLevel{UnionLevel{Exact: exact, Held: held, Delta: delta, Denoted: denoted}, r}, true
}

// mergeLevels sorts levels exactly and merges ties by UnionLevels' rules.
func mergeLevels(levels []rangedLevel) ([]UnionLevel, bool) {
	sort.SliceStable(levels, func(i, j int) bool { return levels[i].Exact.Cmp(levels[j].Exact) < 0 })
	merged := levels[:0]
	for _, level := range levels {
		n := len(merged)
		if n == 0 {
			merged = append(merged, level)
			continue
		}
		prev := &merged[n-1]
		if prev.Exact.Cmp(level.Exact) == 0 {
			if !prev.r.SameLevel(level.r) {
				return nil, false
			}
			prev.Delta = max(prev.Delta, level.Delta)
			continue
		}
		if !prev.r.Below(level.r) {
			return nil, false
		}
		merged = append(merged, level)
	}
	out := make([]UnionLevel, len(merged))
	for i, level := range merged {
		out[i] = level.UnionLevel
	}
	for i := 1; i < len(out); i++ {
		if out[i-1].Held >= out[i].Held {
			return nil, false
		}
	}
	return out, true
}

// UnionSlabOf finds the slab covering [lo, hi] after shifting its levels.
// It returns -1 when the operand does not reach that interval.
func UnionSlabOf(slabs []Slab, shift, lo, hi *big.Rat) int {
	for i, slab := range slabs {
		z0, z1 := proofarith.FloatRat(slab.Z0), proofarith.FloatRat(slab.Z1)
		z0.Add(z0, shift)
		z1.Add(z1, shift)
		if z0.Cmp(lo) <= 0 && z1.Cmp(hi) >= 0 {
			return i
		}
	}
	return -1
}
