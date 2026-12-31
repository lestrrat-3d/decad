package axialsection

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/decad/internal/patternrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// Place brings every placed operand onto the frame of the reference operand, the
// first loft that carries no placement of its own, so one private scene can hold
// all their sections. A placed operand's section is re-recorded through the exact
// in-plane map between its placed frame and the reference frame
// (patternrecord.MovePlaneRegion), and Delta is the upper bound on how far that
// record sits from the exact image. ok is false, with a nil error, when an operand
// cannot be placed exactly: its plane does not coincide with the reference plane,
// the reference frame is not exactly orthonormal, the map is not a similarity, its
// two end planes sit more than a few float steps from the reference operand's
// heights, or a segment kind has no such image. The distance an end plane does sit
// from the reference height is charged into Delta beside the section's own charge,
// and with the off-plane charge of the moved section into PlaneGap. Operands that carry no placement are returned as they are,
// so a set with none behaves as it did before placed operands were admitted.
// Sections may be moved on several goroutines; the result is that of moving
// them in operand order.
func Place(ctx context.Context, ops []Operand) ([]Operand, bool, error) {
	ref := -1
	for i, op := range ops {
		if op.FromLoft && op.Xform == r3.Identity() {
			ref = i
			break
		}
	}
	if ref < 0 {
		for _, op := range ops {
			if op.Xform != r3.Identity() {
				return nil, false, nil
			}
		}
		return ops, true, nil
	}
	r := ops[ref]
	budget := proofbound.NewWorkBudget(ctx)
	prepared := make(preparedSections)
	out := make([]Operand, len(ops))
	moves := make([]pendingMove, 0, len(ops))
	for i, op := range ops {
		if i == ref {
			out[i] = op
			continue
		}
		onRef := op.Xform == r3.Identity() && sameFrame(op.Frame0, r.Frame0)
		var pm patternrecord.PlaneMap
		var region patternrecord.PreparedRegion
		scale, normal := 1.0, 0.0
		if !onRef {
			var ok bool
			if pm, ok = patternrecord.NewPlaneMap(op.Frame0, op.Xform, r.Frame0, r.Xform); !ok {
				return nil, false, nil
			}
			var err error
			if region, err = prepared.of(op.Section); err != nil {
				return nil, false, nil //nolint:nilerr // a section with no exact image is a miss, not a failure
			}
			scale = region.PlacementScale(pm)
			normal = region.NormalCharge(pm, op.Delta)
		}
		var gaps [2]float64
		for k, levels := range [2][2]*big.Rat{{op.Level0, r.Level0}, {op.Level1, r.Level1}} {
			got, lo, ok := patternrecord.PlaneHeight(op.Frame0, op.Xform, levels[0], r.Frame0, r.Xform)
			want, _, ok2 := patternrecord.PlaneHeight(r.Frame0, r.Xform, levels[1], r.Frame0, r.Xform)
			if !ok || !ok2 {
				return nil, false, nil
			}
			levelMag, _ := new(big.Rat).Abs(levels[0]).Float64()
			gaps[k] = patternrecord.HeightGap(got, want, lo)
			if gaps[k] > patternrecord.OffPlaneLimit*(scale+levelMag) {
				return nil, false, nil
			}
		}
		op.PlaneGap = proofbound.AbsSumUpper(op.PlaneGap, normal, max(gaps[0], gaps[1]))
		if onRef {
			op.Delta = proofbound.AbsSumUpper(op.Delta, 0, gaps[0], gaps[1])
		} else {
			// The moves run below. Their steps are charged here, in operand order.
			if _, err := budget.StepN(region.Segments()); err != nil {
				return nil, false, ctx.Err()
			}
			moves = append(moves, pendingMove{at: i, region: region, pm: pm, gaps: gaps})
		}
		op.Frame0, op.Frame1, op.Xform = r.Frame0, r.Frame1, r.Xform
		op.Plane0, op.Plane1, op.FromLoft = r.Plane0, r.Plane1, false
		op.Level0, op.Level1 = r.Level0, r.Level1
		out[i] = op
	}
	workers := orderedwork.EachWorkers(len(moves), minParallelMoves)
	_, err := orderedwork.Each(len(moves), workers, 1, ctx.Err, func(n int) error {
		m := moves[n]
		moved, delta, err := m.region.MovePaid(m.pm)
		if err != nil {
			return err
		}
		out[m.at].Section = momentinput.Profile{Outer: moved.Outer, Holes: moved.Holes}
		out[m.at].Delta = proofbound.AbsSumUpper(out[m.at].Delta, delta, m.gaps[0], m.gaps[1])
		return nil
	})
	if err != nil {
		if cerr := ctx.Err(); cerr != nil {
			return nil, false, cerr
		}
		return nil, false, nil
	}
	return out, true, nil
}

// minParallelMoves is the fewest moves Place shares among goroutines.
const minParallelMoves = 8

// pendingMove is one operand's section waiting to be moved onto the reference frame.
type pendingMove struct {
	at     int
	region patternrecord.PreparedRegion
	pm     patternrecord.PlaneMap
	gaps   [2]float64
}

// preparedSections holds each distinct section's PreparedRegion for one Place
// call. Pattern copies hold the same segment storage as their source, so the
// storage of a hole-free section names it: equal keys mean the same segments.
type preparedSections map[sectionKey]patternrecord.PreparedRegion

type sectionKey struct {
	first *sectionrecord.CurveSegment
	count int
}

// of returns section's PreparedRegion, computing it the first time. A section
// with a hole or no segment is not kept.
func (ps preparedSections) of(section momentinput.Profile) (patternrecord.PreparedRegion, error) {
	region := patternrecord.Region{Outer: section.Outer, Holes: section.Holes}
	segs := section.Outer.Segments
	if len(section.Holes) != 0 || len(segs) == 0 {
		return patternrecord.PrepareRegion(region)
	}
	key := sectionKey{first: &segs[0], count: len(segs)}
	if known, ok := ps[key]; ok {
		return known, nil
	}
	fresh, err := patternrecord.PrepareRegion(region)
	if err != nil {
		return patternrecord.PreparedRegion{}, err
	}
	ps[key] = fresh
	return fresh, nil
}

// sameFrame reports whether two frames have the same origin and axes bit for bit.
func sameFrame(a, b r3.Frame) bool {
	return a.Origin() == b.Origin() && a.U() == b.U() && a.V() == b.V()
}

// JoinDelta is how far the join of the operands' records can sit from the join
// of the solids they stand for: the largest per-operand section charge plus that
// operand's own lateral offset, plus the lateral offset of the reference operand,
// whose end frame the result keeps.
func JoinDelta(ops []Operand, ref int) float64 {
	worst := 0.0
	for _, op := range ops {
		worst = max(worst, proofbound.AbsSumUpper(op.Delta, op.Lateral))
	}
	return proofbound.AbsSumUpper(worst, ops[ref].Lateral)
}

// JoinPlaneGap is how far the end planes of the join of the operands can sit
// from the recorded section planes, along their normal: the largest PlaneGap
// plus that operand's Lateral, plus the reference operand's Lateral, whose end
// frame the result keeps. An end frame's lateral offset moves its plane along
// the exact normal by at most Lateral.
func JoinPlaneGap(ops []Operand, ref int) float64 {
	worst := 0.0
	for _, op := range ops {
		worst = max(worst, proofbound.AbsSumUpper(op.PlaneGap, op.Lateral))
	}
	return proofbound.AbsSumUpper(worst, ops[ref].Lateral)
}
