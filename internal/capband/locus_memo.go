package capband

import (
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// LocusMemo keeps one loop's corner-locus readings, so a second band of that
// loop reuses them: the two caps of a loop chamfered by equal setbacks solve
// the same 2D corner problems. corner is the corner's index in the loop, which
// fixes its two walls, so a memo serves one loop only. A reused reading charges
// the budget the steps computing it charged. A refusal is not kept. A nil memo
// computes every reading.
type LocusMemo struct {
	spans  map[cornerSpansKey][]LocusSpan
	uppers map[locusUpperKey]float64
}

type cornerSpansKey struct {
	corner                                 int
	cU, cV, sideU, sideV, apexU, apexV, dc float64
}

type locusUpperKey struct {
	corner                                int
	apexU, apexV, axialUpper, dc, dcDelta float64
}

// cornerSpans is CornerLocusSpans through the memo.
func (m *LocusMemo) cornerSpans(budget *proofbound.WorkBudget, corner int, prev, cur survey2d.SideWalk,
	cU, cV, sideU, sideV, apexU, apexV, dc float64) ([]LocusSpan, bool, error) {
	if m == nil {
		return CornerLocusSpans(budget, prev, cur, cU, cV, sideU, sideV, apexU, apexV, dc)
	}
	key := cornerSpansKey{corner, cU, cV, sideU, sideV, apexU, apexV, dc}
	if spans, ok := m.spans[key]; ok {
		// One foot at the corner and one at each range's end.
		if err := chargeSteps(budget, len(spans)+1); err != nil {
			return nil, false, err
		}
		return spans, true, nil
	}
	spans, ok, err := CornerLocusSpans(budget, prev, cur, cU, cV, sideU, sideV, apexU, apexV, dc)
	if err != nil || !ok {
		return nil, false, err
	}
	if m.spans == nil {
		m.spans = map[cornerSpansKey][]LocusSpan{}
	}
	m.spans[key] = spans
	return spans, true, nil
}

// MiterLocusUpper is the package's MiterLocusUpper through the memo.
func (m *LocusMemo) MiterLocusUpper(budget *proofbound.WorkBudget, corner int, prev, cur survey2d.SideWalk,
	apexU, apexV, axialUpper, dc, dcDelta float64) (float64, bool, error) {
	if m == nil {
		return MiterLocusUpper(budget, prev, cur, apexU, apexV, axialUpper, dc, dcDelta)
	}
	key := locusUpperKey{corner, apexU, apexV, axialUpper, dc, dcDelta}
	if total, ok := m.uppers[key]; ok {
		if err := chargeSteps(budget, MiterLocusSubdivisions); err != nil {
			return 0, false, err
		}
		return total, true, nil
	}
	total, ok, err := MiterLocusUpper(budget, prev, cur, apexU, apexV, axialUpper, dc, dcDelta)
	if err != nil || !ok {
		return 0, false, err
	}
	if m.uppers == nil {
		m.uppers = map[locusUpperKey]float64{}
	}
	m.uppers[key] = total
	return total, true, nil
}

func chargeSteps(budget *proofbound.WorkBudget, n int) error {
	for range n {
		if err := survey2d.WallBudgetStep(budget); err != nil {
			return err
		}
	}
	return nil
}
