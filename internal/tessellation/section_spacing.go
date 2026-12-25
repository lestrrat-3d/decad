package tessellation

import (
	"cmp"
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// SectionSpacing returns a lower bound on the least distance between two chords that share no station, of one loop or of
// two, capped at limit. It is not positive where two such chords meet or lie within the section's rounding floor.
// SectionGaps answers without the cap. The cap lets this pass over chords whose boxes lie further apart, so many small
// loops cost little more than their own chords.
func SectionSpacing(ctx context.Context, pts []SectionPoint, loops [][]int, limit float64) (float64, error) {
	floor, err := sectionClearanceFloor(ctx, pts)
	if err != nil {
		return 0, err
	}
	type chord struct {
		box            sectionLoopBox
		loop, at, last int
	}
	var chords []chord
	for i, loop := range loops {
		for k, v := range loop {
			chords = append(chords, chord{chordSpan(pts[v], pts[loop[(k+1)%len(loop)]]), i, k, len(loop) - 1})
		}
	}
	slices.SortFunc(chords, func(a, b chord) int { return cmp.Compare(a.box.minU, b.box.minU) })
	// A box gap above reach is above limit for any rounding of the difference: the floor holds four ulps.
	reach := limit + floor
	budget := proofbound.NewWorkBudget(ctx)
	best := reach
	for i := range chords {
		a := &chords[i]
		for j := i + 1; j < len(chords); j++ {
			if err := budget.Step(); err != nil {
				return 0, err
			}
			b := &chords[j]
			if b.box.minU-a.box.maxU > reach {
				break
			}
			if b.box.minV-a.box.maxV > reach || a.box.minV-b.box.maxV > reach {
				continue
			}
			if a.loop == b.loop {
				if d := max(a.at-b.at, b.at-a.at); d == 1 || d == a.last {
					continue
				}
			}
			la, lb := loops[a.loop], loops[b.loop]
			best = math.Min(best, sectionSegmentDistance(pts[la[a.at]], pts[la[(a.at+1)%len(la)]],
				pts[lb[b.at]], pts[lb[(b.at+1)%len(lb)]]))
		}
	}
	return math.Min(limit, best-floor), nil
}
