package tessellation

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// SectionPoint is a plane-local vertex of a chorded section.
type SectionPoint = sectionrecord.Point2

// LoopClearanceFailure names the first pair of distinct loops whose measured
// chord distance does not exceed their sagitta bounds plus the rounding floor.
type LoopClearanceFailure struct {
	LoopA, LoopB               int
	Distance, Floor, ChordGate float64
}

// WalkClearanceFailure names the first non-adjacent chord pair in one loop
// whose measured distance does not exceed its clearance gate.
type WalkClearanceFailure struct {
	Loop, ChordA, ChordB       int
	Distance, Floor, ChordGate float64
}

// SectionLoopClearance checks distinct chorded loops against their summed
// sagitta tubes and the section's translation-honest rounding floor.
func SectionLoopClearance(ctx context.Context, pts []SectionPoint, loopIdx [][]int, loopSag []float64) (LoopClearanceFailure, bool, error) {
	failures, err := loopClearanceFailures(ctx, pts, loopIdx, loopSag, nil)
	if err != nil || len(failures) == 0 {
		return LoopClearanceFailure{}, false, err
	}
	return failures[0], true, nil
}

// loopClearanceFailures returns the first failing pair, or with the shapes of the
// loops every pair that neither its shapes nor its sagitta tubes prove apart. Then
// a pair's floor holds the slack of both loops, which no finer chord reduces.
func loopClearanceFailures(ctx context.Context, pts []SectionPoint, loopIdx [][]int, loopSag []float64,
	shapes []LoopShape) ([]LoopClearanceFailure, error) {
	section, err := sectionClearanceFloor(ctx, pts)
	if err != nil {
		return nil, err
	}
	// The floor bounds rounding only while squares of these sizes stay finite and normal.
	inRange := section > 0x1p-440 && section < 0x1p440
	var failures []LoopClearanceFailure
	var bounds []sectionLoopBox
	if len(loopIdx) > 2 {
		if bounds, err = sectionLoopBoxes(ctx, pts, loopIdx); err != nil {
			return nil, err
		}
	}
	budget := pairBudget(ctx)
	for i := range loopIdx {
		for j := i + 1; j < len(loopIdx); j++ {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			floor := section
			if shapes != nil {
				floor = proofbound.AbsSumUpper(section, shapes[i].Slack, shapes[j].Slack)
			}
			chordGate := loopSag[i] + loopSag[j]
			gate := chordGate + floor
			// The extra floor covers rounding in the projected chord point
			// and the subtraction of the box endpoints.
			if bounds != nil && bounds[i].separated(bounds[j], gate+floor) {
				continue
			}
			if shapes != nil && inRange {
				apart, err := shapesApart(ctx, pts, loopIdx[i], loopIdx[j], shapes[i], shapes[j], floor)
				if err != nil {
					return nil, err
				}
				if apart {
					continue
				}
			}
			reach := math.Inf(1)
			if inRange {
				reach = gate + floor
			}
			d, err := loopPolylineDistance(ctx, pts, loopIdx[i], loopIdx[j], reach)
			if err != nil {
				return nil, err
			}
			if !(d > gate) { // an unordered distance proves nothing
				failures = append(failures, LoopClearanceFailure{LoopA: i, LoopB: j, Distance: d, Floor: floor, ChordGate: chordGate})
				if shapes == nil {
					return failures, nil
				}
			}
		}
	}
	return failures, nil
}

type sectionLoopBox struct {
	minU, maxU, minV, maxV float64
}

// sectionLoopBoxes returns the box of each loop, or nil when a loop is empty or a
// point is out of the range add takes. Each point charges one step.
func sectionLoopBoxes(ctx context.Context, pts []SectionPoint, loopIdx [][]int) ([]sectionLoopBox, error) {
	budget := proofbound.NewWorkBudget(ctx)
	boxes := make([]sectionLoopBox, len(loopIdx))
	for i, idx := range loopIdx {
		if len(idx) == 0 {
			return nil, nil
		}
		boxes[i] = emptySectionBox()
		for _, vertex := range idx {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			if !boxes[i].add(pts[vertex]) {
				return nil, nil
			}
		}
	}
	return boxes, nil
}

func emptySectionBox() sectionLoopBox {
	return sectionLoopBox{math.Inf(1), math.Inf(-1), math.Inf(1), math.Inf(-1)}
}

// add grows box to hold p. It is false for a coordinate past the size that keeps
// differences, squared lengths and cross products finite.
func (box *sectionLoopBox) add(p SectionPoint) bool {
	if !(math.Abs(p.U) <= 0x1p500 && math.Abs(p.V) <= 0x1p500) {
		return false
	}
	box.minU, box.maxU = min(box.minU, p.U), max(box.maxU, p.U)
	box.minV, box.maxV = min(box.minV, p.V), max(box.maxV, p.V)
	return true
}

func (a sectionLoopBox) separated(b sectionLoopBox, gate float64) bool {
	return b.minU-a.maxU > gate || a.minU-b.maxU > gate ||
		b.minV-a.maxV > gate || a.minV-b.maxV > gate
}

// OutAndBack indexes an open polyline of n points starting at base as a
// closed loop that runs out to its end and back.
func OutAndBack(base, n int) []int {
	out := make([]int, 0, 2*n)
	for i := range n {
		out = append(out, base+i)
	}
	for i := n - 2; i >= 1; i-- {
		out = append(out, base+i)
	}
	return out
}

// sectionClearanceFloor combines 1e-9 of the section span with four ulps of
// its largest coordinate magnitude. The span is translation invariant; the
// ulp term charges rounding at the actual coordinate scale.
func sectionClearanceFloor(ctx context.Context, pts []SectionPoint) (float64, error) {
	minU, maxU := math.Inf(1), math.Inf(-1)
	minV, maxV := math.Inf(1), math.Inf(-1)
	maxAbs := 0.0
	budget := proofbound.NewWorkBudget(ctx)
	for _, p := range pts {
		if err := budget.Step(); err != nil {
			return 0, err
		}
		minU, maxU = math.Min(minU, p.U), math.Max(maxU, p.U)
		minV, maxV = math.Min(minV, p.V), math.Max(maxV, p.V)
		maxAbs = math.Max(maxAbs, math.Max(math.Abs(p.U), math.Abs(p.V)))
	}
	span := math.Hypot(maxU-minU, maxV-minV)
	return 1e-9*span + 4*(math.Nextafter(maxAbs, math.Inf(1))-maxAbs), nil
}

// SectionWalkClearance checks every non-adjacent chord pair within each loop.
// The summed sagittae bound each pair's analytic-to-chord homotopy; adjacent
// chords share a station and are decided by the loop's own turn.
// sag[i][k] bounds the chord leaving station loopIdx[i][k].
func SectionWalkClearance(ctx context.Context, pts []SectionPoint, loopIdx [][]int, sag [][]float64) (WalkClearanceFailure, bool, error) {
	floor, err := sectionClearanceFloor(ctx, pts)
	if err != nil {
		return WalkClearanceFailure{}, false, err
	}
	budget := proofbound.NewWorkBudget(ctx)
	for i, idx := range loopIdx {
		m := len(idx)
		if m < 4 {
			continue
		}
		for a := range m {
			for b := a + 2; b < m; b++ {
				if err := budget.Step(); err != nil {
					return WalkClearanceFailure{}, false, err
				}
				if a == 0 && b == m-1 {
					continue
				}
				chordGate := sag[i][a] + sag[i][b]
				gate := chordGate + floor
				d := sectionSegmentDistance(
					pts[idx[a]], pts[idx[(a+1)%m]],
					pts[idx[b]], pts[idx[(b+1)%m]],
				)
				if d > gate {
					continue
				}
				return WalkClearanceFailure{Loop: i, ChordA: a, ChordB: b, Distance: d, Floor: floor, ChordGate: chordGate}, true, nil
			}
		}
	}
	return WalkClearanceFailure{}, false, nil
}

// SectionGaps returns lower bounds on the distance between two chords of one loop that share no station, and between
// chords of two loops. Each is the measured distance less the section's rounding floor, so it may be negative, and
// infinite where there is no such pair.
func SectionGaps(ctx context.Context, pts []SectionPoint, loopIdx [][]int) (within, across float64, err error) {
	floor, err := sectionClearanceFloor(ctx, pts)
	if err != nil {
		return 0, 0, err
	}
	within, across = math.Inf(1), math.Inf(1)
	budget := proofbound.NewWorkBudget(ctx)
	for i, idx := range loopIdx {
		m := len(idx)
		for a := range m {
			for b := a + 2; b < m; b++ {
				if err := budget.Step(); err != nil {
					return 0, 0, err
				}
				if a == 0 && b == m-1 {
					continue
				}
				within = min(within, sectionSegmentDistance(
					pts[idx[a]], pts[idx[a+1]], pts[idx[b]], pts[idx[(b+1)%m]]))
			}
		}
		for _, other := range loopIdx[i+1:] {
			d, err := loopPolylineDistance(ctx, pts, idx, other, math.Inf(1))
			if err != nil {
				return 0, 0, err
			}
			across = min(across, d)
		}
	}
	return within - floor, across - floor, nil
}

// SectionChain is a run of a section's stations: a closed loop, or an open line.
type SectionChain struct {
	Stations []int
	Open     bool
}

// ChainGaps is SectionGaps over chains, some of them open: within is read between two chords of one chain that share
// no station, across between chords of two chains.
func ChainGaps(ctx context.Context, pts []SectionPoint, chains []SectionChain) (within, across float64, err error) {
	floor, err := sectionClearanceFloor(ctx, pts)
	if err != nil {
		return 0, 0, err
	}
	within, across = math.Inf(1), math.Inf(1)
	budget := proofbound.NewWorkBudget(ctx)
	chords := func(c SectionChain) int {
		if c.Open {
			return len(c.Stations) - 1
		}
		return len(c.Stations)
	}
	distance := func(a SectionChain, i int, b SectionChain, j int) float64 {
		return sectionSegmentDistance(pts[a.Stations[i]], pts[a.Stations[(i+1)%len(a.Stations)]],
			pts[b.Stations[j]], pts[b.Stations[(j+1)%len(b.Stations)]])
	}
	for n, c := range chains {
		m := chords(c)
		for a := range m {
			for b := a + 2; b < m; b++ {
				if err := budget.Step(); err != nil {
					return 0, 0, err
				}
				if !c.Open && a == 0 && b == m-1 {
					continue
				}
				within = min(within, distance(c, a, c, b))
			}
		}
		for _, other := range chains[n+1:] {
			for a := range m {
				for b := range chords(other) {
					if err := budget.Step(); err != nil {
						return 0, 0, err
					}
					across = min(across, distance(c, a, other, b))
				}
			}
		}
	}
	return within - floor, across - floor, nil
}

// chordRun is the number of consecutive chords loopPolylineDistance boxes
// together, and minRunLoop the least loop for which it does.
const (
	chordRun   = 16
	minRunLoop = 2 * chordRun
)

// chordRunBoxes returns the box of each run of chordRun chords of loop b, the last
// chord closing the loop. It is nil when a point of either loop is outside the range
// add takes. Each point of a and each chord of b charges one step.
func chordRunBoxes(ctx context.Context, pts []SectionPoint, a, b []int) ([]sectionLoopBox, error) {
	budget := proofbound.NewWorkBudget(ctx)
	inRange := emptySectionBox()
	for _, vertex := range a {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if !inRange.add(pts[vertex]) {
			return nil, nil
		}
	}
	runs := make([]sectionLoopBox, 0, len(b)/chordRun+1)
	for j, vertex := range b {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if j%chordRun == 0 {
			runs = append(runs, emptySectionBox())
		}
		run := &runs[len(runs)-1]
		if !run.add(pts[vertex]) || !run.add(pts[b[(j+1)%len(b)]]) {
			return nil, nil
		}
	}
	return runs, nil
}

func chordSpan(a, b SectionPoint) sectionLoopBox {
	return sectionLoopBox{min(a.U, b.U), max(a.U, b.U), min(a.V, b.V), max(a.V, b.V)}
}

// pairBudget counts the pairs of two loops: on the budget ctx carries, or else on a fresh one.
func pairBudget(ctx context.Context) *proofbound.WorkBudget {
	if work := proofbound.CarriedWork(ctx); work != nil {
		return work
	}
	return proofbound.NewWorkBudget(ctx)
}

// loopPolylineDistance is the minimum distance between two closed sample
// polylines, charged to a fresh budget for each loop pair. A chord pair whose
// boxes are more than reach apart is passed over. reach is at
// least the caller's gate: a result at or below that gate is the true minimum,
// and a result above the caller's gate may exceed the true minimum.
//
// It passes over a run of b's chords at once where the run's box lies more than
// reach from the chord of a. The budget is charged for each chord passed, and
// boxing the runs has a budget of its own.
func loopPolylineDistance(ctx context.Context, pts []SectionPoint, a, b []int, reach float64) (float64, error) {
	best := math.Inf(1)
	budget := pairBudget(ctx)
	var runs []sectionLoopBox
	if len(a) >= minRunLoop && len(b) >= minRunLoop {
		var err error
		if runs, err = chordRunBoxes(ctx, pts, a, b); err != nil {
			return 0, err
		}
	}
	for i := range a {
		a0, a1 := pts[a[i]], pts[a[(i+1)%len(a)]]
		for j := 0; j < len(b); j++ {
			if j%chordRun == 0 && runs != nil {
				if run := runs[j/chordRun]; run.separated(chordSpan(a0, a1), reach) {
					n := min(chordRun, len(b)-j)
					if _, err := budget.StepN(uint64(n)); err != nil {
						return 0, err
					}
					j += n - 1
					continue
				}
			}
			if err := budget.Step(); err != nil {
				return 0, err
			}
			b0, b1 := pts[b[j]], pts[b[(j+1)%len(b)]]
			if min(b0.U, b1.U)-max(a0.U, a1.U) > reach || min(a0.U, a1.U)-max(b0.U, b1.U) > reach ||
				min(b0.V, b1.V)-max(a0.V, a1.V) > reach || min(a0.V, a1.V)-max(b0.V, b1.V) > reach {
				continue
			}
			best = math.Min(best, sectionSegmentDistance(a0, a1, b0, b1))
		}
	}
	return best, nil
}

func sectionSegmentDistance(a0, a1, b0, b1 SectionPoint) float64 {
	if sectionSegmentsCross(a0, a1, b0, b1) {
		return 0
	}
	d := math.Min(sectionPointSegmentDistance(a0, b0, b1), sectionPointSegmentDistance(a1, b0, b1))
	d = math.Min(d, sectionPointSegmentDistance(b0, a0, a1))
	return math.Min(d, sectionPointSegmentDistance(b1, a0, a1))
}

// sectionSegmentsCross reports whether each segment has its ends strictly on
// opposite sides of the other's line. The signs are exact, because on segments
// along nearly one line rounded signs are noise. Segments with disjoint boxes
// cannot meet and need no signs. Segments that only touch do not cross; the
// distance of their ends is then zero to rounding.
func sectionSegmentsCross(a0, a1, b0, b1 SectionPoint) bool {
	return !chordSpan(a0, a1).separated(chordSpan(b0, b1), 0) &&
		sectionTurn(b0, b1, a0)*sectionTurn(b0, b1, a1) < 0 &&
		sectionTurn(a0, a1, b0)*sectionTurn(a0, a1, b1) < 0
}

// sectionTurn is the exact sign of (b - a) × (c - a).
func sectionTurn(a, b, c SectionPoint) int {
	return proof.Orient2Sign(a.U, a.V, b.U, b.V, c.U, c.V)
}

func sectionPointSegmentDistance(p, s0, s1 SectionPoint) float64 {
	du, dv := s1.U-s0.U, s1.V-s0.V
	pu, pv := p.U-s0.U, p.V-s0.V
	if size := max(math.Abs(du), math.Abs(dv), math.Abs(pu), math.Abs(pv)); size < 0x1p-400 || size > 0x1p400 {
		// A power of two keeps the ratio, and the squares stay finite and normal.
		scale := 0x1p600
		if size > 1 {
			scale = 0x1p-600
		}
		du, dv, pu, pv = du*scale, dv*scale, pu*scale, pv*scale
	}
	l2 := du*du + dv*dv
	t := 0.0
	if l2 > 0 {
		t = math.Min(1, math.Max(0, (pu*du+pv*dv)/l2))
	}
	return math.Hypot(p.U-(s0.U+t*(s1.U-s0.U)), p.V-(s0.V+t*(s1.V-s0.V)))
}
