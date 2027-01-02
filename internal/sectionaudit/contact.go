package sectionaudit

import (
	"cmp"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
)

// RefuseTouching refuses a recorded region whose boundary touches itself: two
// walls of one loop that are not neighbours, or walls of two loops, that stand
// within ContactFloor of each other and that apart does not prove to keep a
// positive gap. It reads only straight segments and whole circles, the pieces
// apart decides exactly: for a pair of them it must answer false only where the
// walls meet, so a wall of any positive width stays a wall. A pair with an arc
// or a part of a circle is not read. sketch leaves some regions that touch valid
// (a tangency at a point, a loop through one point twice), and the sweep of one
// pinches to nothing there. A whole circle inside a loop of more walls passes
// through its start twice, which refuses too. The check only ever refuses; it
// admits nothing sketch has not admitted.
func RefuseTouching(loops []LoopRecord, apart func(a, b CurveSegment) bool) error {
	work := freeform.NewFreeformWork()
	var entries []Entry
	var segs []CurveSegment
	for li, loop := range loops {
		for i, seg := range loop.Segments {
			if !decided(seg) {
				continue
			}
			walk, err := boundarywalk.WalkOf(seg, work)
			if err != nil {
				return err
			}
			entries = append(entries, NewEntry(li, i, len(loop.Segments), walk))
			segs = append(segs, seg)
		}
	}
	// Sweep the walls in order of their low u, so that a long outline is not
	// read pair by pair. An arc is boxed by its whole circle.
	reach := make([]crossingBox, len(entries))
	scale := 0.0
	for i, e := range entries {
		w := e.w
		b := crossingBox{
			loU: math.Min(w.StartU, w.EndU), loV: math.Min(w.StartV, w.EndV),
			hiU: math.Max(w.StartU, w.EndU), hiV: math.Max(w.StartV, w.EndV),
		}
		if w.IsCircular() {
			b.loU, b.loV = math.Min(b.loU, w.CU-w.Radius), math.Min(b.loV, w.CV-w.Radius)
			b.hiU, b.hiV = math.Max(b.hiU, w.CU+w.Radius), math.Max(b.hiV, w.CV+w.Radius)
		}
		reach[i] = b
		scale = math.Max(scale, math.Max(math.Max(math.Abs(b.loU), math.Abs(b.hiU)), math.Max(math.Abs(b.loV), math.Abs(b.hiV))))
	}
	floor, err := ContactFloor(nil, entries)
	if err != nil {
		return err
	}
	for _, e := range entries {
		if e.n > 1 && e.w.Closed {
			return fmt.Errorf(`%w: loop %d segment %d returns to its own start inside a longer loop, so the region pinches there`,
				decaderr.ErrInvalidProfile, e.loop, e.idx)
		}
	}
	margin := floor + scale*0x1p-40
	order := make([]int, len(entries))
	for i := range order {
		order[i] = i
	}
	slices.SortFunc(order, func(a, b int) int { return cmp.Compare(reach[a].loU, reach[b].loU) })
	for k, i := range order {
		for _, j := range order[k+1:] {
			if reach[j].loU > reach[i].hiU+margin {
				break
			}
			if reach[j].loV > reach[i].hiV+margin || reach[i].loV > reach[j].hiV+margin {
				continue
			}
			a, b := entries[i], entries[j]
			if adjacent(a, b) || segMinDist(a.w, b.w) > floor || apart(segs[i], segs[j]) {
				continue
			}
			if b.loop < a.loop || b.loop == a.loop && b.idx < a.idx {
				a, b = b, a
			}
			return fmt.Errorf(`%w: loop %d segment %d and loop %d segment %d touch, so the region pinches there`,
				decaderr.ErrInvalidProfile, a.loop, a.idx, b.loop, b.idx)
		}
	}
	return nil
}

// decided reports whether seg is a straight segment or a whole circle.
func decided(seg CurveSegment) bool {
	switch s := seg.(type) {
	case LineSeg:
		return true
	case CircleSeg:
		return math.Abs(s.TEnd-s.TStart) == 1
	}
	return false
}
