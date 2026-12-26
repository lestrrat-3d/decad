package breprecord

import (
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// LoopReads keeps each fillet band's loop read (FilletLoopOf) for one record
// rewrite and the build that follows it, so the read runs once for all of its
// readers. A read is found by its loop's own segment array and its radius: the
// loops a rewrite and a build hold are never written after they are read. A
// refused read is not kept. The zero value is ready, a nil one keeps nothing,
// and one value serves one goroutine.
type LoopReads struct {
	kept []loopRead
}

type loopRead struct {
	segments []sectionrecord.CurveSegment
	r        float64
	rDelta   float64
	read     FilletLoopRead
}

// Of is FilletLoopOf, read once per loop and radius.
func (l *LoopReads) Of(budget *proofbound.WorkBudget, loop sectionrecord.LoopRecord, r, rDelta float64, role string, work *freeform.FreeformWork) (FilletLoopRead, error) {
	if read, ok := l.find(loop, r, rDelta); ok {
		return read, nil
	}
	read, err := FilletLoopOf(budget, loop, r, rDelta, role, work)
	if err == nil {
		l.keep(loop, r, rDelta, read)
	}
	return read, err
}

// Carry makes a kept read of loop at this radius the read of clone too, a copy
// of loop. It does nothing where no such read is kept.
func (l *LoopReads) Carry(loop, clone sectionrecord.LoopRecord, r, rDelta float64) {
	if read, ok := l.find(loop, r, rDelta); ok {
		l.keep(clone, r, rDelta, read)
	}
}

func (l *LoopReads) find(loop sectionrecord.LoopRecord, r, rDelta float64) (FilletLoopRead, bool) {
	if l == nil || len(loop.Segments) == 0 {
		return FilletLoopRead{}, false
	}
	for _, k := range l.kept {
		if len(k.segments) == len(loop.Segments) && &k.segments[0] == &loop.Segments[0] && k.r == r && k.rDelta == rDelta {
			return k.read, true
		}
	}
	return FilletLoopRead{}, false
}

func (l *LoopReads) keep(loop sectionrecord.LoopRecord, r, rDelta float64, read FilletLoopRead) {
	if l != nil {
		l.kept = append(l.kept, loopRead{segments: loop.Segments, r: r, rDelta: rDelta, read: read})
	}
}
