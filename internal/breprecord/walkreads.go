package breprecord

import (
	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentregion"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// WalkReads keeps the walk of each line, arc and circle one record rewrite and
// the build after it read, so the proven length and ends of a curve the rewrite
// leaves alone are worked out once. A walk depends on its segment alone, and it
// is found by the bits of that segment's numbers. A nil WalkReads keeps
// nothing, and one value serves one goroutine. Circles keeps the boundary
// integrals of the same arcs and circles in the same way.
type WalkReads struct {
	Circles momentregion.CircleReads

	kept map[sectionrecord.SegmentBits]survey2d.SegmentWalk
}

// Of is boundarywalk.WalkOf, read once per segment.
func (r *WalkReads) Of(seg sectionrecord.CurveSegment, work *freeform.FreeformWork) (survey2d.SegmentWalk, error) {
	key, ok := sectionrecord.BitsOf(seg)
	// A free-form segment's walk takes steps of the caller's work.
	if r == nil || !ok {
		return boundarywalk.WalkOf(seg, work)
	}
	if w, ok := r.kept[key]; ok {
		return w, nil
	}
	w, err := boundarywalk.WalkOf(seg, work)
	if err != nil {
		return survey2d.SegmentWalk{}, err
	}
	if r.kept == nil {
		r.kept = map[sectionrecord.SegmentBits]survey2d.SegmentWalk{}
	}
	r.kept[key] = w
	return w, nil
}

// circles is nil where nothing is kept.
func (r *WalkReads) circles() *momentregion.CircleReads {
	if r == nil {
		return nil
	}
	return &r.Circles
}
