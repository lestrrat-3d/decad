package breprecord

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/units"
)

// WalkReads keeps the walk of each line, arc and circle one record rewrite and
// the build after it read, so the proven length and ends of a curve the rewrite
// leaves alone are worked out once. A walk depends on its segment alone, and it
// is found by the bits of that segment's numbers. A nil WalkReads keeps
// nothing, and one value serves one goroutine.
type WalkReads struct {
	kept map[walkKey]survey2d.SegmentWalk
}

type walkKey struct {
	kind   byte
	ccw    bool
	bits   [8]uint64
	radius units.Value
}

// Of is boundarywalk.WalkOf, read once per segment.
func (r *WalkReads) Of(seg sectionrecord.CurveSegment, work *freeform.FreeformWork) (survey2d.SegmentWalk, error) {
	key, ok := walkKeyOf(seg)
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
		r.kept = map[walkKey]survey2d.SegmentWalk{}
	}
	r.kept[key] = w
	return w, nil
}

// walkKeyOf is false for a free-form segment, whose walk takes steps of the
// caller's work.
func walkKeyOf(seg sectionrecord.CurveSegment) (walkKey, bool) {
	seg, err := sectionrecord.NormalizeSegment(seg)
	if err != nil {
		return walkKey{}, false
	}
	key := walkKey{}
	set := func(kind byte, values ...float64) {
		key.kind = kind
		for i, v := range values {
			key.bits[i] = math.Float64bits(v)
		}
	}
	switch s := seg.(type) {
	case sectionrecord.LineSeg:
		set('l', s.Start.U, s.Start.V, s.End.U, s.End.V, s.TStart, s.TEnd)
	case sectionrecord.ArcSeg:
		set('a', s.Center.U, s.Center.V, s.Start.U, s.Start.V, s.End.U, s.End.V, s.TStart, s.TEnd)
	case sectionrecord.CircleSeg:
		set('c', s.Center.U, s.Center.V, s.TStart, s.TEnd)
		key.ccw, key.radius = s.CCW, s.Radius
	default:
		return walkKey{}, false
	}
	return key, true
}
