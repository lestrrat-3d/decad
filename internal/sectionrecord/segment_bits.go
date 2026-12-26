package sectionrecord

import (
	"math"

	"github.com/lestrrat-3d/units"
)

// SegmentBits holds the numbers of one line, arc or circle bit for bit, so it
// tells 0 from -0. Two segments with equal SegmentBits are the same record.
type SegmentBits struct {
	kind   byte
	ccw    bool
	bits   [8]uint64
	radius units.Value
}

// BitsOf is false for a free-form segment and one that is not a known record.
func BitsOf(seg CurveSegment) (SegmentBits, bool) {
	seg, err := NormalizeSegment(seg)
	if err != nil {
		return SegmentBits{}, false
	}
	key := SegmentBits{}
	set := func(kind byte, values ...float64) {
		key.kind = kind
		for i, v := range values {
			key.bits[i] = math.Float64bits(v)
		}
	}
	switch s := seg.(type) {
	case LineSeg:
		set('l', s.Start.U, s.Start.V, s.End.U, s.End.V, s.TStart, s.TEnd)
	case ArcSeg:
		set('a', s.Center.U, s.Center.V, s.Start.U, s.Start.V, s.End.U, s.End.V, s.TStart, s.TEnd)
	case CircleSeg:
		set('c', s.Center.U, s.Center.V, s.TStart, s.TEnd)
		key.ccw, key.radius = s.CCW, s.Radius
	default:
		return SegmentBits{}, false
	}
	return key, true
}
