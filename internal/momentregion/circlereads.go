package momentregion

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/circularbounds"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// CircleReads keeps what each arc and circle adds to a region's integrals, so
// faces that share a hole and an anchor work it out once. The addition depends
// on the segment, the anchor and the order alone, and it is found by their
// bits. A nil CircleReads keeps nothing, and one value serves one goroutine.
type CircleReads struct {
	kept map[circleKey]circularbounds.FloatMomentValues
}

type circleKey struct {
	segment sectionrecord.SegmentBits
	u, v    uint64
	order   freeform.MomentIntegralOrder
}

func circleKeyOf(seg sectionrecord.CurveSegment, anchor sectionrecord.Point2, order freeform.MomentIntegralOrder) (circleKey, bool) {
	bits, ok := sectionrecord.BitsOf(seg)
	return circleKey{segment: bits, u: math.Float64bits(anchor.U), v: math.Float64bits(anchor.V), order: order}, ok
}

func (r *CircleReads) find(seg sectionrecord.CurveSegment, anchor sectionrecord.Point2,
	order freeform.MomentIntegralOrder) (circularbounds.FloatMomentValues, bool) {
	if r == nil || len(r.kept) == 0 {
		return circularbounds.FloatMomentValues{}, false
	}
	key, ok := circleKeyOf(seg, anchor, order)
	if !ok {
		return circularbounds.FloatMomentValues{}, false
	}
	held, ok := r.kept[key]
	return held, ok
}

func (r *CircleReads) keep(seg sectionrecord.CurveSegment, anchor sectionrecord.Point2,
	order freeform.MomentIntegralOrder, held circularbounds.FloatMomentValues) {
	if r == nil {
		return
	}
	key, ok := circleKeyOf(seg, anchor, order)
	if !ok {
		return
	}
	if r.kept == nil {
		r.kept = map[circleKey]circularbounds.FloatMomentValues{}
	}
	r.kept[key] = held
}
