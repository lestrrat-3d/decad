package brepgeom

import (
	"math"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/units"
)

// Crossings states junctions that are float points exactly. It knows every segment a build arranges, so it answers only
// where the arrangement cannot have merged the crossing with another point.
type Crossings struct {
	segments []sectionrecord.CurveSegment
	// reach is above the distance within which any scene of the segments merges two points: 1e-7 of its larger side.
	reach float64
}

// MergeReach is twice the arrangement's merge distance in a scene of the given larger side.
func MergeReach(extent float64) float64 { return 2e-7 * extent }

// NewCrossings returns the reader for the build that arranges segments, or nil where one is no line, circle or arc.
func NewCrossings(segments []sectionrecord.CurveSegment) *Crossings {
	lo, hi := [2]float64{math.Inf(1), math.Inf(1)}, [2]float64{math.Inf(-1), math.Inf(-1)}
	grow := func(p sectionrecord.Point2, r float64) {
		lo[0], lo[1] = min(lo[0], p.U-r), min(lo[1], p.V-r)
		hi[0], hi[1] = max(hi[0], p.U+r), max(hi[1], p.V+r)
	}
	for _, seg := range segments {
		if s, ok := seg.(sectionrecord.LineSeg); ok {
			grow(s.Start, 0)
			grow(s.End, 0)
			continue
		}
		center, r, ok := circleOf(seg)
		if !ok {
			return nil
		}
		grow(center, r)
	}
	reach := MergeReach(max(hi[0]-lo[0], hi[1]-lo[1]))
	if !(reach > 0) || math.IsInf(reach, 1) {
		return nil
	}
	return &Crossings{segments: segments, reach: reach}
}

// At is the exact crossing of a and b that both walked ends p and q name. ok is false unless that crossing is a pair of
// floats, the pair's other crossing is out of reach, and so is every other carrier and every segment's end that is not
// the crossing itself (agent-docs/prism-boolean-design.md Part G §5 "Exact crossings"). A nil c answers nothing.
func (c *Crossings) At(a, b sectionrecord.CurveSegment, p, q sectionrecord.Point2) (sectionrecord.Point2, bool) {
	if c == nil {
		return sectionrecord.Point2{}, false
	}
	at, apart, ok := ExactCrossing(a, b, p)
	if !ok || apart <= 2*c.reach || planeDistance(p, at) > c.reach || planeDistance(q, at) > c.reach {
		return sectionrecord.Point2{}, false
	}
	for _, seg := range c.segments {
		near, end := c.near(seg, at)
		if end || near && !SameCarrier(seg, a) && !SameCarrier(seg, b) {
			return sectionrecord.Point2{}, false
		}
	}
	return at, true
}

// near reports whether seg comes within reach of at, and whether one of its ends does without being at.
func (c *Crossings) near(seg sectionrecord.CurveSegment, at sectionrecord.Point2) (near, end bool) {
	misses := func(p sectionrecord.Point2) bool { return p != at && planeDistance(p, at) <= c.reach }
	switch s := seg.(type) {
	case sectionrecord.LineSeg:
		du, dv := s.End.U-s.Start.U, s.End.V-s.Start.V
		t := ((at.U-s.Start.U)*du + (at.V-s.Start.V)*dv) / (du*du + dv*dv)
		t = min(1, max(0, t)) // a NaN stays one, and the test below then calls the segment near
		foot := sectionrecord.Point2{U: s.Start.U + t*du, V: s.Start.V + t*dv}
		return !(planeDistance(foot, at) > c.reach), misses(s.Start) || misses(s.End)
	case sectionrecord.ArcSeg:
		end = misses(s.Start) || misses(s.End)
	}
	center, r, _ := circleOf(seg)
	return !(math.Abs(planeDistance(center, at)-r) > c.reach), end
}

func planeDistance(p, q sectionrecord.Point2) float64 { return math.Hypot(p.U-q.U, p.V-q.V) }

// circleOf is the centre and, to a few roundings, the radius of a circular segment.
func circleOf(seg sectionrecord.CurveSegment) (sectionrecord.Point2, float64, bool) {
	switch s := seg.(type) {
	case sectionrecord.CircleSeg:
		r, err := s.Radius.In(units.Millimeter)
		return s.Center, r, err == nil && proofarith.FloatRat(r) != nil
	case sectionrecord.ArcSeg:
		return s.Center, planeDistance(s.Start, s.Center), true
	}
	return sectionrecord.Point2{}, 0, false
}
