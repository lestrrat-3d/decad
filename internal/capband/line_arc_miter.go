package capband

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// This file classifies the corners agent-docs/tessellation-reach-design.md §7.2
// proves: a genuine miter between a straight wall and a circular one. Every
// test is exact over the record's own floats.

// lineArcMiterSinSqFloor keeps a miter clear of tangent: below it the locus's
// bound grows without limit, and the near-tangent charge owns the corner.
var lineArcMiterSinSqFloor = big.NewRat(1, 1<<20)

// LineArcMiter reports a corner between one natural-range LineSeg and one
// natural-range ArcSeg whose End lies on its circle, both recording one
// junction point, whose exact tangents turn by sin²θ over 2⁻²⁰. prev and cur
// must be normalized segments.
func LineArcMiter(prev, cur sectionrecord.CurveSegment) bool {
	if SegmentRefusal(prev) != "" || SegmentRefusal(cur) != "" {
		return false
	}
	p, okP := recordedCorner(prev)
	c, okC := recordedCorner(cur)
	if !okP || !okC {
		return false
	}
	if _, ok := lineArcPair(p, c); !ok {
		return false
	}
	pe, okP := joinEnds(p)
	ce, okC := joinEnds(c)
	if !okP || !okC || pe.end[0].Cmp(ce.start[0]) != 0 || pe.end[1].Cmp(ce.start[1]) != 0 {
		return false
	}
	a, b := pe.tanEnd, ce.tanStart
	cross := new(big.Rat).Sub(new(big.Rat).Mul(a[0], b[1]), new(big.Rat).Mul(a[1], b[0]))
	sinSq := new(big.Rat).Mul(cross, cross)
	sinSq.Quo(sinSq, new(big.Rat).Mul(ratDot(a, a), ratDot(b, b)))
	return sinSq.Cmp(lineArcMiterSinSqFloor) > 0
}

// ExactlyTangent reports a corner whose two recorded walks meet at one point
// with exactly equal tangent directions. prev and cur must be normalized
// segments.
func ExactlyTangent(prev, cur sectionrecord.CurveSegment) bool {
	p, okP := recordedCorner(prev)
	c, okC := recordedCorner(cur)
	return okP && okC && SegmentRefusal(prev) == "" && SegmentRefusal(cur) == "" && joinIsG1(p, c)
}
