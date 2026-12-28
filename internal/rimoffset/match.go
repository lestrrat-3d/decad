package rimoffset

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// Range is a part of one span of a curve, in the walk order of the loop. Lo and Hi are fractions of the span.
type Range struct {
	Span   int
	Lo, Hi float64
}

// Match pairs a part of one segment of a loop with the part of its offset that stands beside it. Consecutive matches
// join end to end on both curves, and the matches of a segment cover it and its offset whole.
type Match struct {
	Segment  int
	In, Away Range
}

// Matches pairs loop with res, an offset OffsetLoop made of it. Between two samples of the offset spline, the pairing is
// linear in the recorded spline's chord-length parameter. It is a choice of rulings and claims nothing about distance.
func Matches(loop sectionrecord.LoopRecord, res Result) ([]Match, error) {
	ps, err := pieces(loop)
	if err != nil {
		return nil, err
	}
	var out []Match
	for i, p := range ps {
		if p.line {
			out = append(out, Match{Segment: i, In: Range{Hi: 1}, Away: Range{Hi: 1}})
			continue
		}
		cum := chordSums(p.fit)
		at := stationIndices(p.fit, res.Step)
		for k := range len(at) - 1 {
			from, to := at[k], at[k+1]
			c0 := chordAt(cum, from)
			width := chordAt(cum, to) - c0
			if !(width > 0) {
				return nil, fmt.Errorf(`%w: two samples of the rim offset lie at one point`, decaderr.ErrDegenerate)
			}
			away := 0.0
			for u := from; u < to; {
				span := int(u)
				end := min(float64(span+1), to)
				next := 1.0
				if end < to {
					next = min(max((chordAt(cum, end)-c0)/width, away), 1)
				}
				out = append(out, Match{Segment: i, In: Range{Span: span, Lo: u - float64(span), Hi: end - float64(span)},
					Away: Range{Span: k, Lo: away, Hi: next}})
				u, away = end, next
			}
		}
	}
	return out, nil
}
