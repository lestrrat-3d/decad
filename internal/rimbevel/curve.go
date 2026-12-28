// Package rimbevel meshes a straight prism whose outer rims are chamfered at 45°, without a mesh Boolean
// (agent-docs/modify-design.md Part R §8.5). The bevel is ruled between the recorded outline and an offset of it, both
// chains of cubic spans. Every bound here is proven from the spans' controls.
package rimbevel

import (
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/splinebezier"
)

type interval = intervaljet.Interval

// point is an enclosure of a plane point.
type point [2]interval

func (p point) mix(q point, t interval) point {
	s := intervaljet.Point(1).Sub(t)
	return point{p[0].Mul(s).Add(q[0].Mul(t)), p[1].Mul(s).Add(q[1].Mul(t))}
}

func (p point) sub(q point) point { return point{p[0].Sub(q[0]), p[1].Sub(q[1])} }

// lenUpper bounds the length of p from above.
func (p point) lenUpper() float64 {
	x, y := intervaljet.Point(p[0].Abs()), intervaljet.Point(p[1].Abs())
	root, ok := x.Sq().Add(y.Sq()).Sqrt()
	if !ok {
		return math.Inf(1)
	}
	return root.Hi
}

// held returns the float point nearest the middle of p, and how far the enclosed point can lie from it.
func (p point) held() (sectionrecord.Point2, float64) {
	q := sectionrecord.Point2{U: p[0].Lo + (p[0].Hi-p[0].Lo)/2, V: p[1].Lo + (p[1].Hi-p[1].Lo)/2}
	return q, p.sub(point{intervaljet.Point(q.U), intervaljet.Point(q.V)}).lenUpper()
}

// span encloses the four Bézier controls of one cubic span.
type span [4]point

func (s span) at(t float64) point {
	k := intervaljet.Point(t)
	a, b, c := s[0].mix(s[1], k), s[1].mix(s[2], k), s[2].mix(s[3], k)
	return a.mix(b, k).mix(b.mix(c, k), k)
}

// bend bounds the second derivative of the span over [lo, hi] when that range is run at unit time. The second derivative
// of a cubic is linear, so its length is largest at an end.
func (s span) bend(lo, hi float64) float64 {
	six := intervaljet.Point(6)
	second := func(i int) point {
		d := s[i+2].sub(s[i+1]).sub(s[i+1].sub(s[i]))
		return point{d[0].Mul(six), d[1].Mul(six)}
	}
	a, b := second(0), second(1)
	w := intervaljet.Point(hi).Sub(intervaljet.Point(lo)).Sq()
	worst := max(a.mix(b, intervaljet.Point(lo)).lenUpper(), a.mix(b, intervaljet.Point(hi)).lenUpper())
	return w.Mul(intervaljet.Point(worst)).Hi
}

// readSpans returns the spans of seg, a whole fit spline or a whole line, in walk order.
func readSpans(seg sectionrecord.CurveSegment, work *freeform.FreeformWork) ([]span, error) {
	switch s := seg.(type) {
	case sectionrecord.LineSeg:
		from, to := s.Start, s.End
		if s.TStart > s.TEnd {
			from, to = to, from
		}
		a := point{intervaljet.Point(from.U), intervaljet.Point(from.V)}
		b := point{intervaljet.Point(to.U), intervaljet.Point(to.V)}
		third, _ := intervaljet.Point(1).Div(intervaljet.Point(3))
		return []span{{a, a.mix(b, third), b.mix(a, third), b}}, nil
	case sectionrecord.FitSplineSeg:
		exact, err := splinebezier.FitSplineBezierSpans(s, work)
		if err != nil {
			return nil, err
		}
		out := make([]span, len(exact))
		for i, e := range exact {
			if len(e) != 4 {
				return nil, fmt.Errorf(`%w: a fit spline span is not cubic`, decaderr.ErrUnsupported)
			}
			for k, q := range e {
				out[i][k] = point{enclose(q.U), enclose(q.V)}
			}
			if s.TStart > s.TEnd {
				slices.Reverse(out[i][:])
			}
		}
		if s.TStart > s.TEnd {
			slices.Reverse(out)
		}
		return out, nil
	}
	return nil, fmt.Errorf(`%w: a chamfered rim holds a %T`, decaderr.ErrUnsupported, seg)
}

func enclose(r *big.Rat) interval {
	f, exact := r.Float64()
	if exact {
		return intervaljet.Point(f)
	}
	return interval{Lo: intervaljet.Down(f), Hi: intervaljet.Up(f)}
}
