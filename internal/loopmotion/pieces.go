package loopmotion

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionaudit"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// stretch is a line, an arc or a whole circle whose ends can be cut back.
type stretch struct {
	line   bool
	closed bool
	p, q   [2]float64
	c      [2]float64
	r      float64
	a0, a1 float64 // bearings, a1 below a0 when it runs clockwise
}

func stretchOf(w survey2d.SegmentWalk) stretch {
	return stretch{line: w.IsLine(), closed: w.Closed, p: [2]float64{w.StartU, w.StartV}, q: [2]float64{w.EndU, w.EndV},
		c: [2]float64{w.CU, w.CV}, r: w.Radius, a0: w.Th0, a1: w.Th1}
}

// arcStretch is the arc about c from p to q in the given sense.
func arcStretch(p, q, c [2]float64, r float64, sense int64) stretch {
	a0 := math.Atan2(p[1]-c[1], p[0]-c[0])
	a1 := math.Atan2(q[1]-c[1], q[0]-c[0])
	if sense > 0 && a1 <= a0 {
		a1 += 2 * math.Pi
	}
	if sense < 0 && a1 >= a0 {
		a1 -= 2 * math.Pi
	}
	return stretch{p: p, q: q, c: c, r: r, a0: a0, a1: a1}
}

// size is a line's length or an arc's turn.
func (s stretch) size() float64 {
	if s.line {
		return math.Hypot(s.q[0]-s.p[0], s.q[1]-s.p[1])
	}
	return math.Abs(s.a1 - s.a0)
}

// lengths converts an arc length into the unit cut reads.
func (s stretch) lengths(d float64) float64 {
	if s.line || math.IsInf(d, 1) {
		return d
	}
	return d / s.r
}

// near is the stretch next to a corner that Lemma 4 and the connector rule
// leave untested: a whole line, or nearTurn of an arc.
func (s stretch) near() float64 {
	if s.line {
		return math.Inf(1)
	}
	return nearTurn
}

// cut drops from and to units, less one part in 2³⁰, off the two ends. ok is
// false when nothing is left.
func (s stretch) cut(from, to float64) (stretch, bool) {
	if s.closed || from <= 0 && to <= 0 {
		return s, true
	}
	const keep = 1 - 0x1p-30
	from, to = from*keep, to*keep
	total := s.size()
	if !(from+to < total) {
		return stretch{}, false
	}
	at := func(x float64) [2]float64 {
		if s.line {
			k := x / total
			return [2]float64{s.p[0] + k*(s.q[0]-s.p[0]), s.p[1] + k*(s.q[1]-s.p[1])}
		}
		return s.bearing(s.a0 + math.Copysign(x, s.a1-s.a0))
	}
	out := s
	if from > 0 {
		out.p = at(from)
		out.a0 = s.a0 + math.Copysign(from, s.a1-s.a0)
	}
	if to > 0 {
		out.q = at(total - to)
		out.a1 = s.a1 - math.Copysign(to, s.a1-s.a0)
	}
	return out, true
}

func (s stretch) bearing(a float64) [2]float64 {
	sin, cos := math.Sincos(a)
	return [2]float64{s.c[0] + s.r*cos, s.c[1] + s.r*sin}
}

// walks are the pieces SegGapLower reads: an arc in parts well below a half
// turn, whose bearings it can always decide.
func (s stretch) walks() []survey2d.SegmentWalk {
	if s.line {
		return []survey2d.SegmentWalk{{Kind: survey2d.WalkLine, StartU: s.p[0], StartV: s.p[1], EndU: s.q[0], EndV: s.q[1]}}
	}
	arc := survey2d.SegmentWalk{Kind: survey2d.WalkCircular, CU: s.c[0], CV: s.c[1], Radius: s.r}
	if s.closed {
		arc.StartU, arc.StartV, arc.EndU, arc.EndV = s.p[0], s.p[1], s.q[0], s.q[1]
		arc.Th0, arc.Th1, arc.Closed = s.a0, s.a1, true
		return []survey2d.SegmentWalk{arc}
	}
	n := max(1, int(math.Ceil(s.size()/nearTurn)))
	out := make([]survey2d.SegmentWalk, n)
	from, a := s.p, s.a0
	for i := range n {
		to, b := s.q, s.a1
		if i+1 < n {
			b = s.a0 + (s.a1-s.a0)*float64(i+1)/float64(n)
			to = s.bearing(b)
		}
		out[i] = arc
		out[i].StartU, out[i].StartV, out[i].EndU, out[i].EndV = from[0], from[1], to[0], to[1]
		out[i].Th0, out[i].Th1 = a, b
		from, a = to, b
	}
	return out
}

// disc is a centre and radius holding the whole piece: an arc below a half turn
// lies in the disc on its chord.
func disc(w survey2d.SegmentWalk) (float64, float64, float64) {
	if w.Closed {
		return w.CU, w.CV, w.Radius
	}
	return (w.StartU + w.EndU) / 2, (w.StartV + w.EndV) / 2, math.Hypot(w.EndU-w.StartU, w.EndV-w.StartV) / 2
}

// apart reports that every point of a is proven at least need away from b. A
// cheap reading of two discs, with room for its own rounding, settles far
// pieces; sectionaudit.SegGapLower settles the rest.
func apart(budget *proofbound.WorkBudget, a, b stretch, need float64) (bool, error) {
	bw := b.walks()
	for _, x := range a.walks() {
		xu, xv, xr := disc(x)
		for _, y := range bw {
			if err := survey2d.WallBudgetStep(budget); err != nil {
				return false, err
			}
			yu, yv, yr := disc(y)
			far := math.Hypot(xu-yu, xv-yv)
			slop := 1e-12 * (math.Abs(xu) + math.Abs(xv) + math.Abs(yu) + math.Abs(yv) + xr + yr + far + need)
			if far-xr-yr > need+slop {
				continue
			}
			if !(sectionaudit.SegGapLower(x, y) >= need) {
				return false, nil
			}
		}
	}
	return true, nil
}
