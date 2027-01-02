package cornerfamily

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// amountOf is the offset a wall takes at the section amount t.
func (w *Walk) amountOf(t float64) float64 {
	if !w.Moving {
		return 0
	}
	return t
}

// Section is the section at amount at, each corner rounded from its enclosure,
// with the largest distance any rounded corner stands from it.
func (f *Family) Section(at IV) (momentinput.Profile, float64, error) {
	records := make([]sectionrecord.LoopRecord, len(f.Loops))
	worst := 0.0
	for li := range f.Loops {
		cl := &f.Loops[li]
		points := make([]offset2d.Point, len(cl.Corners))
		for i := range cl.Corners {
			p, err := cl.Corners[i].At(at)
			if err != nil {
				return momentinput.Profile{}, 0, err
			}
			points[i] = offset2d.Point{U: FloatOf(p[0]), V: FloatOf(p[1])}
			worst = math.Max(worst, math.Hypot(ErrorOf(p[0]), ErrorOf(p[1])))
		}
		for i := range cl.Walks {
			w := &cl.Walks[i]
			t := w.amountOf(FloatOf(at))
			if w.From < 0 {
				radius, ok := offset2d.OffsetRadius(w.SideWalk, 1, t, offset2d.ShellTol)
				if !ok {
					return momentinput.Profile{}, 0, ErrRange
				}
				records[li].Segments = append(records[li].Segments, offset2d.CircleSegment(w.CU, w.CV, radius, w.Th1 > w.Th0))
				continue
			}
			seg, err := offset2d.WalkSegment(w.SideWalk, 1, t, points[w.From], points[w.To], offset2d.ShellTol)
			if err != nil {
				return momentinput.Profile{}, 0, offset2d.DraftOffsetError(err)
			}
			records[li].Segments = append(records[li].Segments, seg)
		}
	}
	return momentinput.Profile{Outer: records[0], Holes: records[1:]}, proofbound.UpRound(worst), nil
}

// JunctionGap is how far the denoted corners at t = 0 stand from the recorded
// junctions, with the section's perimeter there and its wall count.
func (f *Family) JunctionGap() (float64, float64, int, error) {
	gap, perimeter, n := 0.0, 0.0, 0
	for li := range f.Loops {
		cl := &f.Loops[li]
		for i := range cl.Walks {
			w := &cl.Walks[i]
			perimeter = proofbound.AbsSumUpper(perimeter, w.Length, w.LengthBound)
			n++
			if w.From < 0 {
				continue
			}
			p, err := cl.Corners[w.From].At(Q(0, 1))
			if err != nil {
				return 0, 0, 0, err
			}
			gap = math.Max(gap, math.Hypot(
				proofbound.AbsSumUpper(math.Abs(FloatOf(p[0])-w.StartU), ErrorOf(p[0])),
				proofbound.AbsSumUpper(math.Abs(FloatOf(p[1])-w.StartV), ErrorOf(p[1]))))
		}
	}
	return proofbound.UpRound(gap), perimeter, n, nil
}

// TangentSlack is how far a moving arc and a moving line that join tangentially
// within tolerance part at amount t: the distance of the line's moved end from
// the arc's moved circle.
func (f *Family) TangentSlack(t IV) (float64, error) {
	worst := 0.0
	for li := range f.Loops {
		cl := &f.Loops[li]
		n := len(cl.Walks)
		for i := range cl.Corners {
			prev, cur := &cl.Walks[(i+n-1)%n], &cl.Walks[i]
			if !cur.Moving || !prev.Moving || prev.IsCircular() == cur.IsCircular() || !G1(prev.SideWalk, cur.SideWalk) {
				continue
			}
			arc := cur
			if prev.IsCircular() {
				arc = prev
			}
			p, err := cl.Corners[i].At(t)
			if err != nil {
				return 0, err
			}
			d := Minus(p, arc.C)
			dist, err := Root(Dot(d, d))
			if err != nil {
				return 0, err
			}
			gap := Sub(dist, Sub(arc.Rad, Mul(Q(arc.Sigma, 1), t)))
			worst = math.Max(worst, proofbound.RatFloatUp(proofbound.IntervalAbsUpper(gap)))
		}
	}
	return worst, nil
}

// startAngle is arc walk w's start angle at t = 0; a whole circle starts at 0.
func (cl *Loop) startAngle(w *Walk) (IV, error) {
	if w.start.Lo != nil {
		return w.start, nil
	}
	v, err := cl.readStartAngle(w)
	if err == nil {
		w.start = v
	}
	return v, err
}

func (cl *Loop) readStartAngle(w *Walk) (IV, error) {
	if w.From < 0 {
		return Q(0, 1), nil
	}
	base, err := cl.Corners[w.From].At(Q(0, 1))
	if err != nil {
		return IV{}, err
	}
	y, x := Sub(base[1], w.C[1]), Sub(base[0], w.C[0])
	if Below(x) {
		// Turn by a half turn, so that the box stays clear of the branch cut.
		return Add(Angle(Neg(y), Neg(x)), Mul(proofbound.TwoPiInterval(), Q(1, 2))), nil
	}
	return Angle(y, x), nil
}

// Arc is arc walk w at one amount: the circle's radius, the angle it starts at
// and the signed angle it turns.
type Arc struct {
	Centre               Vec
	Radius, Start, Sweep IV
}

// ArcOf reads arc walk w at amount t.
func (cl *Loop) ArcOf(w *Walk, t IV) (Arc, error) {
	start, err := cl.startAngle(w)
	if err != nil {
		return Arc{}, err
	}
	if w.From >= 0 {
		swung, err := cl.Corners[w.From].Swung(t)
		if err != nil {
			return Arc{}, err
		}
		start = Add(start, swung)
	}
	sweep, err := cl.Sweep(w, t)
	if err != nil {
		return Arc{}, err
	}
	radius := w.Rad
	if w.Moving {
		radius = Sub(w.Rad, Mul(Q(w.Sigma, 1), t))
	}
	return Arc{Centre: w.C, Radius: radius, Start: start, Sweep: sweep}, nil
}

// At is the arc's point at the fraction of its sweep.
func (a Arc) At(fraction IV) (Vec, error) {
	sin, cos, ok := proofbound.RadSinCosSpan(Add(a.Start, Mul(a.Sweep, fraction)))
	if !ok {
		return Vec{}, ErrUnbounded
	}
	return Vec{Add(a.Centre[0], Mul(a.Radius, cos)), Add(a.Centre[1], Mul(a.Radius, sin))}, nil
}

// Ring is one loop's section at amount t: for each walk its start corner and
// its counts[i]-1 interior stations, the end corner belonging to the next walk.
// moved bounds each point's distance from its denoted station.
func (cl *Loop) Ring(t IV, counts []int) ([]sectionrecord.Point2, []float64, error) {
	return cl.ring(t, counts, arcStations)
}

// RingByRotation is Ring with each arc's stations turned one step at a time
// from its first, which costs one sine and cosine pair per arc in place of one
// per station. The stations' last bits may differ from Ring's.
func (cl *Loop) RingByRotation(t IV, counts []int) ([]sectionrecord.Point2, []float64, error) {
	return cl.ring(t, counts, rotatedStations)
}

// stations calls hold with the stations first to count-1 of arc a, each as its
// float point and that point's distance from the station.
type stations func(a Arc, first, count int, hold func(u, v, moved float64)) error

func arcStations(a Arc, first, count int, hold func(u, v, moved float64)) error {
	for k := first; k < count; k++ {
		p, err := a.At(Q(int64(k), int64(count)))
		if err != nil {
			return err
		}
		hold(heldPoint(p))
	}
	return nil
}

// heldPoint is the float point of an enclosed one, with how far they may stand
// apart.
func heldPoint(p Vec) (float64, float64, float64) {
	u, v := FloatOf(p[0]), FloatOf(p[1])
	return u, v, proofbound.AbsSumUpper(proofbound.IntervalFloatError(p[0], u), proofbound.IntervalFloatError(p[1], v))
}

func (cl *Loop) ring(t IV, counts []int, arcs stations) ([]sectionrecord.Point2, []float64, error) {
	var pts []sectionrecord.Point2
	var moved []float64
	hold := func(u, v, bound float64) {
		pts = append(pts, sectionrecord.Point2{U: u, V: v})
		moved = append(moved, bound)
	}
	for i := range cl.Walks {
		w := &cl.Walks[i]
		if w.From >= 0 {
			p, err := cl.Corners[w.From].At(t)
			if err != nil {
				return nil, nil, err
			}
			hold(heldPoint(p))
		}
		if !w.IsCircular() {
			continue
		}
		arc, err := cl.ArcOf(w, t)
		if err != nil {
			return nil, nil, err
		}
		first := 1
		if w.From < 0 {
			first = 0
		}
		if err := arcs(arc, first, counts[i], hold); err != nil {
			return nil, nil, err
		}
	}
	return pts, moved, nil
}
