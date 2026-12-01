package spherepipe

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/r3"
)

// Plane is an end plane: outward unit normal and origin.
type Plane struct{ Normal, Origin r3.Vec }

// EndColumn is the end of a member on a plane (D4.6).
type EndColumn struct {
	U      []intervaljet.Interval // per row, the enclosure of the root θ*_j as a station parameter
	Points []r3.Vec               // per row, the float end point, on the plane within rounding
	Chord  float64                // the end curve's largest distance from its chords between rows
	Last   float64                // the last regular station, before every root

	// pieces[j] splits row gap j along t; each piece holds an enclosure Θ
	// of the end curve's station over it. gapHi[j] is the far station of row
	// gap j's covering rectangle: the largest of U[j].Hi, U[j+1].Hi and every
	// piece's Θ.Hi in the gap.
	pieces [][]endPiece
	gapHi  []float64
}

type endPiece struct {
	t0, t1 float64
	theta  intervaljet.Interval
}

// minSine is the smallest sine of the angle at which a row may cross its end
// plane (D4.6 transversality).
const minSine = 1e-3

// Trial and refinement limits of the end column's root search.
const (
	rootTrials    = 64
	rootBisection = 200
	maxEndPieces  = 64
	widenTrials   = 64
)

func refuseGrazing() error {
	return fmt.Errorf("%w: the sphere chain's blend meets its end plane at a grazing angle", decaderr.ErrUnsupported)
}

// endPlane evaluates g(u, t) = n_G·F(u, t) − n_G·o_G in intervals.
type endPlane struct {
	m    Member
	n, o ivec
}

// value encloses g over U × T: the natural extension, intersected over a
// row piece with the mean-value form g(U, tm) + ∂t g·(T − tm), which the
// natural extension's dependency through the blend's normalisation leaves
// far wider.
func (e endPlane) value(U, T intervaljet.Interval) (intervaljet.Interval, bool) {
	base, ok := e.m.makeBase(U)
	if !ok {
		return intervaljet.Interval{}, false
	}
	f, _, ok := e.m.evalBase(base, T)
	if !ok {
		return intervaljet.Interval{}, false
	}
	var v, gt intervaljet.Interval
	for i := range 3 {
		v = v.Add(f[i].V.Sub(e.o[i]).Mul(e.n[i]))
		gt = gt.Add(f[i].B.Mul(e.n[i]))
	}
	if !(T.Lo < T.Hi) {
		return v, true
	}
	tm := T.Lo + (T.Hi-T.Lo)/2
	fm, _, ok := e.m.evalBase(base, intervaljet.Point(tm))
	if !ok {
		return v, true
	}
	var vm intervaljet.Interval
	for i := range 3 {
		vm = vm.Add(fm[i].V.Sub(e.o[i]).Mul(e.n[i]))
	}
	mv := vm.Add(gt.Mul(intervaljet.Interval{Lo: intervaljet.Down(T.Lo - tm), Hi: intervaljet.Up(T.Hi - tm)}))
	return intersect(v, mv), true
}

// intersect is the overlap of two enclosures of one quantity.
func intersect(a, b intervaljet.Interval) intervaljet.Interval {
	return intervaljet.Interval{Lo: max(a.Lo, b.Lo), Hi: min(a.Hi, b.Hi)}
}

// box encloses F over Θ × T: the natural extension intersected with the
// mean-value form F(um, tm) + F_u·(Θ − um) + F_t·(T − tm).
func (m Member) box(theta, T intervaljet.Interval) (ivec, bool) {
	base, ok := m.makeBase(theta)
	if !ok {
		return ivec{}, false
	}
	f, _, ok := m.evalBase(base, T)
	if !ok {
		return ivec{}, false
	}
	um, tm := theta.Lo+(theta.Hi-theta.Lo)/2, T.Lo+(T.Hi-T.Lo)/2
	midBase, ok := m.makeBase(intervaljet.Point(um))
	if !ok {
		return ivec{}, false
	}
	fm, _, ok := m.evalBase(midBase, intervaljet.Point(tm))
	if !ok {
		return ivec{}, false
	}
	du := intervaljet.Interval{Lo: intervaljet.Down(theta.Lo - um), Hi: intervaljet.Up(theta.Hi - um)}
	dt := intervaljet.Interval{Lo: intervaljet.Down(T.Lo - tm), Hi: intervaljet.Up(T.Hi - tm)}
	var out ivec
	for i := range 3 {
		out[i] = intersect(f[i].V, fm[i].V.Add(f[i].A.Mul(du)).Add(f[i].B.Mul(dt)))
	}
	return out, true
}

// sign is +1 or −1 when g's enclosure over U × T is strictly of that sign,
// else 0.
func (e endPlane) sign(U, T intervaljet.Interval) int {
	v, ok := e.value(U, T)
	switch {
	case !ok:
		return 0
	case v.Lo > 0:
		return 1
	case v.Hi < 0:
		return -1
	}
	return 0
}

// root brackets row t's crossing past from.Hi: g is of the near sign at
// from, and the first trial bound of the far sign closes the bracket, which
// interval bisection then narrows. It also returns that far trial bound.
func (e endPlane) root(from intervaljet.Interval, t float64, near int) (intervaljet.Interval, float64, bool) {
	T := intervaljet.Point(t)
	lo, hi := from.Hi, math.NaN()
	step := (1 - from.Hi) / rootTrials
	for i := 1; i < rootTrials; i++ {
		u := from.Hi + step*float64(i)
		s := e.sign(intervaljet.Point(u), T)
		if s == -near {
			hi = u
			break
		}
		if s == near {
			lo = u
		}
	}
	if math.IsNaN(hi) {
		return intervaljet.Interval{}, 0, false
	}
	return e.bisect(lo, hi, T, near), hi, true
}

// bisect narrows the bracket [lo, hi] of g over T, g of the near sign at lo
// and of the far sign at hi, by interval bisection until a midpoint's sign is
// undecided or the bracket has no float inside.
func (e endPlane) bisect(lo, hi float64, T intervaljet.Interval, near int) intervaljet.Interval {
	for range rootBisection {
		mid := lo + (hi-lo)/2
		if !(mid > lo && mid < hi) {
			break
		}
		s := e.sign(intervaljet.Point(mid), T)
		if s == 0 {
			break
		}
		if s == near {
			lo = mid
		} else {
			hi = mid
		}
	}
	return intervaljet.Interval{Lo: lo, Hi: hi}
}

// EndColumn solves the member's rows on g past from, the junction parameter U at the member's other end (D4.6).
// It refuses D7 row 16.
//
// It brackets each row's root past from, takes D3's station spacing over
// [from, smallest root] and places Last half a spacing before the smallest
// root; g must be strictly of from's side at Last on every row. The end
// curve between rows is split into p = 4, 8, … 64 pieces along t until its
// chord bound is at most tau. Over each row gap's covering rectangle
// [Last, gapHi[j]] × [t_j, t_{j+1}], gapHi[j] the largest of the gap's two
// roots' and its pieces' upper ends, ∂g/∂u must exclude zero with
// |∂g/∂u| ≥ minSine·|F_u|.
func (m Member) EndColumn(g Plane, rows []float64, from intervaljet.Interval, tau float64) (EndColumn, error) {
	if len(rows) < 2 || !from.FiniteOrdered() || !(tau > 0) || !finiteVec(g.Normal) || !finiteVec(g.Origin) {
		return EndColumn{}, refuseGrazing()
	}
	e := endPlane{m: m, n: ipt(g.Normal), o: ipt(g.Origin)}
	near := e.sign(from, intervaljet.Point(rows[0]))
	if near == 0 {
		return EndColumn{}, refuseGrazing()
	}
	col := EndColumn{U: make([]intervaljet.Interval, len(rows)), Points: make([]r3.Vec, len(rows))}
	minRoot, far := math.Inf(1), 0.0
	for j, t := range rows {
		if e.sign(from, intervaljet.Point(t)) != near {
			return EndColumn{}, refuseGrazing()
		}
		u, hi, ok := e.root(from, t, near)
		if !ok {
			return EndColumn{}, refuseGrazing()
		}
		col.U[j] = u
		minRoot, far = min(minRoot, u.Lo), max(far, hi)
	}
	m0 := midpoint(from)
	n := m.stationCount(m0, minRoot, tau)
	col.Last = minRoot - (minRoot-m0)/n/2
	if !(col.Last > from.Hi) {
		return EndColumn{}, refuseGrazing()
	}
	last := intervaljet.Point(col.Last)
	for j, t := range rows {
		if e.sign(last, intervaljet.Point(t)) != near {
			return EndColumn{}, refuseGrazing()
		}
		p := m.Point(midpoint(col.U[j]), t)
		col.Points[j] = p.Sub(g.Normal.Scale(g.Normal.Dot(p.Sub(g.Origin))))
	}
	if err := col.chord(e, rows, near, far, tau); err != nil {
		return EndColumn{}, err
	}
	if !col.transversal(e, rows, near) {
		return EndColumn{}, refuseGrazing()
	}
	return col, nil
}

// widen finds a station on side want of the root curve over T, stepping
// from start by doubling steps in direction dir, no farther than stop.
func (e endPlane) widen(start, stop, dir float64, T intervaljet.Interval, want int, step float64) (float64, bool) {
	if e.sign(intervaljet.Point(start), T) == want {
		return start, true
	}
	for i := range widenTrials {
		u := start + dir*math.Ldexp(step, i)
		if dir*(u-stop) >= 0 {
			u = stop
		}
		if e.sign(intervaljet.Point(u), T) == want {
			return u, true
		}
		if u == stop {
			return 0, false
		}
	}
	return 0, false
}

// rootAt encloses the root at the row parameter t between Last, where g is
// of the near sign, and a far bound found from far.
func (col *EndColumn) rootAt(e endPlane, t, far float64, near int) (intervaljet.Interval, bool) {
	T := intervaljet.Point(t)
	hi, ok := e.widen(far, 1, 1, T, -near, max(0x1p-20, (1-far)/rootTrials))
	if !ok || !(hi < 1) || e.sign(intervaljet.Point(col.Last), T) != near {
		return intervaljet.Interval{}, false
	}
	return e.bisect(col.Last, hi, T, near), true
}

// chord encloses the end curve over pieces of each row gap and bounds its
// distance from the chord between the gap's two end points. Each piece's Θ
// starts as the hull of the roots at the piece's two ends and widens until g
// is strictly of the near side at Θ.Lo and of the far side at Θ.Hi over the
// whole piece.
func (col *EndColumn) chord(e endPlane, rows []float64, near int, far, tau float64) error {
	for p := 4; p <= maxEndPieces; p *= 2 {
		pieces := make([][]endPiece, len(rows)-1)
		worst, gapHi := 0.0, make([]float64, len(rows)-1)
		for j := range len(rows) - 1 {
			gapHi[j] = max(col.U[j].Hi, col.U[j+1].Hi)
			ends := make([]intervaljet.Interval, p+1)
			for i := range p + 1 {
				r, ok := col.rootAt(e, splitPoint(rows[j], rows[j+1], i, p), far, near)
				if !ok {
					return refuseGrazing()
				}
				ends[i] = r
			}
			pieces[j] = make([]endPiece, p)
			for i := range p {
				t0, t1 := splitPoint(rows[j], rows[j+1], i, p), splitPoint(rows[j], rows[j+1], i+1, p)
				T := intervaljet.Interval{Lo: t0, Hi: t1}
				lo0, hi0 := min(ends[i].Lo, ends[i+1].Lo), max(ends[i].Hi, ends[i+1].Hi)
				step := max(intervaljet.Up(hi0-lo0), 0x1p-40)
				a, ok1 := e.widen(lo0, col.Last, -1, T, near, step)
				b, ok2 := e.widen(hi0, 1, 1, T, -near, step)
				if !ok1 || !ok2 || !(b < 1) {
					return refuseGrazing()
				}
				theta := intervaljet.Interval{Lo: a, Hi: b}
				f, ok := e.m.box(theta, T)
				if !ok {
					return refuseGrazing()
				}
				worst = max(worst, boxChordDistance(f, col.Points[j], col.Points[j+1]))
				pieces[j][i] = endPiece{t0: t0, t1: t1, theta: theta}
				gapHi[j] = max(gapHi[j], b)
			}
		}
		col.Chord, col.pieces, col.gapHi = worst, pieces, gapHi
		if worst <= tau {
			break
		}
	}
	return nil
}

// boxChordDistance bounds from above the largest distance from a corner of
// the box f to the segment a → b. The distance from a box to a segment is
// convex, so its largest value is at a corner; each corner's distance to the
// segment is at most its interval distance to one float point of it.
func boxChordDistance(f ivec, a, b r3.Vec) float64 {
	d := b.Sub(a)
	dd := d.Dot(d)
	worst := 0.0
	for c := range 8 {
		corner := r3.Vec{X: f[0].Lo, Y: f[1].Lo, Z: f[2].Lo}
		if c&1 != 0 {
			corner.X = f[0].Hi
		}
		if c&2 != 0 {
			corner.Y = f[1].Hi
		}
		if c&4 != 0 {
			corner.Z = f[2].Hi
		}
		s := 0.0
		if dd > 0 {
			s = min(1, max(0, corner.Sub(a).Dot(d)/dd))
		}
		// The foot a + s·(b − a) is exactly on the segment for the float s;
		// b − a is taken in intervals, since its float image is rounded.
		foot := ipt(a).add(ipt(b).sub(ipt(a)).scale(intervaljet.Point(s)))
		gap := ipt(corner).sub(foot)
		dist, ok := gap.dot(gap).Sqrt()
		if !ok {
			return math.Inf(1)
		}
		worst = max(worst, dist.Hi)
	}
	return worst
}

// transversal checks D4.6's transversality over each row gap's covering
// rectangle [Last, gapHi[j]] × [t_j, t_{j+1}].
func (col *EndColumn) transversal(e endPlane, rows []float64, near int) bool {
	for j := range len(rows) - 1 {
		passed := false
		for q := 1; q <= maxSplit && !passed; q *= 2 {
			passed = col.transversalSplit(e, col.gapHi[j], rows[j], rows[j+1], near, q)
		}
		if !passed {
			return false
		}
	}
	return true
}

// transversalSplit splits [Last, hi] × [t0, t1] q × q and requires every
// piece to cross firmly toward the far side.
func (col *EndColumn) transversalSplit(e endPlane, hi, t0, t1 float64, near, q int) bool {
	for a := range q {
		U := intervaljet.Interval{Lo: splitPoint(col.Last, hi, a, q), Hi: splitPoint(col.Last, hi, a+1, q)}
		base, ok := e.m.makeBase(U)
		if !ok {
			return false
		}
		for b := range q {
			T := intervaljet.Interval{Lo: splitPoint(t0, t1, b, q), Hi: splitPoint(t0, t1, b+1, q)}
			f, _, ok := e.m.evalBase(base, T)
			if !ok || !crossesFirmly(f, e.n, -near) {
				return false
			}
		}
	}
	return true
}

// crossesFirmly reports whether n·F_u has sign want over the enclosure and
// |n·F_u| ≥ minSine·|F_u|.
func crossesFirmly(f intervaljet.JVec, n ivec, want int) bool {
	var dg, fu2 intervaljet.Interval
	for i := range 3 {
		dg = dg.Add(f[i].A.Mul(n[i]))
		fu2 = fu2.Add(f[i].A.Sq())
	}
	fu, ok := fu2.Sqrt()
	if !ok {
		return false
	}
	floor := intervaljet.Up(minSine * fu.Hi)
	if want > 0 {
		return dg.Lo > 0 && dg.Lo >= floor
	}
	return dg.Hi < 0 && -dg.Hi >= floor
}
