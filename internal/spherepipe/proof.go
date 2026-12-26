package spherepipe

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Grid is one member's strip: its stations (enclosures; interior ones are points), the chain's rows, and an
// optional end column after the last station (End) or before the first (Start, an EndColumn with Before set).
type Grid struct {
	Stations   []intervaljet.Interval
	Rows       []float64
	End, Start *EndColumn
	// Proven, when set, is what this member's earlier grids proved. ProveWithin reads it and adds this grid's stations.
	Proven *Proven
}

// Proven is a station range [Lo, Hi] over which every cell of one member passed
// D4.1's tests for all rows, with the sign they had. Sign 0 proves nothing.
//
// Each test encloses its quantity at every point (u, t) of its cell, on the
// exact pipe and not on the held strip. Cells that share their station bounds
// leave no gap, so the tests hold on all of [Lo, Hi] × [0, 1] and on every
// cell inside it. Lo and Hi are the outer bounds the cells were read over, so
// testing a finer cell against them compares held floats and rounds nothing.
//
// A grid with a cell that passed only after a split is not recorded: a finer
// cell there could need a split too, whose bounds are tighter than boundRange's.
type Proven struct {
	Lo, Hi float64
	Sign   int
}

// covers reports whether the cells over [a, b] need no test of their own.
func (p *Proven) covers(a, b float64, want int) bool {
	return p != nil && p.Sign != 0 && p.Sign == want && a >= p.Lo && b <= p.Hi
}

// Proof is a member strip's proven reading (D4).
type Proof struct {
	Chord, Sample  float64 // as saddlecanal.Proof
	AreaLo, AreaHi float64 // the exact pipe area over the grid's parameter region
	Sign           int     // the strict sign of det[F_u, F_t, ŵ] over every cell
	PhiHi          float64 // an upper bound of φ over the cells
	// PhiStation is the station whose cell gives PhiHi, the first in station order on a tie; an end column's
	// cells are station len(Grid.Stations), a start column's station −1. D7 row 17's "has no enclosure" text
	// names it when PhiHi exceeds the rows' φ*.
	PhiStation int
}

// cellCheck names a test a cell must pass. Each failure refuses the member.
type cellCheck int

const (
	// checkJacobian is det[F_u, F_t, ŵ] of one strict sign, the chain's: the
	// pipe is regular, so it is the envelope the ball sweeps.
	checkJacobian cellCheck = 1 << iota
	// checkProgress is ∂Φ/∂u > 0, Φ the angle of F − O about the station
	// axis ŝ: every row runs once along the member.
	checkProgress
	// checkMonotone is ∂(Φ, G)/∂(u, t) > 0, G = dist_base − dist_wall,
	// negative on T1 and positive on T2: at a fixed Φ, G grows with t, so no
	// two parameters share a point and the strip is embedded.
	checkMonotone
	// checkPhi is a1·a2 strictly inside (−1, 1): the section angle φ has an
	// enclosure inside (0, π) (D1.2).
	checkPhi
)

// blendWeightDerivatives are independent of t's value. Build them with
// the same outward-rounded operations as the blend's value.
var blendWeightDerivatives = func() [2][2]intervaljet.Jet {
	one := jconst(intervaljet.Point(1))
	lower := (intervaljet.Jet{B: intervaljet.Point(1)}).Scale(intervaljet.Point(2))
	upper := lower.Sub(one)
	return [2][2]intervaljet.Jet{{one.Sub(lower), lower}, {one.Sub(upper), upper}}
}()

// rowBlend holds, for each half of the row range, the products of a pipeBase's directions with the blend weights'
// derivatives, which no row changes. A half is filled at its first row. It serves one base and one goroutine.
type rowBlend [2]struct {
	ready    bool
	from, to [3]intervaljet.JetTimes
}

// evalBase encloses F and ŵ over t ∈ T from a u-only base (saddlecanal's
// evalBase with the member's ball radius).
func (m Member) evalBase(base pipeBase, T intervaljet.Interval) (intervaljet.JVec, intervaljet.JVec, bool) {
	return m.evalRow(&base, new(rowBlend), T)
}

// evalRow is evalBase for one of several rows over base. blend is empty before the first and serves base alone.
func (m Member) evalRow(base *pipeBase, blend *rowBlend, T intervaljet.Interval) (intervaljet.JVec, intervaljet.JVec, bool) {
	half := 0
	upper := T.Mul(intervaljet.Point(2))
	switch {
	case T.Hi <= 0.5:
	case T.Lo >= 0.5:
		half, upper = 1, upper.Sub(intervaljet.Point(1))
	default:
		return intervaljet.JVec{}, intervaljet.JVec{}, false
	}
	b := &blend[half]
	if !b.ready {
		from, to := &base.a1, &base.bisector
		if half == 1 {
			from, to = &base.bisector, &base.a2
		}
		for i := range 3 {
			b.from[i] = from[i].Times(blendWeightDerivatives[half][0])
			b.to[i] = to[i].Times(blendWeightDerivatives[half][1])
		}
		b.ready = true
	}
	lower := intervaljet.Point(1).Sub(upper)
	var w intervaljet.JVec
	for i := range 3 {
		w[i] = b.from[i].Mul(lower).Add(b.to[i].Mul(upper))
	}
	u, ok := unitJets(w)
	if !ok {
		return intervaljet.JVec{}, intervaljet.JVec{}, false
	}
	var f intervaljet.JVec
	for i := range 3 {
		f[i] = base.centre[i].Add(u[i].Scale(m.r))
	}
	return f, u, true
}

// pipeBase1 is a pipeBase's first-order part.
type pipeBase1 struct {
	centre, a1, a2, bisector intervaljet.JVec1
}

func (b pipeBase) first() pipeBase1 {
	return pipeBase1{centre: b.centre.First(), a1: b.a1.First(), a2: b.a2.First(), bisector: b.bisector.First()}
}

// evalBase1 is evalBase's first-order part: the same operations on Jet1, so
// F's and ŵ's values and first partials equal evalBase's bit for bit, ok
// included.
func (m Member) evalBase1(base pipeBase1, T intervaljet.Interval) (intervaljet.JVec1, intervaljet.JVec1, bool) {
	t := intervaljet.Jet1{V: T, A: intervaljet.Point(0), B: intervaljet.Point(1)}
	one := intervaljet.Jet1Const(intervaljet.Point(1))
	var from, to intervaljet.JVec1
	var tau intervaljet.Jet1
	switch {
	case T.Hi <= 0.5:
		from, to, tau = base.a1, base.bisector, t.Scale(intervaljet.Point(2))
	case T.Lo >= 0.5:
		from, to = base.bisector, base.a2
		tau = t.Scale(intervaljet.Point(2)).Sub(one)
	default:
		return intervaljet.JVec1{}, intervaljet.JVec1{}, false
	}
	w := from.Mul(one.Sub(tau)).Add(to.Mul(tau))
	n, ok := w.Dot(w).Sqrt()
	if !ok {
		return intervaljet.JVec1{}, intervaljet.JVec1{}, false
	}
	u, ok := w.Div(n)
	if !ok {
		return intervaljet.JVec1{}, intervaljet.JVec1{}, false
	}
	var f intervaljet.JVec1
	for i := range 3 {
		f[i] = base.centre[i].Add(u[i].Scale(m.r))
	}
	return f, u, true
}

// readings are a cell's tested quantities with their gradients: the
// Jacobian det[F_u, F_t, ŵ], the progress numerator X·∂uY − Y·∂uX of Φ in
// the frame (e1, e2), the embedding Jacobian of (Φ, G) times X² + Y², and
// the area density |F_u × F_t|.
type readings struct{ jac, progress, monotone, density intervaljet.Grad }

// frameJets returns X = (F − O)·e1 and Y = (F − O)·e2.
func (m Member) frameJets(f intervaljet.JVec) (intervaljet.Jet, intervaljet.Jet) {
	var x, y intervaljet.Jet
	for i := range 3 {
		d := f[i].Sub(jconst(m.origin[i]))
		x, y = x.Add(d.Scale(m.e1[i])), y.Add(d.Scale(m.e2[i]))
	}
	return x, y
}

// read is every reading of a cell.
func (m Member) read(f, w intervaljet.JVec) (readings, bool) {
	r, n, ok := m.readTests(f, w)
	if !ok {
		return readings{}, false
	}
	r.density, ok = densityOf(n)
	return r, ok
}

// readTests is read without the density: the three readings the cell tests need, and n = F_u × F_t.
func (m Member) readTests(f, w intervaljet.JVec) (readings, [3]intervaljet.Grad, bool) {
	var fu, ft, wv [3]intervaljet.Grad
	var toS intervaljet.JVec
	for i := range 3 {
		fu[i], ft[i], wv[i] = f[i].DA(), f[i].DB(), w[i].Grad()
		toS[i] = f[i].Sub(jconst(m.centre[i]))
	}
	n := intervaljet.Cross3(fu, ft)
	var r readings
	r.jac = intervaljet.Dot3(n, wv)
	x, y := m.frameJets(f)
	r.progress = x.Grad().Mul(y.DA()).Sub(y.Grad().Mul(x.DA()))
	pb := x.Grad().Mul(y.DB()).Sub(y.Grad().Mul(x.DB()))
	// G = (|F − S| − R_s) − dist_wall; its partials are those of
	// |F − S| − n̂·F on a plane wall and of |F − S| − |(F − F0)⊥| on a
	// cylinder, whose radial part is (X, Y) about F0, and of |F − S| − |F − C2| on a sphere wall.
	dBase, ok := toS.Dot(toS).Sqrt()
	if !ok {
		return readings{}, n, false
	}
	var dWall intervaljet.Jet
	switch m.kind {
	case CylinderWall:
		if dWall, ok = x.Mul(x).Add(y.Mul(y)).Sqrt(); !ok {
			return readings{}, n, false
		}
	case SphereWall:
		var toC intervaljet.JVec // F − C2
		for i := range 3 {
			toC[i] = f[i].Sub(jconst(m.wallCentre[i]))
		}
		if dWall, ok = toC.Dot(toC).Sqrt(); !ok {
			return readings{}, n, false
		}
	default:
		for i := range 3 {
			dWall = dWall.Add(f[i].Scale(m.axis[i]))
		}
	}
	g := dBase.Sub(dWall)
	r.monotone = r.progress.Mul(g.DB()).Sub(pb.Mul(g.DA()))
	return r, n, true
}

// densityOf is |n| for n = F_u × F_t.
func densityOf(n [3]intervaljet.Grad) (intervaljet.Grad, bool) {
	nn := intervaljet.Dot3(n, n)
	if nn.V.Lo > 0 {
		return nn.Sqrt()
	}
	// Over a cell whose enclosure of |n| reaches zero, each partial of |n| is
	// at most the length of that partial of n.
	var ga, gb intervaljet.Interval
	for i := range 3 {
		ga, gb = ga.Add(n[i].A.Sq()), gb.Add(n[i].B.Sq())
	}
	ra, ok1 := ga.Sqrt()
	rb, ok2 := gb.Sqrt()
	rv, ok3 := nn.V.Sqrt()
	return intervaljet.Grad{
		V: rv,
		A: intervaljet.Interval{Lo: -ra.Hi, Hi: ra.Hi},
		B: intervaljet.Interval{Lo: -rb.Hi, Hi: rb.Hi},
	}, ok1 && ok2 && ok3
}

// hasDensity is densityOf's ok for finite partials, from n's value alone.
func hasDensity(n [3]intervaljet.Grad) bool {
	v := [3]intervaljet.Interval{n[0].V, n[1].V, n[2].V}
	nn := intervaljet.Dot3V(v, v)
	if !(nn.Lo > 0) {
		_, ok := nn.Sqrt()
		return ok
	}
	root, ok := nn.Sqrt()
	return ok && root.Lo > 0
}

// readMid is read at a cell's midpoint, where its callers use each reading's
// value alone and refuse unless the density's value is positive. Every value
// reads only F's first partials and ŵ's value, so first-order arithmetic gives
// read's values bit for bit; the partials of the returned readings are left
// zero. It returns false where read's ok is false or the density's value is
// not positive.
func (m Member) readMid(f, w intervaljet.JVec1) (readings, bool) {
	var fu, ft, wv [3]intervaljet.Interval
	var toS intervaljet.JVec1
	for i := range 3 {
		fu[i], ft[i], wv[i] = f[i].A, f[i].B, w[i].V
		toS[i] = f[i].Sub(intervaljet.Jet1Const(m.centre[i]))
	}
	n := intervaljet.Cross3V(fu, ft)
	var x, y intervaljet.Jet1
	for i := range 3 {
		d := f[i].Sub(intervaljet.Jet1Const(m.origin[i]))
		x, y = x.Add(d.Scale(m.e1[i])), y.Add(d.Scale(m.e2[i]))
	}
	progress := x.V.Mul(y.A).Sub(y.V.Mul(x.A))
	pb := x.V.Mul(y.B).Sub(y.V.Mul(x.B))
	dBase, ok := toS.Dot(toS).Sqrt()
	if !ok {
		return readings{}, false
	}
	var dWall intervaljet.Jet1
	switch m.kind {
	case CylinderWall:
		if dWall, ok = x.Mul(x).Add(y.Mul(y)).Sqrt(); !ok {
			return readings{}, false
		}
	case SphereWall:
		var toC intervaljet.JVec1 // F − C2
		for i := range 3 {
			toC[i] = f[i].Sub(intervaljet.Jet1Const(m.wallCentre[i]))
		}
		if dWall, ok = toC.Dot(toC).Sqrt(); !ok {
			return readings{}, false
		}
	default:
		for i := range 3 {
			dWall = dWall.Add(f[i].Scale(m.axis[i]))
		}
	}
	g := dBase.Sub(dWall)
	nn := intervaljet.Dot3V(n, n)
	if !(nn.Lo > 0) {
		// read's density value here has a zero lower end.
		return readings{}, false
	}
	// read's density is Grad.Sqrt of |n|²: its value, and its ok, which also
	// tests the divisor 2·√|n|² of the partials.
	v, ok := nn.Sqrt()
	if !ok || !(v.Lo > 0) {
		return readings{}, false
	}
	if two := v.Mul(intervaljet.Point(2)); !(two.Lo > 0 || two.Hi < 0) {
		return readings{}, false
	}
	return readings{
		jac:      intervaljet.Grad{V: intervaljet.Dot3V(n, wv)},
		progress: intervaljet.Grad{V: progress},
		monotone: intervaljet.Grad{V: progress.Mul(g.B).Sub(pb.Mul(g.A))},
		density:  intervaljet.Grad{V: v},
	}, true
}

// readDensity is read's density with read's ok, for a reader of the density
// alone: the density by read's operations, and read's other square roots,
// |F − S|, on a cylinder |(X, Y)| and on a sphere wall |F − C2|, tested on their values, which alone
// decide Jet.Sqrt's ok.
func (m Member) readDensity(f intervaljet.JVec) (intervaljet.Grad, bool) {
	var fu, ft [3]intervaljet.Grad
	var toS [3]intervaljet.Interval
	for i := range 3 {
		fu[i], ft[i] = f[i].DA(), f[i].DB()
		toS[i] = f[i].V.Sub(m.centre[i])
	}
	if _, ok := sqrtValue(dotValue(toS, toS)); !ok {
		return intervaljet.Grad{}, false
	}
	switch m.kind {
	case CylinderWall:
		var x, y intervaljet.Interval
		for i := range 3 {
			d := f[i].V.Sub(m.origin[i])
			x, y = x.Add(d.Mul(m.e1[i])), y.Add(d.Mul(m.e2[i]))
		}
		if _, ok := sqrtValue(x.Mul(x).Add(y.Mul(y))); !ok {
			return intervaljet.Grad{}, false
		}
	case SphereWall:
		var toC [3]intervaljet.Interval
		for i := range 3 {
			toC[i] = f[i].V.Sub(m.wallCentre[i])
		}
		if _, ok := sqrtValue(dotValue(toC, toC)); !ok {
			return intervaljet.Grad{}, false
		}
	}
	return densityOf(intervaljet.Cross3(fu, ft))
}

// readMidDensity is readMid's density value with readMid's ok, for a reader
// of the density alone: the same operations on the density and on readMid's
// square roots, whose ok reads only their values.
func (m Member) readMidDensity(f intervaljet.JVec1) (intervaljet.Interval, bool) {
	var fu, ft, toS [3]intervaljet.Interval
	for i := range 3 {
		fu[i], ft[i] = f[i].A, f[i].B
		toS[i] = f[i].V.Sub(m.centre[i])
	}
	if _, ok := sqrtValue(dotValue(toS, toS)); !ok {
		return intervaljet.Interval{}, false
	}
	switch m.kind {
	case CylinderWall:
		var x, y intervaljet.Interval
		for i := range 3 {
			d := f[i].V.Sub(m.origin[i])
			x, y = x.Add(d.Mul(m.e1[i])), y.Add(d.Mul(m.e2[i]))
		}
		if _, ok := sqrtValue(x.Mul(x).Add(y.Mul(y))); !ok {
			return intervaljet.Interval{}, false
		}
	case SphereWall:
		var toC [3]intervaljet.Interval
		for i := range 3 {
			toC[i] = f[i].V.Sub(m.wallCentre[i])
		}
		if _, ok := sqrtValue(dotValue(toC, toC)); !ok {
			return intervaljet.Interval{}, false
		}
	}
	n := intervaljet.Cross3V(fu, ft)
	nn := intervaljet.Dot3V(n, n)
	if !(nn.Lo > 0) {
		return intervaljet.Interval{}, false
	}
	v, ok := nn.Sqrt()
	if !ok || !(v.Lo > 0) {
		return intervaljet.Interval{}, false
	}
	if two := v.Mul(intervaljet.Point(2)); !(two.Lo > 0 || two.Hi < 0) {
		return intervaljet.Interval{}, false
	}
	return v, true
}

// halfSpan is an upper bound of the largest distance from mid to a or b.
func halfSpan(a, mid, b float64) float64 {
	return max(intervaljet.Up(mid-a), intervaljet.Up(b-mid))
}

// offCentre bounds |(a + b)/2 − mid| for the float midpoint mid of [a, b].
func offCentre(a, b float64) float64 {
	return intervaljet.Up(0x1p-50 * max(math.Abs(a), math.Abs(b)))
}

// cellArea encloses the integral of a density over the rectangle
// [u0, u1] × [t0, t1] from its value at (um, tm) and its gradient over the
// rectangle. Writing the gradient as c + e, c a constant and |e| ≤ r, the
// mean value theorem gives
//
//	∫ q = q(um, tm)·w·k + c_u·k·w·(ū − um) + ∫ e_u·(u − um) + (the same in t),
//
// with ū the exact centre; |ū − um| ≤ δ and ∫|u − um| ≤ w²/4 + w·δ.
func cellArea(mid, cell intervaljet.Grad, u0, u1, um, t0, t1, tm float64) (float64, float64) {
	w := intervaljet.Interval{Lo: intervaljet.Down(u1 - u0), Hi: intervaljet.Up(u1 - u0)}
	k := intervaljet.Interval{Lo: intervaljet.Down(t1 - t0), Hi: intervaljet.Up(t1 - t0)}
	du, dt := offCentre(u0, u1)+intervaljet.Up(math.Abs(u0+(u1-u0)/2-um)), offCentre(t0, t1)+
		intervaljet.Up(math.Abs(t0+(t1-t0)/2-tm))
	base := mid.V.Mul(w).Mul(k)
	rem := func(g intervaljet.Interval, w, k, d float64) float64 {
		r := intervaljet.Up(g.Width() / 2)
		spread := intervaljet.Up(intervaljet.Up(intervaljet.Up(w*w)/4) + intervaljet.Up(w*d))
		dev := intervaljet.Up(intervaljet.Up(r*k) * spread)
		shift := intervaljet.Up(intervaljet.Up(g.Abs()*k) * intervaljet.Up(w*d))
		return intervaljet.Up(dev + shift)
	}
	total := intervaljet.Up(rem(cell.A, w.Hi, k.Hi, du) + rem(cell.B, k.Hi, w.Hi, dt))
	return intervaljet.Down(base.Lo - total), intervaljet.Up(base.Hi + total)
}

// jetValues is p's coordinates' values.
func jetValues(p intervaljet.JVec) [3]intervaljet.Interval {
	return [3]intervaljet.Interval{p[0].V, p[1].V, p[2].V}
}

// subResult is one sub-cell's reading.
type subResult struct {
	sign       int
	failed     cellCheck
	aa, ab, bb [3]float64
	phiHi      float64
}

// proveSub reads the sub-cell [u0, u1] × [t0, t1] from the base over its
// station range and the base at its float midpoint um.
func (m Member) proveSub(cellBase pipeBase, midBase pipeBase1, u0, um, u1, t0, t1 float64) (subResult, bool) {
	tm := t0 + (t1-t0)/2
	f, w, ok1 := m.evalBase(cellBase, intervaljet.Interval{Lo: t0, Hi: t1})
	fm, wm, ok2 := m.evalBase1(midBase, intervaljet.Point(tm))
	if !ok1 || !ok2 {
		return subResult{}, false
	}
	cell, n, ok1 := m.readTests(f, w)
	mid, ok2 := m.readMid(fm, wm)
	if !ok1 || !ok2 || !hasDensity(n) || !(mid.density.V.Lo > 0) {
		return subResult{}, false
	}
	hu, ht := halfSpan(u0, um, u1), halfSpan(t0, tm, t1)
	dU := intervaljet.Interval{Lo: -hu, Hi: hu}
	dT := intervaljet.Interval{Lo: -ht, Hi: ht}
	var res subResult
	switch jac := intervaljet.MeanValue(mid.jac, cell.jac, dU, dT); {
	case jac.Lo > 0:
		res.sign = 1
	case jac.Hi < 0:
		res.sign = -1
	default:
		res.failed |= checkJacobian
	}
	if !(intervaljet.MeanValue(mid.progress, cell.progress, dU, dT).Lo > 0) {
		res.failed |= checkProgress
	}
	if !(intervaljet.MeanValue(mid.monotone, cell.monotone, dU, dT).Lo > 0) {
		res.failed |= checkMonotone
	}
	c := dotValue(jetValues(cellBase.a1), jetValues(cellBase.a2))
	if p, ok := phiUpper(c); ok && c.Hi < 1 {
		res.phiHi = p
	} else {
		res.failed |= checkPhi
	}
	for i := range 3 {
		res.aa[i], res.ab[i], res.bb[i] = f[i].AA.Abs(), f[i].AB.Abs(), f[i].BB.Abs()
	}
	return res, true
}

// cellResult is one cell's reading.
type cellResult struct {
	sign           int
	mismatch       bool // a sub-cell decided a sign other than the cell's
	failed         cellCheck
	split          bool // the tests needed more than the first split
	chord          float64
	areaLo, areaHi float64
	phiHi          float64
	// aa, ab and bb bound |F_uu|, |F_ut| and |F_tt| per coordinate over the cell.
	aa, ab, bb [3]float64
}

// splitPoint is the float point i/n of the way from a to b; i = n gives b.
func splitPoint(a, b float64, i, n int) float64 {
	if i == n {
		return b
	}
	return a + (b-a)*float64(i)/float64(n)
}

// subBase holds the bases of one station sub-range: over [lo, hi] and at
// its float midpoint.
type subBase struct {
	lo, mid, hi float64
	cell        pipeBase
	at          pipeBase1
	ok          bool
}

func (m Member) subBases(a, b float64, q int) []subBase {
	out := make([]subBase, q)
	for i := range q {
		lo, hi := splitPoint(a, b, i, q), splitPoint(a, b, i+1, q)
		s := subBase{lo: lo, mid: lo + (hi-lo)/2, hi: hi}
		var ok1, ok2 bool
		s.cell, ok1 = m.makeBase(intervaljet.Interval{Lo: lo, Hi: hi})
		s.at, ok2 = m.makeBase1(intervaljet.Point(s.mid))
		s.ok = ok1 && ok2
		out[i] = s
	}
	return out
}

// proveCell reads the cell over the station sub-ranges bases and the rows
// [t0, t1], each row range split into qt pieces. want is the chain's sign,
// or 0 when the cell's own sub-cells set it. The chord of a held triangle on
// the cell is at most (|F_uu|·h² + 2|F_ut|·h·k + |F_tt|·k²)/8 per
// coordinate, for any triangle inside the h × k cell, an end cell's
// included: at a point x = Σλ_i·v_i the interpolation error is
// ½·Σλ_i·(v_i − x)ᵀ·H_i·(v_i − x), and with values in intervals of widths h
// and k, Σλ_i·Δu_i² ≤ h²/4, Σλ_i·Δt_i² ≤ k²/4 and Σλ_i·|Δu_i·Δt_i| ≤ h·k/4.
func (m Member) proveCell(bases []subBase, t0, t1 float64, qt, want int) (cellResult, bool) {
	var res cellResult
	res.sign = want
	var aa, ab, bb [3]float64
	for _, sb := range bases {
		if !sb.ok {
			return cellResult{}, false
		}
		for j := range qt {
			s0, s1 := splitPoint(t0, t1, j, qt), splitPoint(t0, t1, j+1, qt)
			sub, ok := m.proveSub(sb.cell, sb.at, sb.lo, sb.mid, sb.hi, s0, s1)
			if !ok {
				return cellResult{}, false
			}
			res.failed |= sub.failed
			if sub.sign != 0 {
				if res.sign == 0 {
					res.sign = sub.sign
				}
				if sub.sign != res.sign {
					res.failed |= checkJacobian
					res.mismatch = true
				}
			}
			for d := range 3 {
				aa[d], ab[d], bb[d] = max(aa[d], sub.aa[d]), max(ab[d], sub.ab[d]), max(bb[d], sub.bb[d])
			}
			res.phiHi = max(res.phiHi, sub.phiHi)
		}
	}
	res.aa, res.ab, res.bb = aa, ab, bb
	res.chord = cellChord(aa, ab, bb, intervaljet.Up(bases[len(bases)-1].hi-bases[0].lo), intervaljet.Up(t1-t0))
	return res, true
}

// cellChord bounds the chord of any held triangle whose parameters span widths h in u and k in t inside a cell
// over which |F_uu|, |F_ut| and |F_tt| are at most aa, ab and bb per coordinate: (aa·h² + 2·ab·h·k + bb·k²)/8 per
// coordinate (proveCell). Each coordinate of the error is at most its own bound e_d, so the error's length is at
// most √(Σ e_d²): the 3-D radius of the bounds.
func cellChord(aa, ab, bb [3]float64, h, k float64) float64 {
	h2, k2, hk := intervaljet.Up(h*h), intervaljet.Up(k*k), intervaljet.Up(h*k)
	sum := 0.0
	for d := range 3 {
		e := intervaljet.Up(intervaljet.Up(aa[d]*h2) + intervaljet.Up(intervaljet.Up(2*ab[d])*hk))
		e = intervaljet.Up(intervaljet.Up(e+intervaljet.Up(bb[d]*k2)) / 8)
		sum = intervaljet.Up(sum + intervaljet.Up(e*e))
	}
	return intervaljet.Up(math.Sqrt(sum))
}

// maxSplit is the finest split per side of a cell, and rowSplit the extra
// split along t (saddlecanal's).
const (
	splitLevels = 4
	maxSplit    = 1 << (splitLevels - 1)
	rowSplit    = 2
)

// stationRange keeps one member's bases for [lo, hi] across rows. The worker
// for this station owns the cache. Each split level depends only on the station.
type stationRange struct {
	lo, hi float64
	bases  [splitLevels][]subBase
}

// proveRange proves the cell [station.lo, station.hi] × [t0, t1], splitting it
// q × rowSplit·q for q = 1, 2, … maxSplit until every test passes with the chain's sign.
func (m Member) proveRange(station *stationRange, t0, t1 float64, want int) (cellResult, bool) {
	var res cellResult
	ok := false
	for level := range station.bases {
		q := 1 << level
		if station.bases[level] == nil {
			station.bases[level] = m.subBases(station.lo, station.hi, q)
		}
		res, ok = m.proveCell(station.bases[level], t0, t1, rowSplit*q, want)
		if ok && res.failed == 0 && res.sign != 0 {
			break
		}
		if ok && res.mismatch {
			// Two decided signs, or one other than the chain's: the
			// determinant changes sign or is the wrong one, which a finer
			// split cannot mend.
			break
		}
	}
	res.split = station.bases[1] != nil
	if ok && res.sign == 0 {
		res.failed |= checkJacobian
	}
	return res, ok
}

// boundRange is proveRange's first level for a cell whose tests Proven answers:
// the second partials' bounds with their chord, and φ's. ok is false where F or
// φ has no enclosure, and the caller then proves the cell.
func (m Member) boundRange(station *stationRange, t0, t1 float64, want int) (cellResult, bool) {
	if station.bases[0] == nil {
		station.bases[0] = m.subBases(station.lo, station.hi, 1)
	}
	sb := &station.bases[0][0]
	if !sb.ok {
		return cellResult{}, false
	}
	res := cellResult{sign: want}
	c := dotValue(jetValues(sb.cell.a1), jetValues(sb.cell.a2))
	var ok bool
	if res.phiHi, ok = phiUpper(c); !ok || !(c.Hi < 1) {
		return cellResult{}, false
	}
	var blend rowBlend
	for j := range rowSplit {
		s0, s1 := splitPoint(t0, t1, j, rowSplit), splitPoint(t0, t1, j+1, rowSplit)
		f, _, ok := m.evalRow(&sb.cell, &blend, intervaljet.Interval{Lo: s0, Hi: s1})
		if !ok {
			return cellResult{}, false
		}
		for d := range 3 {
			res.aa[d], res.ab[d] = max(res.aa[d], f[d].AA.Abs()), max(res.ab[d], f[d].AB.Abs())
			res.bb[d] = max(res.bb[d], f[d].BB.Abs())
		}
	}
	res.chord = cellChord(res.aa, res.ab, res.bb, intervaljet.Up(station.hi-station.lo), intervaljet.Up(t1-t0))
	return res, true
}

// areaSplitU and areaSplitT split a cell for its area enclosure. The
// gradient enclosures of the density are far wider than its variation over
// a cell (interval dependency through the normalised blend), and the
// remainder of cellArea grows with their width times the cell's size, so the
// area reads finer sub-cells than the tests: along t above all, where the
// rows are widest.
const (
	areaSplitU = 2
	areaSplitT = 16
)

// arcSplitU splits a station cell along u for its closed-form area (arc_area.go). The closed form's width falls as
// the square of the split; at 2 a coarse sphere-wall station cell reads an upper end above areaOn's, and at 4 every
// fixture's closed form lies inside areaOn's.
const arcSplitU = 4

// areaRect encloses the pipe area over [a, b] × [t0, t1], split
// areaSplitU × areaSplitT (cellArea per sub-cell).
func (m Member) areaRect(a, b, t0, t1 float64) (float64, float64, bool) {
	if !(b > a) {
		return 0, 0, true
	}
	return m.areaOn(m.subBases(a, b, areaSplitU), t0, t1)
}

// areaOn is areaRect over the sub-bases of its station range, which every
// row gap of a station cell shares. Only the densities enter the area, so it
// reads them alone (readDensity, readMidDensity), with read's and readMid's
// values and ok.
func (m Member) areaOn(sbs []subBase, t0, t1 float64) (float64, float64, bool) {
	lo, hi := 0.0, 0.0
	for k := range sbs {
		sb := &sbs[k]
		if !sb.ok {
			return 0, 0, false
		}
		var blend rowBlend
		for j := range areaSplitT {
			s0, s1 := splitPoint(t0, t1, j, areaSplitT), splitPoint(t0, t1, j+1, areaSplitT)
			sm := s0 + (s1-s0)/2
			f, _, ok1 := m.evalRow(&sb.cell, &blend, intervaljet.Interval{Lo: s0, Hi: s1})
			fm, _, ok2 := m.evalBase1(sb.at, intervaljet.Point(sm))
			if !ok1 || !ok2 {
				return 0, 0, false
			}
			cell, ok1 := m.readDensity(f)
			mid, ok2 := m.readMidDensity(fm)
			if !ok1 || !ok2 || !(mid.Lo > 0) {
				return 0, 0, false
			}
			l, h := cellArea(intervaljet.Grad{V: mid}, cell, sb.lo, sb.hi, sb.mid, s0, s1, sm)
			lo, hi = intervaljet.Down(lo+l), intervaljet.Up(hi+h)
		}
	}
	return lo, hi, true
}

func (m Member) cellError(k int, failed cellCheck, enclosed bool) error {
	what := "has no enclosure"
	switch {
	case !enclosed:
	case failed&checkJacobian != 0:
		what = "folds: the pipe is not regular there"
	case failed&checkProgress != 0:
		what = "does not run on along its axis"
	case failed&checkMonotone != 0:
		what = "is not embedded"
	}
	return fmt.Errorf("%w: the sphere chain's member %d cell at station %d %s", decaderr.ErrUnsupported, m.index, k,
		what)
}

// worldError bounds the distance between a held coordinate triple and the
// enclosure f, per coordinate.
func worldError(held r3.Vec, f [3]intervaljet.Interval) float64 {
	h := [3]float64{held.X, held.Y, held.Z}
	e := 0.0
	for i := range 3 {
		e = max(e, intervaljet.Up(h[i]-f[i].Lo), intervaljet.Up(f[i].Hi-h[i]))
	}
	return e
}

// Prove proves the member's strip over g; held(k, j) is the held vertex at station k and row j: an end column's
// fan column i (1 ≤ i ≤ Fan) is station len(g.Stations) − 1 + i, a start column's station −i. want is the chain's
// Jacobian sign (+1 or −1), or 0 for the chain's first member, whose first cell then sets it. A cell of another
// sign refuses "folds" (D7 row 17).
//
// Each cell [u_k, u_{k+1}] × [t_j, t_{j+1}], with the end stations' hulls,
// must pass D4.1's three tests and have a1·a2 inside (−1, 1); a cell too
// wide to decide them is split, up to maxSplit sub-cells a side. The area
// enclosure takes the outer station range for AreaHi and the inner one for
// AreaLo (D4.3). held must not be nil.
func Prove(ctx context.Context, m Member, g Grid, want int, held func(k, j int) r3.Vec) (Proof, error) {
	p, _, err := ProveWithin(ctx, m, g, want, held, math.Inf(1))
	return p, err
}

// ProveWithin is Prove for a grid D3 may still double. Once every cell has
// passed D4.1's tests, a grid whose cells' chord plus the held vertices'
// sample already exceeds chordMax stops there: it returns false and a Proof
// holding only Sign, Sample and that Chord, a lower bound of Prove's, and reads
// no area. The end columns' chord stops it the same way once every end cell
// has passed. Otherwise it returns Prove's result and true. A grid it stops on
// refuses only what its tests and its sample refuse.
//
// A cell g.Proven covers takes over its tests.
func ProveWithin(ctx context.Context, m Member, g Grid, want int, held func(k, j int) r3.Vec,
	chordMax float64) (Proof, bool, error) {
	n, rows := len(g.Stations)-1, g.Rows
	mr := len(rows) - 1
	if n < 1 || mr < 1 || rows[0] != 0 || rows[mr] != 1 || want < -1 || want > 1 {
		return Proof{}, false, fmt.Errorf("%w: the sphere chain's member %d has no strip grid",
			decaderr.ErrUnsupported, m.index)
	}
	for j := 1; j <= mr; j++ {
		if !(rows[j] > rows[j-1]) {
			return Proof{}, false, fmt.Errorf("%w: the sphere chain's rows are not increasing",
				decaderr.ErrUnsupported)
		}
	}
	for _, s := range g.Stations {
		if !s.FiniteOrdered() {
			return Proof{}, false, refuseHalfTurn()
		}
	}
	columnFits := func(c *EndColumn, before bool, at intervaljet.Interval) bool {
		return c == nil || (c.Before == before && c.Fan >= 1 && len(c.U) == mr+1 && len(c.Points) == mr+1 &&
			len(c.pieces) == mr && len(c.far) == mr && at.Lo == c.Last && at.Hi == c.Last)
	}
	if !columnFits(g.End, false, g.Stations[n]) {
		return Proof{}, false, m.cellError(n+1, 0, false)
	}
	if !columnFits(g.Start, true, g.Stations[0]) {
		return Proof{}, false, m.cellError(-1, 0, false)
	}
	total := len(g.Stations)
	for _, c := range []*EndColumn{g.Start, g.End} {
		if c != nil {
			total += c.Fan
		}
	}
	if total > maxStations+1 {
		return Proof{}, false, fmt.Errorf("%w: the sphere chain needs more than %d stations in member %d",
			decaderr.ErrUnsupported, maxStations, m.index)
	}
	outer := func(k int) (float64, float64) { return g.Stations[k].Lo, g.Stations[k+1].Hi }
	if want == 0 && g.Proven != nil {
		want = g.Proven.Sign
	}
	// The chain's sign comes from the first cell when the caller has none.
	if want == 0 {
		a, b := outer(0)
		res, ok := m.proveRange(&stationRange{lo: a, hi: b}, rows[0], rows[1], 0)
		if !ok || res.failed != 0 {
			return Proof{}, false, m.cellError(0, res.failed, ok)
		}
		want = res.sign
	}
	cells := make([]cellResult, n*mr)
	// Every row gap of station cell k reads the same sub-bases; only the
	// worker on k touches index k.
	outerBases, innerBases := make([][]subBase, n), make([][]subBase, n)
	areaOver := func(cache [][]subBase, k int, a, b, t0, t1 float64) (float64, float64, bool) {
		if !(b > a) {
			return 0, 0, true
		}
		if cache[k] == nil {
			cache[k] = m.subBases(a, b, areaSplitU)
		}
		return m.areaOn(cache[k], t0, t1)
	}
	hull := func(k int) bool {
		return g.Stations[k].Lo != g.Stations[k].Hi || g.Stations[k+1].Lo != g.Stations[k+1].Hi
	}
	// rowArea is areaOn's enclosure of station cell k over row gap j.
	rowArea := func(k, j int) (float64, float64, bool) {
		a, b := outer(k)
		lo, hi, ok := areaOver(outerBases, k, a, b, rows[j], rows[j+1])
		if ok && hull(k) {
			// The area over the true range is at least that over any range
			// inside it: the inner station range.
			lo, _, ok = areaOver(innerBases, k, g.Stations[k].Hi, g.Stations[k+1].Lo, rows[j], rows[j+1])
		}
		return lo, hi, ok
	}
	// arcRead reads station cell k's area over every row gap at once in closed form (arc_area.go) into the cell of
	// its first row gap, the rest staying zero. It reports false, writing nothing, when the closed form does not
	// decide; the cell then reads row by row.
	observe := arcAreaObserverOf(ctx, m.index)
	arcRead := func(k int) bool {
		a, b := outer(k)
		if !(b > a) {
			return false
		}
		lo, hi, ok := m.arcRange(m.subBases(a, b, arcSplitU))
		if ok && hull(k) {
			lo = 0
			if ia, ib := g.Stations[k].Hi, g.Stations[k+1].Lo; ib > ia {
				lo, _, ok = m.arcRange(m.subBases(ia, ib, arcSplitU))
			}
		}
		if !ok {
			return false
		}
		cells[k*mr].areaLo, cells[k*mr].areaHi = lo, hi
		if observe != nil {
			check := ArcAreaCheck{Member: m.index, Station: k, ArcLo: lo, ArcHi: hi, RowsOK: true}
			for j := range mr {
				l, h, ok := rowArea(k, j)
				check.RowsOK = check.RowsOK && ok
				check.RowsLo, check.RowsHi = intervaljet.Down(check.RowsLo+l), intervaljet.Up(check.RowsHi+h)
			}
			observe(check)
		}
		return true
	}
	arcDone := make([]bool, n)
	area := func(k, j int) error {
		if j == 0 {
			arcDone[k] = arcRead(k)
		}
		if arcDone[k] {
			return nil
		}
		res := &cells[k*mr+j]
		var ok bool
		if res.areaLo, res.areaHi, ok = rowArea(k, j); !ok {
			return m.cellError(k, 0, false)
		}
		return nil
	}
	testStation := func(k int, withArea bool) error {
		a, b := outer(k)
		station := stationRange{lo: a, hi: b}
		covered := g.Proven.covers(a, b, want)
		for j := range mr {
			if covered {
				if res, ok := m.boundRange(&station, rows[j], rows[j+1], want); ok {
					cells[k*mr+j] = res
					if withArea {
						if err := area(k, j); err != nil {
							return err
						}
					}
					continue
				}
			}
			res, ok := m.proveRange(&station, rows[j], rows[j+1], want)
			if !ok || res.failed != 0 {
				return m.cellError(k, res.failed, ok)
			}
			cells[k*mr+j] = res
			if withArea {
				if err := area(k, j); err != nil {
					return err
				}
			}
		}
		return nil
	}
	each := func(fn func(k int) error) error {
		_, err := orderedwork.Each(n, orderedwork.EachWorkers(n, 64), 8, ctx.Err, fn)
		if err == nil {
			err = ctx.Err()
		}
		return err
	}
	// Every cell's tests first, then its areas. A failed test makes the
	// combined pass report what a cell-by-cell reading reports first: the
	// lowest cell's first failure, its tests and area row by row.
	if err := each(func(k int) error { return testStation(k, false) }); err != nil {
		if ctx.Err() != nil {
			return Proof{}, false, ctx.Err()
		}
		if err := each(func(k int) error { return testStation(k, true) }); err != nil {
			return Proof{}, false, err
		}
		return Proof{}, false, err
	}
	if g.Proven != nil && !slices.ContainsFunc(cells, func(c cellResult) bool { return c.split }) {
		lo, _ := outer(0)
		_, hi := outer(n - 1)
		if !g.Proven.covers(lo, hi, want) {
			*g.Proven = Proven{Lo: lo, Hi: hi, Sign: want}
		}
	}
	p := Proof{Sign: want}
	// The sample is read once. Its refusal waits until after the areas and
	// the end column, where Prove reads it.
	var sample float64
	var sampleErr error
	sampled := !math.IsInf(chordMax, 1)
	if sampled {
		sample, sampleErr = m.sample(g, held)
		chord := 0.0
		for _, res := range cells {
			chord = max(chord, res.chord)
		}
		if c := proofbound.AbsSumUpper(chord, proofbound.Radius3D(sample)); sampleErr == nil && c > chordMax {
			p.Sample, p.Chord = proofbound.Radius3D(sample), c
			return p, false, nil
		}
	}
	// The end cells' tests and chord come before any area, which a grid that
	// their chord stops does not need. When an end cell of either column fails,
	// the grid does not stop: addEnd refuses where the areas have reached it.
	ends := []struct {
		col   *EndColumn
		k     int
		cells []cellResult
		err   error
	}{{col: g.Start, k: -1}, {col: g.End, k: len(g.Stations)}}
	for i := range ends {
		e := &ends[i]
		if e.col == nil {
			continue
		}
		e.cells, e.err = m.proveEndCells(e.col, rows, e.k, want)
	}
	if sampled && sampleErr == nil && ends[0].err == nil && ends[1].err == nil {
		for _, res := range slices.Concat(ends[0].cells, ends[1].cells) {
			if c := proofbound.AbsSumUpper(res.chord, proofbound.Radius3D(sample)); c > chordMax {
				p.Sample, p.Chord = proofbound.Radius3D(sample), c
				return p, false, nil
			}
		}
	}
	if err := each(func(k int) error {
		for j := range mr {
			if err := area(k, j); err != nil {
				return err
			}
		}
		return nil
	}); err != nil {
		return Proof{}, false, err
	}
	for i, res := range cells {
		p.Chord = max(p.Chord, res.chord)
		if res.phiHi > p.PhiHi {
			p.PhiHi, p.PhiStation = res.phiHi, i/mr
		}
		p.AreaLo = intervaljet.Down(p.AreaLo + res.areaLo)
		p.AreaHi = intervaljet.Up(p.AreaHi + res.areaHi)
	}
	for _, e := range ends {
		if e.col == nil {
			continue
		}
		if err := m.addEnd(e.col, rows, e.k, e.cells, e.err, &p); err != nil {
			return Proof{}, false, err
		}
	}
	if !sampled {
		sample, sampleErr = m.sample(g, held)
	}
	if sampleErr != nil {
		return Proof{}, false, sampleErr
	}
	p.Sample = proofbound.Radius3D(sample)
	p.Chord = proofbound.AbsSumUpper(p.Chord, p.Sample)
	if slices.ContainsFunc([]float64{p.Chord, p.AreaLo, p.AreaHi, p.PhiHi}, proofbound.IsNonFinite) {
		return Proof{}, false, m.cellError(0, 0, false)
	}
	return p, true, nil
}

// proveEndCells proves the end cells of the column end over the covering
// rectangle of each row gap, from Last to far[j] × [t_j, t_{j+1}], with their
// chord; k is their station in error texts. It returns the cells before the
// first that fails, and that one's error.
func (m Member) proveEndCells(end *EndColumn, rows []float64, k, want int) ([]cellResult, error) {
	cells := make([]cellResult, 0, len(rows)-1)
	for j := range len(rows) - 1 {
		lo, hi := end.span(j)
		res, ok := m.proveRange(&stationRange{lo: lo, hi: hi}, rows[j], rows[j+1], want)
		if !ok || res.failed != 0 {
			return cells, m.cellError(k, res.failed, ok)
		}
		res.chord = cellChord(res.aa, res.ab, res.bb, end.fanWidth(j), intervaljet.Up(rows[j+1]-rows[j]))
		cells = append(cells, res)
	}
	return cells, nil
}

// addEnd adds the chord and area of the column end's cells, as proveEndCells
// returned them with cellErr. The cells' tests
// read the whole rectangle; their chord reads its second partials with the
// fan quads' width in u (fanWidth), as every fan quad lies in it. Their area
// (D4.6) is the rectangle from Last to the gap's nearest root end L_j, the
// nearest end of every piece's Θ, which lies inside the end region and takes
// areaRect's enclosure over Fan pieces along u, plus per end-curve piece the sliver from L_j to the
// end curve: the density over L_j to Θ's far end × piece times the sliver's
// span, [Θ's near end − L_j, Θ's far end − L_j] in size, times the piece's
// width in t.
func (m Member) addEnd(end *EndColumn, rows []float64, k int, cells []cellResult, cellErr error, p *Proof) error {
	for j := range len(rows) - 1 {
		if j == len(cells) {
			return cellErr
		}
		res := cells[j]
		p.Chord = max(p.Chord, res.chord)
		if res.phiHi > p.PhiHi {
			p.PhiHi, p.PhiStation = res.phiHi, k
		}
		near := math.Inf(1)
		for _, piece := range end.pieces[j] {
			if end.Before {
				near = min(near, -piece.theta.Hi)
			} else {
				near = min(near, piece.theta.Lo)
			}
		}
		if end.Before {
			near = -near
		}
		a, b := end.Last, near
		if end.Before {
			a, b = near, end.Last
		}
		if !(b > a) {
			return m.cellError(k, 0, false)
		}
		// The rectangle splits into Fan pieces along u, each about a station cell wide.
		for q := range end.Fan {
			rl, rh, ok := m.areaRect(splitPoint(a, b, q, end.Fan), splitPoint(a, b, q+1, end.Fan), rows[j], rows[j+1])
			if !ok {
				return m.cellError(k, 0, false)
			}
			p.AreaLo = intervaljet.Down(p.AreaLo + rl)
			p.AreaHi = intervaljet.Up(p.AreaHi + rh)
		}
		for _, piece := range end.pieces[j] {
			cover := intervaljet.Interval{Lo: near, Hi: piece.theta.Hi}
			span := intervaljet.Interval{Lo: intervaljet.Down(piece.theta.Lo - near), Hi: intervaljet.Up(piece.theta.Hi - near)}
			if end.Before {
				cover = intervaljet.Interval{Lo: piece.theta.Lo, Hi: near}
				span = intervaljet.Interval{Lo: intervaljet.Down(near - piece.theta.Hi),
					Hi: intervaljet.Up(near - piece.theta.Lo)}
			}
			base, ok := m.makeBase(cover)
			if !ok {
				return m.cellError(k, 0, false)
			}
			f, w, ok := m.evalBase(base, intervaljet.Interval{Lo: piece.t0, Hi: piece.t1})
			if !ok {
				return m.cellError(k, 0, false)
			}
			r, ok := m.read(f, w)
			if !ok {
				return m.cellError(k, 0, false)
			}
			dt := intervaljet.Interval{Lo: intervaljet.Down(piece.t1 - piece.t0), Hi: intervaljet.Up(piece.t1 - piece.t0)}
			a := r.density.V.Mul(span).Mul(dt)
			p.AreaLo = intervaljet.Down(p.AreaLo + a.Lo)
			p.AreaHi = intervaljet.Up(p.AreaHi + a.Hi)
		}
	}
	return nil
}

// sample bounds, per coordinate, every held vertex's distance from the
// pipe's enclosure at its own station and row (D4.2). It reads F's values
// alone, once per station's base for a regular station.
func (m Member) sample(g Grid, held func(k, j int) r3.Vec) (float64, error) {
	worst := 0.0
	read := func(k int, base pipeBase0, t float64, at r3.Vec) error {
		f, ok := m.evalBase0(base, intervaljet.Point(t))
		if !ok {
			return m.cellError(k, 0, false)
		}
		worst = max(worst, worldError(at, f))
		return nil
	}
	for k, u := range g.Stations {
		base, ok := m.makeBase0(u)
		if !ok {
			return 0, m.cellError(k, 0, false)
		}
		for j, t := range g.Rows {
			if err := read(k, base, t, held(k, j)); err != nil {
				return 0, err
			}
		}
	}
	// The fan columns of an end column after the last station and of a start column before the first.
	for _, c := range []struct {
		col        *EndColumn
		base, step int
	}{{g.End, len(g.Stations) - 1, 1}, {g.Start, 0, -1}} {
		if c.col == nil {
			continue
		}
		for i := 1; i <= c.col.Fan; i++ {
			k := c.base + c.step*i
			for j, t := range g.Rows {
				base, ok := m.makeBase0(c.col.Station(i, j))
				if !ok {
					return 0, m.cellError(k, 0, false)
				}
				if err := read(k, base, t, held(k, j)); err != nil {
					return 0, err
				}
			}
		}
	}
	return worst, nil
}
