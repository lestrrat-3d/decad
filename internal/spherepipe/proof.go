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
// optional end column after the last station.
type Grid struct {
	Stations []intervaljet.Interval
	Rows     []float64
	End      *EndColumn
}

// Proof is a member strip's proven reading (D4).
type Proof struct {
	Chord, Sample  float64 // as saddlecanal.Proof
	AreaLo, AreaHi float64 // the exact pipe area over the grid's parameter region
	Sign           int     // the strict sign of det[F_u, F_t, ŵ] over every cell
	PhiHi          float64 // an upper bound of φ over the cells
	// PhiStation is the station whose cell gives PhiHi, the first in station order on a tie; the end cells are
	// station len(Grid.Stations). D7 row 17's "has no enclosure" text names it when PhiHi exceeds the rows' φ*.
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

// evalBase encloses F and ŵ over t ∈ T from a u-only base (saddlecanal's
// evalBase with the member's ball radius).
func (m Member) evalBase(base pipeBase, T intervaljet.Interval) (intervaljet.JVec, intervaljet.JVec, bool) {
	zero := intervaljet.Point(0)
	t := intervaljet.Jet{V: T, A: zero, B: intervaljet.Point(1), AA: zero, AB: zero, BB: zero}
	var from, to intervaljet.JVec
	var tau intervaljet.Jet
	switch {
	case T.Hi <= 0.5:
		from, to, tau = base.a1, base.bisector, t.Scale(intervaljet.Point(2))
	case T.Lo >= 0.5:
		from, to = base.bisector, base.a2
		tau = t.Scale(intervaljet.Point(2)).Sub(jconst(intervaljet.Point(1)))
	default:
		return intervaljet.JVec{}, intervaljet.JVec{}, false
	}
	w := from.Mul(jconst(intervaljet.Point(1)).Sub(tau)).Add(to.Mul(tau))
	n, ok := w.Dot(w).Sqrt()
	if !ok {
		return intervaljet.JVec{}, intervaljet.JVec{}, false
	}
	var u, f intervaljet.JVec
	for i := range 3 {
		if u[i], ok = w[i].Div(n); !ok {
			return intervaljet.JVec{}, intervaljet.JVec{}, false
		}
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

func (m Member) read(f, w intervaljet.JVec) (readings, bool) {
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
	// cylinder, whose radial part is (X, Y) about F0.
	dBase, ok := toS.Dot(toS).Sqrt()
	if !ok {
		return readings{}, false
	}
	var dWall intervaljet.Jet
	if m.kind == CylinderWall {
		if dWall, ok = x.Mul(x).Add(y.Mul(y)).Sqrt(); !ok {
			return readings{}, false
		}
	} else {
		for i := range 3 {
			dWall = dWall.Add(f[i].Scale(m.axis[i]))
		}
	}
	g := dBase.Sub(dWall)
	r.monotone = r.progress.Mul(g.DB()).Sub(pb.Mul(g.DA()))
	nn := intervaljet.Dot3(n, n)
	if nn.V.Lo > 0 {
		r.density, ok = nn.Sqrt()
		return r, ok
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
	r.density = intervaljet.Grad{
		V: rv,
		A: intervaljet.Interval{Lo: -ra.Hi, Hi: ra.Hi},
		B: intervaljet.Interval{Lo: -rb.Hi, Hi: rb.Hi},
	}
	return r, ok1 && ok2 && ok3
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

// subResult is one sub-cell's reading.
type subResult struct {
	sign       int
	failed     cellCheck
	aa, ab, bb [3]float64
	phiHi      float64
}

// proveSub reads the sub-cell [u0, u1] × [t0, t1] from the base over its
// station range and the base at its float midpoint um.
func (m Member) proveSub(cellBase, midBase pipeBase, u0, um, u1, t0, t1 float64) (subResult, bool) {
	tm := t0 + (t1-t0)/2
	f, w, ok1 := m.evalBase(cellBase, intervaljet.Interval{Lo: t0, Hi: t1})
	fm, wm, ok2 := m.evalBase(midBase, intervaljet.Point(tm))
	if !ok1 || !ok2 {
		return subResult{}, false
	}
	cell, ok1 := m.read(f, w)
	mid, ok2 := m.read(fm, wm)
	if !ok1 || !ok2 || !(mid.density.V.Lo > 0) {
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
	c := cellBase.a1.Dot(cellBase.a2).V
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
	chord          float64
	areaLo, areaHi float64
	phiHi          float64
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
	cell, at    pipeBase
	ok          bool
}

func (m Member) subBases(a, b float64, q int) []subBase {
	out := make([]subBase, q)
	for i := range q {
		lo, hi := splitPoint(a, b, i, q), splitPoint(a, b, i+1, q)
		s := subBase{lo: lo, mid: lo + (hi-lo)/2, hi: hi}
		var ok1, ok2 bool
		s.cell, ok1 = m.makeBase(intervaljet.Interval{Lo: lo, Hi: hi})
		s.at, ok2 = m.makeBase(intervaljet.Point(s.mid))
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
	h, k := intervaljet.Up(bases[len(bases)-1].hi-bases[0].lo), intervaljet.Up(t1-t0)
	h2, k2, hk := intervaljet.Up(h*h), intervaljet.Up(k*k), intervaljet.Up(h*k)
	// Each coordinate of the error is at most its own bound e_d, so the
	// error's length is at most √(Σ e_d²): the 3-D radius of the bounds.
	sum := 0.0
	for d := range 3 {
		e := intervaljet.Up(intervaljet.Up(aa[d]*h2) + intervaljet.Up(intervaljet.Up(2*ab[d])*hk))
		e = intervaljet.Up(intervaljet.Up(e+intervaljet.Up(bb[d]*k2)) / 8)
		sum = intervaljet.Up(sum + intervaljet.Up(e*e))
	}
	res.chord = intervaljet.Up(math.Sqrt(sum))
	return res, true
}

// maxSplit is the finest split per side of a cell, and rowSplit the extra
// split along t (saddlecanal's).
const (
	maxSplit = 8
	rowSplit = 2
)

// proveRange proves the cell [a, b] × [t0, t1], splitting it q × rowSplit·q
// for q = 1, 2, … maxSplit until every test passes with the chain's sign.
func (m Member) proveRange(a, b, t0, t1 float64, want int) (cellResult, bool) {
	var res cellResult
	ok := false
	for q := 1; q <= maxSplit; q *= 2 {
		res, ok = m.proveCell(m.subBases(a, b, q), t0, t1, rowSplit*q, want)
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
	if ok && res.sign == 0 {
		res.failed |= checkJacobian
	}
	return res, ok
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

// areaRect encloses the pipe area over [a, b] × [t0, t1], split
// areaSplitU × areaSplitT (cellArea per sub-cell).
func (m Member) areaRect(a, b, t0, t1 float64) (float64, float64, bool) {
	if !(b > a) {
		return 0, 0, true
	}
	lo, hi := 0.0, 0.0
	for _, sb := range m.subBases(a, b, areaSplitU) {
		if !sb.ok {
			return 0, 0, false
		}
		for j := range areaSplitT {
			s0, s1 := splitPoint(t0, t1, j, areaSplitT), splitPoint(t0, t1, j+1, areaSplitT)
			sm := s0 + (s1-s0)/2
			f, w, ok1 := m.evalBase(sb.cell, intervaljet.Interval{Lo: s0, Hi: s1})
			fm, wm, ok2 := m.evalBase(sb.at, intervaljet.Point(sm))
			if !ok1 || !ok2 {
				return 0, 0, false
			}
			cell, ok1 := m.read(f, w)
			mid, ok2 := m.read(fm, wm)
			if !ok1 || !ok2 || !(mid.density.V.Lo > 0) {
				return 0, 0, false
			}
			l, h := cellArea(mid.density, cell.density, sb.lo, sb.hi, sb.mid, s0, s1, sm)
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
func worldError(held r3.Vec, f intervaljet.JVec) float64 {
	h := [3]float64{held.X, held.Y, held.Z}
	e := 0.0
	for i := range 3 {
		v := f[i].V
		e = max(e, intervaljet.Up(h[i]-v.Lo), intervaljet.Up(v.Hi-h[i]))
	}
	return e
}

// Prove proves the member's strip over g; held(k, j) is the held vertex at station k (the end column is
// station len(g.Stations)) and row j. want is the chain's Jacobian sign (+1 or −1), or 0 for the chain's first
// member, whose first cell then sets it. A cell of another sign refuses "folds" (D7 row 17).
//
// Each cell [u_k, u_{k+1}] × [t_j, t_{j+1}], with the end stations' hulls,
// must pass D4.1's three tests and have a1·a2 inside (−1, 1); a cell too
// wide to decide them is split, up to maxSplit sub-cells a side. The area
// enclosure takes the outer station range for AreaHi and the inner one for
// AreaLo (D4.3). held must not be nil.
func Prove(ctx context.Context, m Member, g Grid, want int, held func(k, j int) r3.Vec) (Proof, error) {
	n, rows := len(g.Stations)-1, g.Rows
	mr := len(rows) - 1
	if n < 1 || mr < 1 || rows[0] != 0 || rows[mr] != 1 || want < -1 || want > 1 {
		return Proof{}, fmt.Errorf("%w: the sphere chain's member %d has no strip grid", decaderr.ErrUnsupported,
			m.index)
	}
	for j := 1; j <= mr; j++ {
		if !(rows[j] > rows[j-1]) {
			return Proof{}, fmt.Errorf("%w: the sphere chain's rows are not increasing", decaderr.ErrUnsupported)
		}
	}
	for _, s := range g.Stations {
		if !s.FiniteOrdered() {
			return Proof{}, refuseHalfTurn()
		}
	}
	if g.End != nil && (len(g.End.U) != mr+1 || len(g.End.pieces) != mr || len(g.End.gapHi) != mr ||
		g.Stations[n].Lo != g.End.Last || g.Stations[n].Hi != g.End.Last) {
		return Proof{}, m.cellError(n, 0, false)
	}
	outer := func(k int) (float64, float64) { return g.Stations[k].Lo, g.Stations[k+1].Hi }
	// The chain's sign comes from the first cell when the caller has none.
	if want == 0 {
		a, b := outer(0)
		res, ok := m.proveRange(a, b, rows[0], rows[1], 0)
		if !ok || res.failed != 0 {
			return Proof{}, m.cellError(0, res.failed, ok)
		}
		want = res.sign
	}
	cells := make([]cellResult, n*mr)
	workers := orderedwork.EachWorkers(n, 64)
	if _, err := orderedwork.Each(n, workers, 8, ctx.Err, func(k int) error {
		a, b := outer(k)
		edge := g.Stations[k].Lo != g.Stations[k].Hi || g.Stations[k+1].Lo != g.Stations[k+1].Hi
		for j := range mr {
			res, ok := m.proveRange(a, b, rows[j], rows[j+1], want)
			if !ok || res.failed != 0 {
				return m.cellError(k, res.failed, ok)
			}
			if res.areaLo, res.areaHi, ok = m.areaRect(a, b, rows[j], rows[j+1]); !ok {
				return m.cellError(k, 0, false)
			}
			if edge {
				// The area over the true range is at least that over any
				// range inside it: the inner station range.
				if res.areaLo, _, ok = m.areaRect(g.Stations[k].Hi, g.Stations[k+1].Lo, rows[j], rows[j+1]); !ok {
					return m.cellError(k, 0, false)
				}
			}
			cells[k*mr+j] = res
		}
		return nil
	}); err != nil {
		return Proof{}, err
	}
	if err := ctx.Err(); err != nil {
		return Proof{}, err
	}
	p := Proof{Sign: want}
	for i, res := range cells {
		p.Chord = max(p.Chord, res.chord)
		if res.phiHi > p.PhiHi {
			p.PhiHi, p.PhiStation = res.phiHi, i/mr
		}
		p.AreaLo = intervaljet.Down(p.AreaLo + res.areaLo)
		p.AreaHi = intervaljet.Up(p.AreaHi + res.areaHi)
	}
	if g.End != nil {
		if err := m.proveEnd(g, want, &p); err != nil {
			return Proof{}, err
		}
	}
	sample, err := m.sample(g, held)
	if err != nil {
		return Proof{}, err
	}
	p.Sample = proofbound.Radius3D(sample)
	p.Chord = proofbound.AbsSumUpper(p.Chord, p.Sample)
	if slices.ContainsFunc([]float64{p.Chord, p.AreaLo, p.AreaHi, p.PhiHi}, proofbound.IsNonFinite) {
		return Proof{}, m.cellError(0, 0, false)
	}
	return p, nil
}

// proveEnd proves the end cells over the covering rectangle
// [Last, gapHi[j]] × [t_j, t_{j+1}] of each row gap and adds their area: per end-curve piece,
// the density over [Last, Θ.Hi] × piece times [Θ.Lo − Last, Θ.Hi − Last]
// times the piece's width in t (D4.6).
func (m Member) proveEnd(g Grid, want int, p *Proof) error {
	end, rows := g.End, g.Rows
	k := len(g.Stations)
	for j := range len(rows) - 1 {
		res, ok := m.proveRange(end.Last, end.gapHi[j], rows[j], rows[j+1], want)
		if !ok || res.failed != 0 {
			return m.cellError(k, res.failed, ok)
		}
		p.Chord = max(p.Chord, res.chord)
		if res.phiHi > p.PhiHi {
			p.PhiHi, p.PhiStation = res.phiHi, k
		}
		for _, piece := range end.pieces[j] {
			base, ok := m.makeBase(intervaljet.Interval{Lo: end.Last, Hi: piece.theta.Hi})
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
			span := intervaljet.Interval{Lo: intervaljet.Down(piece.theta.Lo - end.Last),
				Hi: intervaljet.Up(piece.theta.Hi - end.Last)}
			dt := intervaljet.Interval{Lo: intervaljet.Down(piece.t1 - piece.t0), Hi: intervaljet.Up(piece.t1 - piece.t0)}
			a := r.density.V.Mul(span).Mul(dt)
			p.AreaLo = intervaljet.Down(p.AreaLo + a.Lo)
			p.AreaHi = intervaljet.Up(p.AreaHi + a.Hi)
		}
	}
	return nil
}

// sample bounds, per coordinate, every held vertex's distance from the
// pipe's enclosure at its own station and row (D4.2).
func (m Member) sample(g Grid, held func(k, j int) r3.Vec) (float64, error) {
	worst := 0.0
	point := func(k int, u intervaljet.Interval, t float64) (intervaljet.JVec, error) {
		base, ok := m.makeBase(u)
		if !ok {
			return intervaljet.JVec{}, m.cellError(k, 0, false)
		}
		f, _, ok := m.evalBase(base, intervaljet.Point(t))
		if !ok {
			return intervaljet.JVec{}, m.cellError(k, 0, false)
		}
		return f, nil
	}
	for k, u := range g.Stations {
		for j, t := range g.Rows {
			f, err := point(k, u, t)
			if err != nil {
				return 0, err
			}
			worst = max(worst, worldError(held(k, j), f))
		}
	}
	if g.End != nil {
		k := len(g.Stations)
		for j, t := range g.Rows {
			f, err := point(k, g.End.U[j], t)
			if err != nil {
				return 0, err
			}
			worst = max(worst, worldError(held(k, j), f))
		}
	}
	return worst, nil
}
