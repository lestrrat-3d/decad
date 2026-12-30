package saddlecanal

import (
	"context"
	"fmt"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/crossbore"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Proof is the proven reading of a held strip. Chord bounds the distance
// between every point of a held strip triangle and the exact fillet at the
// same parameters (θ, t), the held vertices' own rounding included. AreaLo
// and AreaHi enclose the exact area of the fillet. ShaftLo and ShaftHi
// enclose the area of the larger cylinder between the seam and T1, which the
// fillet removes from that wall; BoreLo and BoreHi the area of the bore
// between the seam and T2.
type Proof struct {
	Chord, Sample    float64
	AreaLo, AreaHi   float64
	ShaftLo, ShaftHi float64
	BoreLo, BoreHi   float64
}

// cellCheck names a test a cell must pass. Each failure refuses the fillet.
type cellCheck int

const (
	// checkJacobian is JacobianSign·det[F_θ, F_t, u] > 0: the pipe is
	// regular, so its envelope is the surface the ball sweeps, wound as for a
	// small ball.
	checkJacobian cellCheck = 1 << iota
	// checkProgress is ∂Φ/∂θ > 0, Φ the angle of (F_y, F_z) about the bore's
	// axis: every row runs once around the bore.
	checkProgress
	// checkMonotone is ∂(Φ, G)/∂(θ, t) > 0, G the distance from the larger
	// wall on the ball's side less the distance from the bore, negative on T1
	// and positive on T2 for either side: at a fixed Φ, G grows with t, so no
	// two parameters share a point and the strip is embedded.
	checkMonotone
)

// JacobianSign is the sign det[F_θ, F_t, u] takes on a pipe whose ball is
// small against the centre curve's curvature: +1 when the ball lies inside the
// larger cylinder and −1 outside it. As ρ → 0, F_θ → c′ and the determinant
// tends to ρ·det[c′, u_t, u] = −ρ·ω·(c′·ê), with ê the unit axis about which
// u turns from a1 to a2 and ω > 0 its turning speed. The arc's angle stays
// inside (0, π) at every θ (its cosine σ1·r'·cos²θ/R' lies in (−1, 1)), so
// ê·c′ keeps one sign around the loop, which θ = 0 shows: there c′ = r'·ẑ, and
// the arc turns about −ẑ inside the larger cylinder (a1 in the first quadrant
// of the (x, y) plane, a2 = −ŷ) and about +ẑ outside it (a1 in the third).
// A cell with the other sign lies past a fold.
func (c Canal) JacobianSign() float64 { return -c.sigma1() }

// thetaBase holds the calculations that depend on θ but not t. Its values are
// copied into each evaluation and never mutated.
type thetaBase struct {
	centre   intervaljet.JVec
	a1, a2   intervaljet.JVec
	bisector intervaljet.JVec
}

// makeThetaBase encloses the θ-only part of F over sin θ ∈ S and cos θ ∈ C,
// with partial derivatives to second order.
func (c Canal) makeThetaBase(S, C intervaljet.Interval) (thetaBase, bool) {
	zero := intervaljet.JetConst(intervaljet.Point(0))
	s := intervaljet.Jet{
		V: S, A: C, B: intervaljet.Point(0),
		AA: S.Neg(), AB: intervaljet.Point(0), BB: intervaljet.Point(0),
	}
	co := intervaljet.Jet{
		V: C, A: S.Neg(), B: intervaljet.Point(0),
		AA: C.Neg(), AB: intervaljet.Point(0), BB: intervaljet.Point(0),
	}
	rpIV, RpIV := c.offsetIV()
	Rp, rp := intervaljet.JetConst(RpIV), intervaljet.JetConst(rpIV)
	rpc := rp.Mul(co)
	x, ok := Rp.Mul(Rp).Sub(rpc.Mul(rpc)).Sqrt()
	if !ok {
		return thetaBase{}, false
	}
	a1x, ok1 := x.Div(Rp)
	a1y, ok2 := rpc.Div(Rp)
	if !ok1 || !ok2 {
		return thetaBase{}, false
	}
	a1 := intervaljet.JVec{a1x, a1y, zero}
	if c.Outside {
		// σ1 = +1: the ball touches the larger wall on the side of its axis.
		a1 = intervaljet.JVec{a1x.Neg(), a1y.Neg(), zero}
	}
	a2 := intervaljet.JVec{zero, co.Neg(), s.Neg()}
	// The arc runs from a1 through the bisector b̂ = (a1 + a2)/|a1 + a2| to
	// a2, each half the normalised blend of its two ends.
	mid := a1.Add(a2)
	mn, ok := mid.Dot(mid).Sqrt()
	if !ok {
		return thetaBase{}, false
	}
	var bisector intervaljet.JVec
	for i := range 3 {
		if bisector[i], ok = mid[i].Div(mn); !ok {
			return thetaBase{}, false
		}
	}
	return thetaBase{centre: intervaljet.JVec{x, rpc, rp.Mul(s)}, a1: a1, a2: a2, bisector: bisector}, true
}

// evalBase encloses F and the blend direction using a θ-only base.
func (c Canal) evalBase(base thetaBase, T intervaljet.Interval) (intervaljet.JVec, intervaljet.JVec, bool) {
	t := intervaljet.Jet{
		V: T, A: intervaljet.Point(0), B: intervaljet.Point(1),
		AA: intervaljet.Point(0), AB: intervaljet.Point(0), BB: intervaljet.Point(0),
	}
	var from, to intervaljet.JVec
	var tau intervaljet.Jet
	switch {
	case T.Hi <= 0.5:
		from, to, tau = base.a1, intervaljet.JVec{}, t.Scale(intervaljet.Point(2))
	case T.Lo >= 0.5:
		from, to = intervaljet.JVec{}, base.a2
		tau = t.Scale(intervaljet.Point(2)).Sub(intervaljet.JetConst(intervaljet.Point(1)))
	default:
		return intervaljet.JVec{}, intervaljet.JVec{}, false
	}
	for i := range 3 {
		if T.Hi <= 0.5 {
			to[i] = base.bisector[i]
		} else {
			from[i] = base.bisector[i]
		}
	}
	w := from.Mul(intervaljet.JetConst(intervaljet.Point(1)).Sub(tau)).Add(to.Mul(tau))
	n, ok := w.Dot(w).Sqrt()
	if !ok {
		return intervaljet.JVec{}, intervaljet.JVec{}, false
	}
	var u, f intervaljet.JVec
	for i := range 3 {
		if u[i], ok = w[i].Div(n); !ok {
			return intervaljet.JVec{}, intervaljet.JVec{}, false
		}
		f[i] = base.centre[i].Add(u[i].Scale(intervaljet.Point(c.Rho)))
	}
	return f, u, true
}

// eval preserves the non-reusing evaluation path for callers without a base.
func (c Canal) eval(S, C, T intervaljet.Interval) (intervaljet.JVec, intervaljet.JVec, bool) {
	base, ok := c.makeThetaBase(S, C)
	if !ok {
		return intervaljet.JVec{}, intervaljet.JVec{}, false
	}
	return c.evalBase(base, T)
}

// readings are the cell's tested quantities with their gradients: the
// Jacobian det[F_θ, F_t, u], the progress numerator F_y·∂θF_z − F_z·∂θF_y,
// the embedding Jacobian of (Φ, G) times |F_yz|², and the area density
// |F_θ × F_t|.
type readings struct{ jac, progress, monotone, density intervaljet.Grad }

func (c Canal) read(f, u intervaljet.JVec) (readings, bool) {
	var ft, fu, fv, uv [3]intervaljet.Grad
	for i := range 3 {
		ft[i], fu[i], fv[i], uv[i] = f[i].DA(), f[i].DB(), f[i].Grad(), u[i].Grad()
	}
	n := intervaljet.Cross3(ft, fu)
	var r readings
	r.jac = intervaljet.Dot3(n, uv)
	r.progress = fv[1].Mul(ft[2]).Sub(fv[2].Mul(ft[1]))
	pb := fv[1].Mul(fu[2]).Sub(fv[2].Mul(fu[1]))
	dxy, ok1 := f[0].Mul(f[0]).Add(f[1].Mul(f[1])).Sqrt()
	dyz, ok2 := f[1].Mul(f[1]).Add(f[2].Mul(f[2])).Sqrt()
	if !ok1 || !ok2 {
		return readings{}, false
	}
	// G = σ1·(|F_xy| − R) − (|F_yz| − r), the distance from the larger wall on
	// the ball's side less the distance from the bore; its partials are those
	// of σ1·|F_xy| − |F_yz|.
	g := dxy.Add(dyz).Neg()
	if c.Outside {
		g = dxy.Sub(dyz)
	}
	r.monotone = r.progress.Mul(g.DB()).Sub(pb.Mul(g.DA()))
	nn := intervaljet.Dot3(n, n)
	if nn.V.Lo > 0 {
		var ok bool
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

// cellResult is one (θ, t) cell's reading.
type cellResult struct {
	chord          float64
	areaLo, areaHi float64
	failed         cellCheck
}

// subResult is one sub-cell's reading: the failed tests, the largest
// second partials of each coordinate, and the area over it.
type subResult struct {
	failed         cellCheck
	aa, ab, bb     [3]float64
	areaLo, areaHi float64
}

// proveSub reads the sub-cell sin θ ∈ S, cos θ ∈ C, t ∈ [t0, t1], with θ
// within h/2 (h ≥ hLo) of its midpoint, whose sin and cos are sMid and cMid.
// Each tested quantity is enclosed by its mean-value form about the midpoint
// (θ_mid, t_mid).
func (c Canal) proveSub(S, C, sMid, cMid intervaljet.Interval, t0, t1, hLo, h float64) (subResult, bool) {
	return c.proveSubWithBases(S, C, sMid, cMid, t0, t1, hLo, h, nil, nil)
}

func (c Canal) proveSubWithBases(S, C, sMid, cMid intervaljet.Interval, t0, t1, hLo, h float64,
	cellBase, midBase *thetaBase) (subResult, bool) {
	tMid := t0 + (t1-t0)/2
	var f, u, fm, um intervaljet.JVec
	var ok1, ok2 bool
	if cellBase == nil {
		f, u, ok1 = c.eval(S, C, intervaljet.Interval{Lo: t0, Hi: t1})
	} else {
		f, u, ok1 = c.evalBase(*cellBase, intervaljet.Interval{Lo: t0, Hi: t1})
	}
	if midBase == nil {
		fm, um, ok2 = c.eval(sMid, cMid, intervaljet.Point(tMid))
	} else {
		fm, um, ok2 = c.evalBase(*midBase, intervaljet.Point(tMid))
	}
	if !ok1 || !ok2 {
		return subResult{}, false
	}
	cell, ok1 := c.read(f, u)
	mid, ok2 := c.read(fm, um)
	if !ok1 || !ok2 || !(mid.density.V.Lo > 0) {
		return subResult{}, false
	}
	half := intervaljet.Up(h / 2)
	dTheta := intervaljet.Interval{Lo: -half, Hi: half}
	dT := intervaljet.Interval{Lo: intervaljet.Down(t0 - tMid), Hi: intervaljet.Up(t1 - tMid)}
	var res subResult
	jac := intervaljet.MeanValue(mid.jac, cell.jac, dTheta, dT)
	if c.JacobianSign() < 0 {
		jac = jac.Neg()
	}
	if !(jac.Lo > 0) {
		res.failed |= checkJacobian
	}
	if !(intervaljet.MeanValue(mid.progress, cell.progress, dTheta, dT).Lo > 0) {
		res.failed |= checkProgress
	}
	if !(intervaljet.MeanValue(mid.monotone, cell.monotone, dTheta, dT).Lo > 0) {
		res.failed |= checkMonotone
	}
	for i := range 3 {
		res.aa[i], res.ab[i], res.bb[i] = f[i].AA.Abs(), f[i].AB.Abs(), f[i].BB.Abs()
	}
	// The area over the sub-cell: the density at the midpoint times h·k, plus
	// the integral of the density's change from the midpoint. Writing its
	// gradient as the midpoint of its enclosure plus a deviation, the
	// midpoint's term integrates to zero over the symmetric cell, and the
	// deviation's is at most half the enclosure's width times
	// ∫|θ − θ_mid| = (h²/4)·k, or ∫|t − t_mid| = h·(k²/4).
	k, kLo := intervaljet.Up(t1-t0), intervaljet.Down(t1-t0)
	rem := intervaljet.Up(
		intervaljet.Up(intervaljet.Up(cell.density.A.Width()/2)*intervaljet.Up(intervaljet.Up(intervaljet.Up(h*h)/4)*k)) +
			intervaljet.Up(intervaljet.Up(cell.density.B.Width()/2)*intervaljet.Up(h*intervaljet.Up(intervaljet.Up(k*k)/4))))
	res.areaLo = intervaljet.Down(intervaljet.Down(intervaljet.Down(mid.density.V.Lo*hLo)*kLo) - rem)
	res.areaHi = intervaljet.Up(intervaljet.Up(intervaljet.Up(mid.density.V.Hi*h)*k) + rem)
	return res, true
}

// proveCell reads station cell k and row cell [t0, t1] split into q × qt
// sub-cells. The chord of a held triangle on the whole cell is at most
// |F_θθ|·h²/8 + |F_θt|·h·k/4 + |F_tt|·k²/8 per coordinate, the bound of
// linear interpolation on a triangle of the cell with each second partial's
// largest value over the sub-cells.
func (c Canal) proveCell(tr trig, k int, t0, t1 float64, q, qt int) (cellResult, bool) {
	return c.proveCellWithBases(tr, k, t0, t1, q, qt, nil, nil)
}

func (c Canal) proveCellWithBases(tr trig, k int, t0, t1 float64, q, qt int,
	cellBase, midBase *thetaBase) (cellResult, bool) {
	var res cellResult
	var aa, ab, bb [3]float64
	hsLo, hs := intervaljet.Down(tr.hLo/float64(q)), intervaljet.Up(tr.hHi/float64(q))
	for i := range q {
		S, C, sMid, cMid := tr.sub(k, i, q)
		for j := range qt {
			s0 := t0 + (t1-t0)*float64(j)/float64(qt)
			s1 := t0 + (t1-t0)*float64(j+1)/float64(qt)
			if j == qt-1 {
				s1 = t1
			}
			var sub subResult
			var ok bool
			if q == 1 {
				sub, ok = c.proveSubWithBases(S, C, sMid, cMid, s0, s1, hsLo, hs, cellBase, midBase)
			} else {
				sub, ok = c.proveSub(S, C, sMid, cMid, s0, s1, hsLo, hs)
			}
			if !ok {
				return cellResult{}, false
			}
			res.failed |= sub.failed
			for d := range 3 {
				aa[d], ab[d], bb[d] = max(aa[d], sub.aa[d]), max(ab[d], sub.ab[d]), max(bb[d], sub.bb[d])
			}
			res.areaLo = intervaljet.Down(res.areaLo + sub.areaLo)
			res.areaHi = intervaljet.Up(res.areaHi + sub.areaHi)
		}
	}
	h, kk := tr.hHi, intervaljet.Up(t1-t0)
	h2, k2, hk := intervaljet.Up(h*h), intervaljet.Up(kk*kk), intervaljet.Up(h*kk)
	for d := range 3 {
		e := intervaljet.Up(intervaljet.Up(intervaljet.Up(aa[d]*h2)/8) + intervaljet.Up(intervaljet.Up(ab[d]*hk)/4))
		res.chord = max(res.chord, intervaljet.Up(e+intervaljet.Up(intervaljet.Up(bb[d]*k2)/8)))
	}
	return res, true
}

// trig holds the enclosures of sin and cos at the stations, at the cells'
// midpoints, and the cell width.
type trig struct {
	s, c       []intervaljet.Interval // stations k/n, k = 0 … n
	sMid, cMid []intervaljet.Interval // midpoints (2k + 1)/(2n)
	hLo, hHi   float64
}

func ratIV(q proofbound.RatInterval) intervaljet.Interval {
	return intervaljet.Interval{Lo: proofbound.RatFloatDown(q.Lo), Hi: proofbound.RatFloatUp(q.Hi)}
}

func stationTrig(n int) trig {
	t := trig{
		s: make([]intervaljet.Interval, n+1), c: make([]intervaljet.Interval, n+1),
		sMid: make([]intervaljet.Interval, n), cMid: make([]intervaljet.Interval, n),
	}
	memo := proofbound.NewTurnTrigMemo()
	for k := 0; k <= n; k++ {
		s, c := memo.SinCos(big.NewRat(int64(k), int64(n)))
		t.s[k], t.c[k] = ratIV(s), ratIV(c)
	}
	for k := range n {
		s, c := memo.SinCos(big.NewRat(int64(2*k+1), int64(2*n)))
		t.sMid[k], t.cMid[k] = ratIV(s), ratIV(c)
	}
	nn := big.NewRat(int64(n), 1)
	t.hLo = proofbound.RatFloatDown(new(big.Rat).Quo(new(big.Rat).Mul(big.NewRat(2, 1), proofbound.PiLower), nn))
	t.hHi = proofbound.RatFloatUp(new(big.Rat).Quo(new(big.Rat).Mul(big.NewRat(2, 1), proofbound.PiUpper), nn))
	return t
}

// cell returns the enclosures of sin and cos over station cell k: n is a
// multiple of four, so neither has an extremum inside a cell and the hull of
// the two ends holds the whole cell.
func (t trig) cell(k int) (intervaljet.Interval, intervaljet.Interval) {
	return t.s[k].Hull(t.s[k+1]), t.c[k].Hull(t.c[k+1])
}

// sub returns sub-cell i of q of station cell k: the enclosures of sin and
// cos over it and at its midpoint. Each comes from station k's by the angle
// sum with the offset δ = (i + f)·h/q, whose sine and cosine are enclosed by
// x − x³/6 ≤ sin x ≤ x and 1 − x²/2 ≤ cos x ≤ 1 − x²/2 + x⁴/24 on [0, h].
func (t trig) sub(k, i, q int) (
	intervaljet.Interval, intervaljet.Interval, intervaljet.Interval, intervaljet.Interval,
) {
	if q == 1 {
		S, C := t.cell(k)
		return S, C, t.sMid[k], t.cMid[k]
	}
	at := func(num float64) (intervaljet.Interval, intervaljet.Interval) {
		d := intervaljet.Interval{
			Lo: intervaljet.Down(intervaljet.Down(t.hLo*num) / float64(q)),
			Hi: intervaljet.Up(intervaljet.Up(t.hHi*num) / float64(q)),
		}
		d3 := d.Mul(d).Mul(d)
		sd := intervaljet.Interval{Lo: intervaljet.Down(d.Lo - intervaljet.Up(d3.Hi/6)), Hi: d.Hi}
		d2 := d.Sq()
		cd := intervaljet.Interval{
			Lo: intervaljet.Down(1 - intervaljet.Up(d2.Hi/2)),
			Hi: intervaljet.Up(intervaljet.Up(1-intervaljet.Down(d2.Lo/2)) + intervaljet.Up(d2.Sq().Hi/24)),
		}
		return t.s[k].Mul(cd).Add(t.c[k].Mul(sd)), t.c[k].Mul(cd).Sub(t.s[k].Mul(sd))
	}
	s0, c0 := at(float64(i))
	s1, c1 := at(float64(i + 1))
	sm, cm := at(float64(i) + 0.5)
	return s0.Hull(s1), c0.Hull(c1), sm, cm
}

// maxSplit is the finest split per side of a cell.
const maxSplit = 8

// rowSplit is the extra split of every cell along t. A row cell is wider in
// t than a station cell in θ, so the t term of the area remainder dominates;
// halving the sub-cells' width in t quarters it, at about a third more
// proof time (at R = 15, r = 5, ρ = 1 outside the rod the area enclosure
// narrows from 7.4 mm² to 1.7 mm²).
const rowSplit = 2

// Strip is the part of a strip's proof that reads only the canal and its
// rows: the cell bounds, the exact point of each station and row and the two
// wall areas, all in local coordinates. Two mouths of equal radii have the same Strip. Prove
// never writes it.
type Strip struct {
	c              Canal
	tr             trig
	rows           []float64
	chord          float64
	areaLo, areaHi float64
	// points[k*len(rows)+j] encloses the exact point of station k and row j.
	// It is nil in a strip read once, whose Prove encloses them as it goes.
	points [][3]intervaljet.Interval
	// The wall areas of Proof; wallsOK is false when they have no enclosure.
	shaftLo, shaftHi, boreLo, boreHi float64
	wallsOK                          bool
}

// Of reports whether s was proven for the canal c and rows.
func (s *Strip) Of(c Canal, rows []float64) bool {
	return s.c == c && slices.Equal(s.rows, rows)
}

// ProveStrip proves the strip of the fillet c with the given rows over the
// Stations station cells and encloses the exact point of each station and
// row. Every cell must pass checkJacobian, checkProgress and checkMonotone; a
// cell too wide to decide them is split, up to maxSplit sub-cells a side. A
// strip that more than one mouth reads is shared and keeps the points.
func ProveStrip(ctx context.Context, c Canal, rows []float64, shared bool) (*Strip, error) {
	const n = Stations
	if !c.Exists() {
		return nil, fmt.Errorf("%w: the saddle canal's offset cylinders do not meet in a loop", decaderr.ErrDegenerate)
	}
	m := len(rows) - 1
	if m < 1 || rows[0] != 0 || rows[m] != 1 {
		return nil, fmt.Errorf("%w: the saddle fillet's rows do not span the arc", decaderr.ErrUnsupported)
	}
	tr := stationTrig(n)
	cells := make([]cellResult, n*m)
	fail := func(k int, what string) error {
		return fmt.Errorf("%w: the saddle fillet's cell at station %d %s", decaderr.ErrUnsupported, k, what)
	}
	workers := orderedwork.EachWorkers(n, 64)
	if _, err := orderedwork.Each(n, workers, 8, ctx.Err, func(k int) error {
		var basesReady bool
		var cellBase, midBase thetaBase
		var cellBaseOK, midBaseOK bool
		for j := range m {
			// A cell whose enclosures are too wide to decide a test is split
			// into finer sub-cells, up to maxSplit per side.
			var res cellResult
			ok := false
			for q := 1; q <= maxSplit; q *= 2 {
				if q == 1 {
					if !basesReady {
						S, C, sMid, cMid := tr.sub(k, 0, 1)
						cellBase, cellBaseOK = c.makeThetaBase(S, C)
						midBase, midBaseOK = c.makeThetaBase(sMid, cMid)
						basesReady = true
					}
					if cellBaseOK && midBaseOK {
						res, ok = c.proveCellWithBases(tr, k, rows[j], rows[j+1], q, q*rowSplit, &cellBase, &midBase)
					} else {
						res, ok = cellResult{}, false
					}
				} else {
					res, ok = c.proveCell(tr, k, rows[j], rows[j+1], q, q*rowSplit)
				}
				if ok && res.failed == 0 {
					break
				}
			}
			if !ok {
				return fail(k, "has no enclosure")
			}
			switch failed := res.failed; {
			case failed&checkJacobian != 0:
				return fail(k, "folds: the pipe is not regular there")
			case failed&checkProgress != 0:
				return fail(k, "does not run on around the bore")
			case failed&checkMonotone != 0:
				return fail(k, "is not embedded")
			}
			cells[k*m+j] = res
		}
		return nil
	}); err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	s := &Strip{c: c, tr: tr, rows: slices.Clone(rows)}
	for _, res := range cells {
		s.chord = max(s.chord, res.chord)
		s.areaLo = intervaljet.Down(s.areaLo + res.areaLo)
		s.areaHi = intervaljet.Up(s.areaHi + res.areaHi)
	}
	if shared {
		s.points = make([][3]intervaljet.Interval, 0, n*(m+1))
		if err := s.eachPoint(func(_, _ int, f [3]intervaljet.Interval) {
			s.points = append(s.points, f)
		}); err != nil {
			return nil, err
		}
	}
	s.shaftLo, s.shaftHi, s.boreLo, s.boreHi, s.wallsOK = c.wallAreas(tr)
	return s, nil
}

// eachPoint calls visit with the enclosure of the exact point of each station
// k and row j, in that order.
func (s *Strip) eachPoint(visit func(k, j int, f [3]intervaljet.Interval)) error {
	for k := range Stations {
		base, baseOK := s.c.makeThetaBase(s.tr.s[k], s.tr.c[k])
		for j, row := range s.rows {
			var f intervaljet.JVec
			ok := baseOK
			if ok {
				f, _, ok = s.c.evalBase(base, intervaljet.Point(row))
			}
			if !ok {
				return fmt.Errorf("%w: the saddle fillet's cell at station %d has no point enclosure",
					decaderr.ErrUnsupported, k)
			}
			visit(k, j, [3]intervaljet.Interval{f[0].V, f[1].V, f[2].V})
		}
	}
	return nil
}

// Prove is ProveStrip read against one held strip.
func Prove(ctx context.Context, c Canal, rows []float64, pose crossbore.Pose,
	held func(k, j int) r3.Vec) (Proof, error) {
	s, err := ProveStrip(ctx, c, rows, false)
	if err != nil {
		return Proof{}, err
	}
	return s.Prove(pose, held)
}

// Prove reads the held strip against s. held(k, j) returns the held world
// vertex of station k and row j, which pose maps from local coordinates.
func (s *Strip) Prove(pose crossbore.Pose, held func(k, j int) r3.Vec) (Proof, error) {
	p := Proof{Chord: s.chord, AreaLo: s.areaLo, AreaHi: s.areaHi}
	// Every held vertex against the exact point at its own station.
	read := func(k, j int, f [3]intervaljet.Interval) {
		p.Sample = max(p.Sample, worldError(held(k, j), f, pose))
	}
	if s.points == nil {
		if err := s.eachPoint(read); err != nil {
			return Proof{}, err
		}
	}
	for i, f := range s.points {
		read(i/len(s.rows), i%len(s.rows), f)
	}
	p.Sample = proofbound.Radius3D(p.Sample)
	p.Chord = proofbound.AbsSumUpper(proofbound.Radius3D(p.Chord), p.Sample)
	p.ShaftLo, p.ShaftHi, p.BoreLo, p.BoreHi = s.shaftLo, s.shaftHi, s.boreLo, s.boreHi
	if !s.wallsOK {
		return Proof{}, fmt.Errorf("%w: the saddle fillet's wall areas have no enclosure", decaderr.ErrUnsupported)
	}
	if slices.ContainsFunc([]float64{p.Chord, p.AreaHi, p.ShaftHi, p.BoreHi}, proofbound.IsNonFinite) {
		return Proof{}, fmt.Errorf("%w: the saddle fillet has no finite bound", decaderr.ErrUnsupported)
	}
	if !(p.AreaLo > 0) || !(p.ShaftLo > 0) || !(p.BoreLo > 0) {
		return Proof{}, fmt.Errorf("%w: the saddle fillet's areas have no positive enclosure", decaderr.ErrUnsupported)
	}
	return p, nil
}

// worldError bounds the distance between a held world coordinate triple and
// the local enclosure f mapped by pose, per coordinate.
func worldError(held r3.Vec, f [3]intervaljet.Interval, pose crossbore.Pose) float64 {
	h := [3]float64{held.X, held.Y, held.Z}
	shift := [3]float64{pose.Shift.X, pose.Shift.Y, pose.Shift.Z}
	e := 0.0
	for i := range 3 {
		v := f[i]
		if pose.Sign[i] < 0 {
			v = v.Neg()
		}
		a := pose.Axis[i]
		v = v.Add(intervaljet.Point(shift[a]))
		e = max(e, intervaljet.Up(h[a]-v.Lo), intervaljet.Up(v.Hi-h[a]))
	}
	return e
}

// wallAreas encloses the two areas the fillet removes from the walls, each a
// θ integral over the station cells. On cell k the integral of f lies within
// h·f(θ_mid) ± (w/2)·h²/4, w the width of the enclosure of f′ over the cell.
//
// The larger wall loses the region between the seam and T1. Its area over
// the (y, z) projection, where the wall is the graph x = √(R² − y²) with area
// element R/√(R² − y²), is A(r', R') − A(r, R) with
//
//	A(a, b) = ∫₀^{2π} R·a²·sin²θ / (b·√(1 − (a/b)²cos²θ)) dθ,
//
// the substitution y = (R·a/b)·cos θ, z = a·sin θ of the ellipse
// (b/R)²y² + z² = a². T1's ellipse holds the seam's circle y² + z² = r² on
// either side: its semi-axes are r' > r and r'·R/R' > r, the latter because
// (r + ρ)·R > r·(R + ρ) when R > r. The bore loses the band between the seam
// x = √(R² − r²cos²θ) and T2 x = √(R'² − r'²cos²θ) along its generator at
// angle θ, an area ∫ r·|seam − T2| dθ. T2 lies below the seam inside the
// larger cylinder and above it outside, where
// R'² − r'²cos²θ − (R² − r²cos²θ) ≥ 2ρ·(R − r) > 0.
func (c Canal) wallAreas(tr trig) (float64, float64, float64, float64, bool) {
	R, r := intervaljet.GradConst(intervaljet.Point(c.R)), intervaljet.GradConst(intervaljet.Point(c.Bore))
	rpIV, RpIV := c.offsetIV()
	Rp, rp := intervaljet.GradConst(RpIV), intervaljet.GradConst(rpIV)
	one := intervaljet.GradConst(intervaljet.Point(1))
	region := func(s, co, a, b intervaljet.Grad) (intervaljet.Grad, bool) {
		k, ok := a.Div(b)
		if !ok {
			return intervaljet.Grad{}, false
		}
		kc := k.Mul(co)
		root, ok := one.Sub(kc.Mul(kc)).Sqrt()
		if !ok {
			return intervaljet.Grad{}, false
		}
		num := R.Mul(a).Mul(a).Mul(s).Mul(s)
		return num.Div(b.Mul(root))
	}
	shaft := func(s, co intervaljet.Grad) (intervaljet.Grad, bool) {
		outer, ok1 := region(s, co, rp, Rp)
		inner, ok2 := region(s, co, r, R)
		return outer.Sub(inner), ok1 && ok2
	}
	bore := func(_, co intervaljet.Grad) (intervaljet.Grad, bool) {
		seam, ok1 := R.Mul(R).Sub(r.Mul(r).Mul(co).Mul(co)).Sqrt()
		t2, ok2 := Rp.Mul(Rp).Sub(rp.Mul(rp).Mul(co).Mul(co)).Sqrt()
		if c.Outside {
			return r.Mul(t2.Sub(seam)), ok1 && ok2
		}
		return r.Mul(seam.Sub(t2)), ok1 && ok2
	}
	integral := func(f func(s, co intervaljet.Grad) (intervaljet.Grad, bool)) (float64, float64, bool) {
		lo, hi := 0.0, 0.0
		for k := range len(tr.sMid) {
			mid, ok := f(intervaljet.GradConst(tr.sMid[k]), intervaljet.GradConst(tr.cMid[k]))
			if !ok {
				return 0, 0, false
			}
			S, C := tr.cell(k)
			slope, ok := f(intervaljet.Grad{V: S, A: C, B: intervaljet.Point(0)},
				intervaljet.Grad{V: C, A: S.Neg(), B: intervaljet.Point(0)})
			if !ok {
				return 0, 0, false
			}
			rem := intervaljet.Up(intervaljet.Up(slope.A.Width()/2) * intervaljet.Up(intervaljet.Up(tr.hHi*tr.hHi)/4))
			part := mid.V.Mul(intervaljet.Interval{Lo: tr.hLo, Hi: tr.hHi})
			lo = intervaljet.Down(lo + intervaljet.Down(part.Lo-rem))
			hi = intervaljet.Up(hi + intervaljet.Up(part.Hi+rem))
		}
		return lo, hi, true
	}
	sLo, sHi, ok1 := integral(shaft)
	bLo, bHi, ok2 := integral(bore)
	return sLo, sHi, bLo, bHi, ok1 && ok2
}
