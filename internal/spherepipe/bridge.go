package spherepipe

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/r3"
)

// Corner is a bridged corner of a sphere chain: the corner sphere, the outward normal of the flat that touches it
// at its pole, and each seam's direction from the pole into its cylinder's face (D1.3). Vectors need not be unit.
type Corner struct {
	Centre r3.Vec    // C2
	Radius float64   // R2
	Normal r3.Vec    // n, the flat's outward normal; the pole is C2 + R2·n̂
	Out    [2]r3.Vec // ĝ_a, ĝ_b
}

// poleInterval encloses the exact pole C2 + R2·n̂ and the unit normal n̂. ok is false when the normal or the radius
// has no enclosure.
func (c Corner) poleInterval() (ivec, ivec, bool) {
	if !finiteVec(c.Centre) || !finiteVec(c.Normal) || math.IsNaN(c.Radius) || math.IsInf(c.Radius, 0) {
		return ivec{}, ivec{}, false
	}
	n, ok := ipt(c.Normal).unit()
	if !ok {
		return ivec{}, ivec{}, false
	}
	return ipt(c.Centre).add(n.scale(intervaljet.Point(c.Radius))), n, true
}

// Pole is the float image of the corner's pole C2 + R2·n̂, and a bound of its distance from the exact pole. A corner
// with no enclosed pole returns the zero point and an infinite bound.
func (c Corner) Pole() (r3.Vec, float64) {
	p, _, ok := c.poleInterval()
	if !ok {
		return r3.Vec{}, math.Inf(1)
	}
	m := p.mid()
	bound := 0.0
	for i, x := range [3]float64{m.X, m.Y, m.Z} {
		bound = intervaljet.Up(bound + max(intervaljet.Up(p[i].Hi-x), intervaljet.Up(x-p[i].Lo)))
	}
	return m, bound
}

// RStar is the float value of r*_F (D1.4) for base b, used in refusal texts only:
// r*_F = (|P − S|² − R_s²)/(2·(R_s − n̂·(P − S))), the radius at which the ball touching the flat at the pole
// touches the base.
func (c Corner) RStar(b Base) float64 {
	p, _ := c.Pole()
	n, ok := c.Normal.Normalize()
	if !ok {
		return math.NaN()
	}
	d := p.Sub(b.Centre)
	return (d.Dot(d) - b.Radius*b.Radius) / (2 * (b.Radius - n.Dot(d)))
}

// BridgeJunction is LineJunction with the corner's pole as the anchor (D1.4): the root on the pole's side of the
// roots' midpoint, and Q_J beyond W_J along the seam in the direction the pole's seam runs into its cylinder's face
// (away from the pole once d_P > 0). seam (0 or 1) picks c.Out[seam], the seam this junction lies on. It also
// returns the enclosure of d_P = (W_J − P)·ĝ, which is negative when the ball cannot reach past the pole. It refuses
// E2 D7 rows 10 and 12 as LineJunction does.
func BridgeJunction(prev, next Member, c Corner, seam int, g0 r3.Vec, gap, margin float64) (Junction,
	intervaljet.Interval, error) {
	pole, _ := c.Pole()
	cyl := prev
	if prev.kind != CylinderWall {
		cyl = next
	}
	if (seam != 0 && seam != 1) || cyl.kind != CylinderWall || !finiteVec(c.Out[seam]) {
		return Junction{}, intervaljet.Interval{}, refuseUndecidedBall(pole)
	}
	poleI, _, ok := c.poleInterval()
	if !ok {
		return Junction{}, intervaljet.Interval{}, refuseUndecidedBall(pole)
	}
	// ĝ is the cylinder's axis, signed to run the way Out[seam] does.
	out := c.Out[seam]
	cos := out.Dot(cyl.axisF) / out.Len()
	var sign float64
	switch {
	case cos >= 1-axisAlignment:
		sign = 1
	case cos <= -(1 - axisAlignment):
		sign = -1
	default:
		return Junction{}, intervaljet.Interval{}, refuseUndecidedBall(pole)
	}
	j, wall, err := lineJunction(prev, next, g0, gap, margin, pole, sign)
	if err != nil {
		return Junction{}, intervaljet.Interval{}, err
	}
	dP := wall.sub(poleI).dot(cyl.axis.scale(intervaljet.Point(sign)))
	return j, dP, nil
}

// axisAlignment is how far from ±1 the cosine of a seam direction and its cylinder's axis may lie.
const axisAlignment = 1e-9

// pieceOf is the i-th of n equal pieces of the range r, widened outward by one step so neighbours overlap, and
// exact at both ends of r.
func pieceOf(r intervaljet.Interval, i, n int) intervaljet.Interval {
	lo := r.Lo + (r.Hi-r.Lo)*float64(i)/float64(n)
	hi := r.Lo + (r.Hi-r.Lo)*float64(i+1)/float64(n)
	piece := intervaljet.Interval{Lo: max(r.Lo, intervaljet.Down(lo)), Hi: min(r.Hi, intervaljet.Up(hi))}
	if i == 0 {
		piece.Lo = r.Lo
	}
	if i == n-1 {
		piece.Hi = r.Hi
	}
	return piece
}

// clearPiecesFirst and clearPiecesLast are ClearOf's first and last piece count: it starts at 16 and doubles while a
// piece stays undecided.
const (
	clearPiecesFirst = 16
	clearPiecesLast  = 256
)

// ClearOf reports whether, over [u0.Lo, u1.Hi], every ball of the member stays outside the sphere of the given centre
// and radius: |c(u) − centre|² − (radius + r)² has a positive enclosure on every piece (16 pieces, doubled up to
// 256 while undecided) (D1.6). A piece's enclosure of f(u) = |c(u) − centre|² is the intersection of the natural
// enclosure of makeBase and the mean-value form f(m) + f′(U)·(U − m) at the piece's midpoint m, with f′ read from the
// jet's u-derivatives. Both contain f over the piece, so the larger of their lower ends is a proven lower bound.
func (m Member) ClearOf(centre r3.Vec, radius float64, u0, u1 intervaljet.Interval) bool {
	r := u0.Hull(u1)
	if !r.FiniteOrdered() || !finiteVec(centre) || !(radius >= 0) || math.IsInf(radius, 0) {
		return false
	}
	rp := intervaljet.Point(radius).Add(m.r)
	rp2 := rp.Sq()
	at := ipt(centre)
	for n := clearPiecesFirst; n <= clearPiecesLast; n *= 2 {
		allClear := true
		for i := range n {
			d2, ok := m.pieceDistSq(pieceOf(r, i, n), at)
			if !ok || !(d2.Sub(rp2).Lo > 0) {
				allClear = false
				break
			}
		}
		if allClear {
			return true
		}
	}
	return false
}

// pieceDistSq encloses |c(u) − at|² over the station piece U: the natural enclosure of makeBase intersected with the
// mean-value form f(m) + f′(U)·(U − m), m the midpoint of U. By the mean value theorem every u ∈ U has
// f(u) = f(m) + f′(ξ)·(u − m) for some ξ ∈ U, and the jet encloses f′ over all of U, so the form contains f over U.
// ok is false when the piece's base cannot be enclosed. When the midpoint or its base is unusable the natural
// enclosure alone is returned.
func (m Member) pieceDistSq(U intervaljet.Interval, at ivec) (intervaljet.Interval, bool) {
	b, ok := m.makeBase(U)
	if !ok {
		return intervaljet.Interval{}, false
	}
	var nat, df intervaljet.Interval
	for k := range 3 {
		d := b.centre[k].V.Sub(at[k])
		nat = nat.Add(d.Sq())
		df = df.Add(intervaljet.Point(2).Mul(d).Mul(b.centre[k].A))
	}
	mid := 0.5*U.Lo + 0.5*U.Hi
	if !(U.Lo <= mid && mid <= U.Hi) {
		return nat, true
	}
	bm, ok := m.makeBase(intervaljet.Point(mid))
	if !ok {
		return nat, true
	}
	var fm intervaljet.Interval
	for k := range 3 {
		fm = fm.Add(bm.centre[k].V.Sub(at[k]).Sq())
	}
	mv := fm.Add(df.Mul(U.Sub(intervaljet.Point(mid))))
	if !mv.FiniteOrdered() {
		return nat, true
	}
	return intervaljet.Interval{Lo: max(nat.Lo, mv.Lo), Hi: min(nat.Hi, mv.Hi)}, true
}

// ClearOfSeam reports whether, over [u0.Lo, u1.Hi], every ball of the canal member stays outside the sphere (centre,
// radius), where the member's cylinder axis passes within gap of centre (a circle seam, D1.4; the callers' circleSeam
// proves it passes exactly through, and the proof does not use the cylinder's radius). Every ball centre c lies R_c′ from the cylinder's axis, so its distance from the axis line
// through centre is at least R_c′ − gap, and |c − centre|² ≥ (R_c′ − gap)² + a² with a = â·(c − centre) the axial
// coordinate. On each piece it encloses a(u) by the intersection of the natural enclosure of makeBase and the
// mean-value form (as pieceDistSq), and proves (R_c′ − gap)² + min a² − (radius + r)² > 0, where min a² is the lower end
// of the enclosure of a² (zero when the enclosure of a holds 0, so such a piece is undecided unless (R_c′ − gap)²
// alone clears). Pieces as ClearOf: 16, doubled to 256 while undecided. A non-canal member returns false.
//
// ClearOf's quadratic margin is d² at a seam end, d the arc from the seam's wall contact to the corner's pole. Here the
// margin is linear in |a|, so a canal whose balls pass the pole closely is proven where ClearOf's enclosure of the
// squared distance is too wide.
func (m Member) ClearOfSeam(centre r3.Vec, radius, gap float64, u0, u1 intervaljet.Interval) bool {
	r := u0.Hull(u1)
	if !r.FiniteOrdered() || !finiteVec(centre) || !(radius >= 0) || !(gap >= 0) {
		return false
	}
	// Only a canal member has R_c′ > 0 (rcp is zero on a ring or plane member), so this also returns false for any
	// other member.
	perp := m.rcp.Sub(intervaljet.Point(gap))
	if !(perp.Lo > 0) {
		return false
	}
	// room is (R_c′ − gap)² − (radius + r)², the margin before the axial term.
	room := perp.Sq().Sub(intervaljet.Point(radius).Add(m.r).Sq())
	at := ipt(centre)
	for n := clearPiecesFirst; n <= clearPiecesLast; n *= 2 {
		allClear := true
		for i := range n {
			a, ok := m.pieceAxial(pieceOf(r, i, n), at)
			if !ok || !(room.Add(a.Sq()).Lo > 0) {
				allClear = false
				break
			}
		}
		if allClear {
			return true
		}
	}
	return false
}

// pieceAxial encloses a(u) = â·(c(u) − at) over the station piece U: the intersection of the natural enclosure of
// makeBase and the mean-value form a(m) + a′(U)·(U − m), as pieceDistSq. ok is false when the piece's base cannot be
// enclosed.
func (m Member) pieceAxial(U intervaljet.Interval, at ivec) (intervaljet.Interval, bool) {
	b, ok := m.makeBase(U)
	if !ok {
		return intervaljet.Interval{}, false
	}
	var nat, da intervaljet.Interval
	for k := range 3 {
		nat = nat.Add(m.axis[k].Mul(b.centre[k].V.Sub(at[k])))
		da = da.Add(m.axis[k].Mul(b.centre[k].A))
	}
	mid := 0.5*U.Lo + 0.5*U.Hi
	if !(U.Lo <= mid && mid <= U.Hi) {
		return nat, true
	}
	bm, ok := m.makeBase(intervaljet.Point(mid))
	if !ok {
		return nat, true
	}
	var am intervaljet.Interval
	for k := range 3 {
		am = am.Add(m.axis[k].Mul(bm.centre[k].V.Sub(at[k])))
	}
	mv := am.Add(da.Mul(U.Sub(intervaljet.Point(mid))))
	if !mv.FiniteOrdered() {
		return nat, true
	}
	return intervaljet.Interval{Lo: max(nat.Lo, mv.Lo), Hi: min(nat.Hi, mv.Hi)}, true
}

// capStrips is the number of strips of CapBuried's chart over u = tan(t/2) ∈ [0, 1], and capSlices the λ cells of a
// strip.
const (
	capStrips = 64
	capSlices = 8
)

// capFrame holds the enclosures CapBuried's chart reads: the unit normal n̂, the seam tangents û_a and û_b at the
// pole, and the products of C = C2 − S with them.
type capFrame struct {
	ua, ub     ivec
	uab        intervaljet.Interval // û_a·û_b
	cn, ca, cb intervaljet.Interval // n̂·C, û_a·C, û_b·C
	cc         intervaljet.Interval // |C|²
}

// seamTangent is the unit tangent at the pole of the seam circle whose direction into its cylinder is g: g × n̂,
// signed so that it points away from the other seam's side (û·other < 0). ok is false when the sign is undecided.
func seamTangent(g, other, n ivec) (ivec, bool) {
	t, ok := g.cross(n).unit()
	if !ok {
		return ivec{}, false
	}
	switch s := t.dot(other); {
	case s.Hi < 0:
		return t, true
	case s.Lo > 0:
		return t.neg(), true
	}
	return ivec{}, false
}

func (c Corner) capFrame(b Base) (capFrame, bool) {
	_, n, ok := c.poleInterval()
	if !ok || !finiteVec(b.Centre) || !finiteVec(c.Out[0]) || !finiteVec(c.Out[1]) {
		return capFrame{}, false
	}
	ga, ok1 := ipt(c.Out[0]).unit()
	gb, ok2 := ipt(c.Out[1]).unit()
	if !ok1 || !ok2 {
		return capFrame{}, false
	}
	var f capFrame
	var ok3, ok4 bool
	if f.ua, ok3 = seamTangent(ga, gb, n); !ok3 {
		return capFrame{}, false
	}
	if f.ub, ok4 = seamTangent(gb, ga, n); !ok4 {
		return capFrame{}, false
	}
	// The cap's interior angle at the pole must be below π.
	if f.uab = f.ua.dot(f.ub); !(f.uab.Lo > -1) {
		return capFrame{}, false
	}
	cv := ipt(c.Centre).sub(ipt(b.Centre))
	f.cn, f.ca, f.cb, f.cc = n.dot(cv), f.ua.dot(cv), f.ub.dot(cv), cv.dot(cv)
	return f, true
}

// level is L(d) = d·(C2 − S) over the chart cell u ∈ U, λ ∈ Λ: cos t·(n̂·C) + sin t·(w(λ)·C) with
// w(λ) = ((1 − λ)·û_a + λ·û_b)/|…|. ok is false when w has no enclosure.
func (f capFrame) level(U, Lam intervaljet.Interval) (intervaljet.Interval, bool) {
	one := intervaljet.Point(1)
	u2 := U.Sq()
	den := one.Add(u2)
	co, ok1 := one.Sub(u2).Div(den)
	si, ok2 := U.Mul(intervaljet.Point(2)).Div(den)
	a, b := one.Sub(Lam), Lam
	norm2 := a.Sq().Add(a.Mul(b).Mul(f.uab).Mul(intervaljet.Point(2))).Add(b.Sq())
	norm, ok3 := norm2.Sqrt()
	if !ok1 || !ok2 || !ok3 {
		return intervaljet.Interval{}, false
	}
	wc, ok4 := a.Mul(f.ca).Add(b.Mul(f.cb)).Div(norm)
	if !ok4 {
		return intervaljet.Interval{}, false
	}
	return co.Mul(f.cn).Add(si.Mul(wc)), true
}

// capState is how far CapBuried reads one chart cell.
type capState int

const (
	capUndecided capState = iota
	// capBuried: every point of the cell is buried or lies inside the base.
	capBuried
	// capClear: every point of the cell is a cap point whose ball clears the base.
	capClear
)

// capThresholds are the enclosure bounds CapBuried compares L with.
type capThresholds struct {
	bury  float64 // L.Hi below it: buried or inside the base, max(k(r), k0) from below
	clear float64 // L.Lo at or above it: cap point whose ball clears the base, from above
	cap   float64 // L.Hi below it: inside the base (k0)
}

// read decides the cell [u0, u1] × [l0, l1] at one split q × q. It returns capClear as soon as one sub-cell is clear;
// below reports that every sub-cell lies inside the base.
func (f capFrame) read(th capThresholds, u0, u1, l0, l1 float64, q int) (capState, bool, bool) {
	below, buried := true, true
	for i := range q {
		U := intervaljet.Interval{Lo: splitPoint(u0, u1, i, q), Hi: splitPoint(u0, u1, i+1, q)}
		for j := range q {
			Lam := intervaljet.Interval{Lo: splitPoint(l0, l1, j, q), Hi: splitPoint(l0, l1, j+1, q)}
			l, ok := f.level(U, Lam)
			if !ok || !l.FiniteOrdered() {
				return capUndecided, false, false
			}
			switch {
			case l.Lo >= th.clear:
				return capClear, false, true
			case l.Hi < th.bury:
			default:
				buried = false
			}
			if !(l.Hi < th.cap) {
				below = false
			}
		}
	}
	if buried {
		return capBuried, below, true
	}
	return capUndecided, false, true
}

// CapBuried decides Claim B for the corner's cap on base b at ball radius rho (D1.5). decided is false when a cell
// stays undecided or the strips reach u = 1; buried is meaningful only when decided.
func CapBuried(ctx context.Context, b Base, c Corner, rho float64) (bool, bool, error) {
	if !(rho > 0) || math.IsInf(rho, 0) || !(b.Radius > 0) || !(c.Radius > 0) || math.IsInf(b.Radius+c.Radius, 0) {
		return false, false, nil
	}
	f, ok := c.capFrame(b)
	if !ok {
		return false, false, nil
	}
	two := intervaljet.Point(2)
	r, rs, r2 := intervaljet.Point(rho), intervaljet.Point(b.Radius), intervaljet.Point(c.Radius)
	r1p, r2p := rs.Add(r), r2.Add(r)
	k, ok1 := r1p.Sq().Sub(f.cc).Sub(r2p.Sq()).Div(two.Mul(r2p))
	k0, ok2 := rs.Sq().Sub(f.cc).Sub(r2.Sq()).Div(two.Mul(r2))
	if !ok1 || !ok2 {
		return false, false, nil
	}
	th := capThresholds{bury: max(k.Lo, k0.Lo), clear: max(k.Hi, k0.Hi), cap: k0.Lo}
	for i := range capStrips {
		if err := ctx.Err(); err != nil {
			return false, false, err
		}
		u0, u1 := float64(i)/capStrips, float64(i+1)/capStrips
		separates := true
		for j := range capSlices {
			l0, l1 := float64(j)/capSlices, float64(j+1)/capSlices
			state, below := capUndecided, false
			// A cell is split until it is decided and, when buried, until it lies inside the base or q is maxSplit.
			for q := 1; q <= maxSplit; q *= 2 {
				var ok bool
				if state, below, ok = f.read(th, u0, u1, l0, l1, q); !ok {
					return false, false, nil
				}
				if state == capClear || (state == capBuried && below) {
					break
				}
			}
			switch state {
			case capClear:
				return false, true, nil
			case capUndecided:
				return false, false, nil
			}
			separates = separates && below
		}
		if separates {
			return true, true, nil
		}
	}
	return false, false, nil
}
