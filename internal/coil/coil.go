// Package coil holds the pure arithmetic of agent-docs/helix-design.md: the
// station fractions and their trig, the profile's station chain, a profile
// station's axis coordinates, the region's axis-frame moments, the four
// readings' closed forms, the arc wall's area bracket and the cell departure
// terms. Every closed form reads exact rationals or rational
// intervals and returns an enclosure; Held, Mul and Add carry a station
// point's float evaluation beside a proven bound on its distance from that
// enclosure.
package coil

import (
	"math"
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// Iv is the rational interval every reading here is carried in.
type Iv = proofbound.RatInterval

// Point is the exact interval of one rational.
func Point(r *big.Rat) Iv { return proofbound.PointInterval(r) }

// Measured is the interval held ± bound of one float reading with its proven
// bound. A nil result means the reading is not finite.
func Measured(held, bound float64) (Iv, bool) {
	h, b := proofarith.FloatRat(held), proofarith.FloatRat(bound)
	if h == nil || b == nil {
		return Iv{}, false
	}
	b.Abs(b)
	return proofbound.Interval(new(big.Rat).Sub(h, b), new(big.Rat).Add(h, b)), true
}

// Axis is the resolved in-plane axis (Table CP): a point (AU, AV) on it and
// its direction (DU, DV), each an interval holding the true value, and Side,
// the sign that puts the profile on the positive side of e_r = Side·(−DV, DU).
type Axis struct {
	AU, AV, DU, DV Iv
	Side           int
}

// Coords returns a plane-local point's axis coordinates: ρ, its signed
// distance from the axis along e_r, and ζ, its coordinate along the axis
// direction from the anchor.
func (a Axis) Coords(u, v *big.Rat) (Iv, Iv) {
	du := proofbound.IntervalSub(Point(u), a.AU)
	dv := proofbound.IntervalSub(Point(v), a.AV)
	rho := proofbound.IntervalSub(proofbound.IntervalMul(dv, a.DU), proofbound.IntervalMul(du, a.DV))
	if a.Side < 0 {
		rho = proofbound.IntervalNeg(rho)
	}
	zeta := proofbound.IntervalAdd(proofbound.IntervalMul(du, a.DU), proofbound.IntervalMul(dv, a.DV))
	return rho, zeta
}

// Radial returns e_r's two plane-local components.
func (a Axis) Radial() (Iv, Iv) {
	if a.Side < 0 {
		return a.DV, proofbound.IntervalNeg(a.DU)
	}
	return proofbound.IntervalNeg(a.DV), a.DU
}

// StationCount is ⌈turns · perTurn⌉ (§5.2). ok is false when the count does
// not fit an int.
func StationCount(turns *big.Rat, perTurn int64) (int64, bool) {
	scaled := new(big.Rat).Mul(turns, big.NewRat(perTurn, 1))
	q, r := new(big.Int).QuoRem(scaled.Num(), scaled.Denom(), new(big.Int))
	if r.Sign() > 0 {
		q.Add(q, big.NewInt(1))
	}
	if !q.IsInt64() {
		return 0, false
	}
	return q.Int64(), true
}

// Fraction is station j's exact turn fraction turns·j/n.
func Fraction(turns *big.Rat, j, n int64) *big.Rat {
	return new(big.Rat).Mul(turns, big.NewRat(j, n))
}

// TurnSinCos encloses sin(2πt) and cos(2πt). A multiple of a quarter turn is
// answered exactly; every other turn reads proofbound.TurnSinCosInterval,
// whose series margin keeps even an octant boundary a few grid steps wide.
func TurnSinCos(t *big.Rat) (Iv, Iv) {
	return TurnSinCosMemo(nil, t)
}

// TurnSinCosMemo is TurnSinCos with the series read through memo, a
// proofbound.TurnTrigMemo owned by the calling function; a nil memo
// evaluates directly. The answer equals TurnSinCos(t).
func TurnSinCosMemo(memo *proofbound.TurnTrigMemo, t *big.Rat) (Iv, Iv) {
	four := new(big.Rat).Mul(t, big.NewRat(4, 1))
	if four.IsInt() {
		q := new(big.Int).Mod(four.Num(), big.NewInt(4)).Int64()
		zero, one, neg := new(big.Rat), big.NewRat(1, 1), big.NewRat(-1, 1)
		switch q {
		case 0:
			return Point(zero), Point(one)
		case 1:
			return Point(one), Point(zero)
		case 2:
			return Point(zero), Point(neg)
		default:
			return Point(neg), Point(zero)
		}
	}
	if memo != nil {
		return memo.SinCos(t)
	}
	return proofbound.TurnSinCosInterval(t)
}

// Moments are the region's axis-frame integrals of Table CM: A_Ω = ∫dA,
// Q = ∫ρ dA, I = ∫ρ² dA and M = ∫ρζ dA.
type Moments struct {
	Area, Q, I, M Iv
}

// RegionMoments integrates a polygon with holes given every vertex's axis
// coordinates and its exact plane-local area. loops lists vertex indices per
// loop, the outer loop counter-clockwise and every hole clockwise in the
// plane (agent-docs/sketch-seam-design.md), so each loop's shoelace sum nets a
// hole out with no special case. The (ζ, ρ) basis has determinant Side
// against (u, v), so the sums are scaled by Side to come out positive.
func RegionMoments(rho, zeta []Iv, loops [][]int, area *big.Rat, side int) Moments {
	q := Point(new(big.Rat))
	i := Point(new(big.Rat))
	m := Point(new(big.Rat))
	two := big.NewRat(2, 1)
	for _, idx := range loops {
		n := len(idx)
		for j := range n {
			a, b := idx[j], idx[(j+1)%n]
			x0, y0, x1, y1 := zeta[a], rho[a], zeta[b], rho[b]
			c := proofbound.IntervalSub(proofbound.IntervalMul(x0, y1), proofbound.IntervalMul(x1, y0))
			q = proofbound.IntervalAdd(q, proofbound.IntervalMul(proofbound.IntervalAdd(y0, y1), c))
			sq := proofbound.IntervalAdd(proofbound.IntervalAdd(proofbound.IntervalSquare(y0), proofbound.IntervalMul(y0, y1)),
				proofbound.IntervalSquare(y1))
			i = proofbound.IntervalAdd(i, proofbound.IntervalMul(sq, c))
			mixed := proofbound.IntervalAdd(
				proofbound.IntervalAdd(proofbound.IntervalMul(x0, y1), proofbound.IntervalMul(x1, y0)),
				proofbound.IntervalScale(proofbound.IntervalAdd(proofbound.IntervalMul(x0, y0), proofbound.IntervalMul(x1, y1)), two),
			)
			m = proofbound.IntervalAdd(m, proofbound.IntervalMul(mixed, c))
		}
	}
	s := big.NewRat(int64(side), 1)
	return Moments{
		Area: Point(area),
		Q:    proofbound.IntervalScale(q, new(big.Rat).Quo(s, big.NewRat(6, 1))),
		I:    proofbound.IntervalScale(i, new(big.Rat).Quo(s, big.NewRat(12, 1))),
		M:    proofbound.IntervalScale(m, new(big.Rat).Quo(s, big.NewRat(24, 1))),
	}
}

// PlaneMoments are a region's plane-origin integrals, each enclosed:
// ∫dA, ∫u dA, ∫v dA, ∫u² dA, ∫uv dA and ∫v² dA.
type PlaneMoments struct {
	Area, Mu, Mv, Muu, Muv, Mvv Iv
}

// Moments re-references plane-origin integrals into the axis frame: with
// x = u − aU and y = v − aV, ρ = (p, q)·(x, y) for e_r = (p, q) and
// ζ = (dU, dV)·(x, y), so Q, I and M are linear in the anchor-relative
// first and second moments. A region bounded by arcs reads its integrals
// here; a polygon reads RegionMoments' exact sums instead.
func (a Axis) Moments(pm PlaneMoments) Moments {
	mul, add, sub := proofbound.IntervalMul, proofbound.IntervalAdd, proofbound.IntervalSub
	two := big.NewRat(2, 1)
	x := sub(pm.Mu, mul(a.AU, pm.Area))
	y := sub(pm.Mv, mul(a.AV, pm.Area))
	xx := add(sub(pm.Muu, proofbound.IntervalScale(mul(a.AU, pm.Mu), two)), mul(proofbound.IntervalSquare(a.AU), pm.Area))
	xy := add(sub(sub(pm.Muv, mul(a.AU, pm.Mv)), mul(a.AV, pm.Mu)), mul(mul(a.AU, a.AV), pm.Area))
	yy := add(sub(pm.Mvv, proofbound.IntervalScale(mul(a.AV, pm.Mv), two)), mul(proofbound.IntervalSquare(a.AV), pm.Area))
	p, q := a.Radial()
	return Moments{
		Area: pm.Area,
		Q:    add(mul(p, x), mul(q, y)),
		I:    add(add(mul(proofbound.IntervalSquare(p), xx), proofbound.IntervalScale(mul(mul(p, q), xy), two)), mul(proofbound.IntervalSquare(q), yy)),
		M:    add(add(mul(mul(p, a.DU), xx), mul(add(mul(p, a.DV), mul(q, a.DU)), xy)), mul(mul(q, a.DV), yy)),
	}
}

// PolygonArea is the exact shoelace area of a polygon with holes in its own
// plane-local coordinates.
func PolygonArea(u, v []*big.Rat, loops [][]int) *big.Rat {
	sum := new(big.Rat)
	for _, idx := range loops {
		n := len(idx)
		for j := range n {
			a, b := idx[j], idx[(j+1)%n]
			sum.Add(sum, new(big.Rat).Mul(u[a], v[b]))
			sum.Sub(sum, new(big.Rat).Mul(u[b], v[a]))
		}
	}
	return sum.Quo(sum, big.NewRat(2, 1))
}

// Theta encloses the total angle Θ = 2π·turns.
func Theta(turns *big.Rat) Iv {
	return proofbound.IntervalScale(proofbound.TwoPiInterval(), turns)
}

// Volume encloses Θ·Q (CP4, Pappus).
func Volume(m Moments, turns *big.Rat) Iv {
	return proofbound.IntervalMul(Theta(turns), m.Q)
}

// CentroidCoefficients encloses the centroid's three axis-frame
// coefficients: the solid's centroid is C + R·e_r + T·e_t + N·n, with
// R = (I/Q)·sin Θ/Θ, T = σ·(I/Q)·(1 − cos Θ)/Θ and N = M/Q + pitch·turns/2.
// σ is +1 for a right-hand coil. ok is false when Q's enclosure reaches zero.
func CentroidCoefficients(m Moments, pitch, turns *big.Rat, sigma int) (Iv, Iv, Iv, bool) {
	ratio, ok := proofbound.IntervalQuo(m.I, m.Q)
	if !ok {
		return Iv{}, Iv{}, Iv{}, false
	}
	mean, ok := proofbound.IntervalQuo(m.M, m.Q)
	if !ok {
		return Iv{}, Iv{}, Iv{}, false
	}
	sinT, cosT := TurnSinCos(turns)
	theta := Theta(turns)
	sinOver, ok := proofbound.IntervalQuo(sinT, theta)
	if !ok {
		return Iv{}, Iv{}, Iv{}, false
	}
	oneMinus := proofbound.IntervalSub(Point(big.NewRat(1, 1)), cosT)
	cosOver, ok := proofbound.IntervalQuo(oneMinus, theta)
	if !ok {
		return Iv{}, Iv{}, Iv{}, false
	}
	r := proofbound.IntervalMul(ratio, sinOver)
	t := proofbound.IntervalMul(ratio, cosOver)
	if sigma < 0 {
		t = proofbound.IntervalNeg(t)
	}
	slide := new(big.Rat).Mul(pitch, turns)
	slide.Quo(slide, big.NewRat(2, 1))
	n := proofbound.IntervalAdd(mean, Point(slide))
	return r, t, n, true
}

// abs is |x| over an interval that does not straddle zero.
func abs(x Iv) Iv {
	if x.Hi.Sign() <= 0 {
		return proofbound.IntervalNeg(x)
	}
	return x
}

// SegmentArea encloses the area one LineSeg sweeps (Table CM's Area row):
// Θ·∫₀¹ sqrt(L²·ρ(λ)² + k²·Δρ²) dλ with ρ(λ) = ρ_v + λ·Δρ and k = pitch/2π.
//
// Where Δρ's enclosure excludes zero, the substitution u = L·ρ gives
// Θ/(L·|Δρ|)·[F(u_hi) − F(u_lo)] + Θ·k²·|Δρ|/(2L)·[asinh(u_hi/m) −
// asinh(u_lo/m)] with m = k·|Δρ| and F(u) = (u/2)·sqrt(u² + m²). Where it
// does not — a segment parallel to the axis, exactly or within the axis
// frame's own rounding — the integrand lies between L·ρ and
// L·ρ + m²/(2·L·ρ_min), which encloses the area between Θ·L·ρ̄ and that plus
// Θ·m²/(2·L·ρ_min); at an exact Δρ = 0 the term vanishes and the band reads
// Θ·L·ρ exactly. ok is false when L or ρ_min is not proven positive.
func SegmentArea(rhoV, zetaV, rhoW, zetaW Iv, pitch, turns *big.Rat) (Iv, bool) {
	theta := Theta(turns)
	dr := proofbound.IntervalSub(rhoW, rhoV)
	dz := proofbound.IntervalSub(zetaW, zetaV)
	l2 := proofbound.IntervalAdd(proofbound.IntervalSquare(dr), proofbound.IntervalSquare(dz))
	if l2.Lo.Sign() <= 0 {
		return Iv{}, false
	}
	l, ok := proofbound.SqrtInterval(l2)
	if !ok || l.Lo.Sign() <= 0 {
		return Iv{}, false
	}
	// k = pitch/2π, enclosed through π's own enclosure.
	k, ok := proofbound.IntervalQuo(Point(pitch), proofbound.TwoPiInterval())
	if !ok {
		return Iv{}, false
	}
	two := big.NewRat(2, 1)
	half := big.NewRat(1, 2)
	if dr.Lo.Sign() <= 0 && dr.Hi.Sign() >= 0 {
		rhoMin := rhoV.Lo
		if rhoW.Lo.Cmp(rhoMin) < 0 {
			rhoMin = rhoW.Lo
		}
		if rhoMin.Sign() <= 0 {
			return Iv{}, false
		}
		mean := proofbound.IntervalScale(proofbound.IntervalAdd(rhoV, rhoW), half)
		base := proofbound.IntervalMul(theta, proofbound.IntervalMul(l, mean))
		if dr.Lo.Sign() == 0 && dr.Hi.Sign() == 0 {
			return base, true
		}
		mUpper := proofbound.IntervalMul(k, Point(proofbound.IntervalAbsUpper(dr)))
		m2 := proofbound.IntervalSquare(mUpper)
		den := new(big.Rat).Mul(two, new(big.Rat).Mul(l.Lo, rhoMin))
		extra := new(big.Rat).Quo(new(big.Rat).Mul(theta.Hi, m2.Hi), den)
		return proofbound.Interval(base.Lo, new(big.Rat).Add(base.Hi, extra)), true
	}
	absDr := abs(dr)
	rhoLo, rhoHi := rhoV, rhoW
	if dr.Hi.Sign() < 0 {
		rhoLo, rhoHi = rhoW, rhoV
	}
	if rhoLo.Lo.Sign() <= 0 {
		return Iv{}, false
	}
	m := proofbound.IntervalMul(k, absDr)
	m2 := proofbound.IntervalSquare(m)
	f := func(rho Iv) (Iv, Iv, bool) {
		u := proofbound.IntervalMul(l, rho)
		root, ok := proofbound.SqrtInterval(proofbound.IntervalAdd(proofbound.IntervalSquare(u), m2))
		if !ok {
			return Iv{}, Iv{}, false
		}
		ratio, ok := proofbound.IntervalQuo(u, m)
		if !ok {
			return Iv{}, Iv{}, false
		}
		return proofbound.IntervalScale(proofbound.IntervalMul(u, root), half), proofbound.AsinhInterval(ratio), true
	}
	fLo, aLo, ok := f(rhoLo)
	if !ok {
		return Iv{}, false
	}
	fHi, aHi, ok := f(rhoHi)
	if !ok {
		return Iv{}, false
	}
	first, ok := proofbound.IntervalQuo(proofbound.IntervalMul(theta, proofbound.IntervalSub(fHi, fLo)),
		proofbound.IntervalMul(l, absDr))
	if !ok {
		return Iv{}, false
	}
	coef, ok := proofbound.IntervalQuo(
		proofbound.IntervalMul(theta, proofbound.IntervalMul(proofbound.IntervalSquare(k), absDr)),
		proofbound.IntervalScale(l, two),
	)
	if !ok {
		return Iv{}, false
	}
	second := proofbound.IntervalMul(coef, proofbound.IntervalSub(aHi, aLo))
	return proofbound.IntervalAdd(first, second), true
}

// HelixLength encloses the length Θ·sqrt(ρ² + k²) of the helix a profile
// vertex at radius ρ traces, written turns·sqrt((2πρ)² + pitch²).
func HelixLength(rho Iv, pitch, turns *big.Rat) (Iv, bool) {
	circ := proofbound.IntervalMul(proofbound.TwoPiInterval(), rho)
	sq := proofbound.IntervalAdd(proofbound.IntervalSquare(circ), Point(new(big.Rat).Mul(pitch, pitch)))
	root, ok := proofbound.SqrtInterval(sq)
	if !ok {
		return Iv{}, false
	}
	return proofbound.IntervalScale(root, turns), true
}

// SagUpper bounds how far a helix arc of radius at most rhoMax over one
// station step of dt turns sits from its chord at the matching parameter, the
// sag leg of CellDepartureUpper:
// the arc's circular part has curvature vector of length ρ, so linear
// interpolation over Δθ = 2π·dt departs by at most ρ·Δθ²/8 = ρ·π²·dt²/2,
// read with π's upper end. The slide is linear in θ and departs by nothing.
func SagUpper(rhoMax, dt *big.Rat) *big.Rat {
	out := sagFraction(fractionOf(rhoMax), fractionOf(proofbound.PiUpper).mul(fractionOf(dt)))
	return new(big.Rat).SetFrac(out.num, out.den)
}

// CellDepartureUpper bounds agent-docs/helix-design.md §5.4's analytic departure of
// one wall cell: profile segment v → w, at radii rhoV and rhoW, over one
// station step of dt turns at the given pitch. Every point of the two
// triangles on the cell's four TRUE corners lies within the returned distance
// of the true helicoidal cell under §5.4's shifted correspondence, and every
// point of that true cell is reached by it. The sum is
//
//	sag   = ρ_max·h²/2
//	twist = |Δρ|·h/2·((1 − c) + c·(h + k/ρ_min))
//	shift = c²·Δρ²·h²/(8·ρ_min)
//
// with h = π·dt, k = pitch/2π and c = min(1, ρ_min/|Δρ|) where h + k/ρ_min is
// below 1, else c = 0, each read at the end of its interval that makes the sum
// larger. ok is false when ρ_min is not proven positive. Without narrow, c is
// min(1, ρ_min/|Δρ|) on every cell.
func CellDepartureUpper(rhoV, rhoW Iv, pitch, dt *big.Rat, narrow bool) (*big.Rat, bool) {
	out, ok := cellDeparture(rhoV, rhoW, pitch, dt, narrow)
	if !ok {
		return nil, false
	}
	return new(big.Rat).SetFrac(out.num, out.den), true
}

// CellProof is one wall cell's plane-coordinate mesh-proof terms
// (agent-docs/helix-design.md §8.1, §8.2), each an upper bound rounded up. Every
// cell of one segment shares them: they depend on the segment's radii and
// run and on the station step alone.
type CellProof struct {
	// Ruling bounds the chord's length L, the rulings' length, and for an
	// arc chord the arc piece's length too.
	Ruling float64
	// Helix bounds the arc length of one station step at the cell's outer
	// radius, 2h·sqrt(ρ_max² + k²); every chord of the cell and the true
	// cell's s-derivative are at most this long.
	Helix float64
	// Swept bounds the volume the homotopy from the triangles on the cell's
	// true corners to the true cell under §5.4's shifted correspondence
	// sweeps: CellDepartureUpper times the longest λ- and s-derivatives any
	// surface of that homotopy has.
	Swept float64
	// Density bounds ∫|J_S − J_B|, the area-density gap between the true cell
	// and the bilinear patch through its true corners at matched parameters,
	// from both densities' closed forms (CellProofUpper's own comment). It is
	// third order in h per cell where the segment is a band or an annulus,
	// and second order otherwise.
	Density float64
}

// CellProofUpper evaluates CellProof for one cell of profile chord v → w
// over a station step of dt turns. chord carries an arc chord's Sag and Arc
// bounds; both are nil on a line. ok is false when a radius is not proven
// positive or the chord has no proven length. narrow picks §5.4's c and
// densityFloor; without it c is min(1, ρ_min/|Δρ|) and the floor is L·ρ_min.
//
// On a line, Density reads both densities in closed form. In the frame at
// the cell's mid angle the bilinear patch on the true corners is
// B = (ρ(λ)·c(s), ζ(λ) + k·θ(s)) with c(s) = (cos h, (2s − 1)·sin h) the unit
// circle's chord, and the true cell S = (ρ(λ)·e(θ(s)), ζ(λ) + k·θ(s)), so
//
//	J_S² = 4h²·(Δζ²ρ² + k²Δρ² + Δρ²ρ²)
//	J_B² = 4sin²h·(Δρ(2s − 1)hk − Δζρ)² + 4h²k²Δρ²cos²h + 4ρ²Δρ²sin²h·cos²h
//
// at ρ = ρ(λ). Their difference is 4h²k²Δρ²sin²h + 4ρ²Δρ²(h² − sin²h·cos²h)
// + 4Δζ²ρ²(h² − sin²h) + 4sin²h·(2ΔζρX − X²) with X = Δρ(2s − 1)hk, and
// with sin h ≤ h, h² − sin²h ≤ h⁴/3, 0 ≤ h² − sin²h·cos²h ≤ 4h⁴/3 and the
// s-averages of |2s − 1| and (2s − 1)², 1/2 and 1/3, its integral over the
// cell is at most
//
//	(16/3)·h⁴k²Δρ² + (16/3)·ρ_max²Δρ²h⁴ + (4/3)·Δζ²ρ_max²h⁴ + 4h³k·|ΔζΔρ|·ρ_max.
//
// |J_S − J_B| = |J_S² − J_B²|/(J_S + J_B), and J_S ≥ 2h·sqrt(L²ρ_min² + k²Δρ²),
// so Density is that integral over that floor, with h read at its lower end
// there.
//
// Swept's two derivative bounds come from H = S(λ, θ(s) + ε) with
// ε = c·m·2Δρ·sin h/ρ(λ) (§5.4's c) and q = c·|Δρ|/ρ_min ≤ 1: |∂_s ε| ≤ 2h·q, so
// |∂_s H| ≤ Helix·(1 + q); |∂_λ ε| ≤ 2h·q·(1 + |Δρ|/(4ρ_min)), so
// |∂_λ H| ≤ Ruling + Helix·q·(1 + |Δρ|/(4ρ_min)). The triangles' own
// derivatives are a ruling and a chord, inside both.
//
// An arc chord's true cell is the screw sweep of the arc piece A(φ(λ)), not
// of the chord through its two ends, and it is reached from the chord's cell
// at matched (λ, θ): Φ is a rigid motion of the axis plane at each θ, so the
// two lie Sag apart, and the shifted correspondence moves the arc's point
// with the chord's. Every leg is then charged for the arc: the departure adds
// Sag; the radii reach Sag past the chord's ends, so Helix reads
// 2h·sqrt((ρ_max + Sag)² + k²); Ruling reads the larger of the chord and the
// arc piece. Both cells' densities are 2h·|(L·ρ, k·a)|, with L the length of
// ∂λ in the axis plane and a its radial part, so they differ by at most
// 2h·(|L_arc·ρ_arc − L·ρ| + k·|a_arc − a|). The first is at most
// (Arc − L)·(ρ_max + Sag) + L·Sag. The second averages over λ to at most
// k·r·Δφ²/3 = (8/3)·k·Sag, since ∂λ of the arc differs from the chord, the
// mean of ∂λ over the piece, by at most r·Δφ²·(λ² + (1 − λ)²)/2.
func CellProofUpper(rhoV, zetaV, rhoW, zetaW Iv, chord Chord, pitch, dt *big.Rat, narrow bool) (CellProof, bool) {
	dep, ok := CellDepartureUpper(rhoV, rhoW, pitch, dt, narrow)
	if !ok {
		return CellProof{}, false
	}
	sag, arc := new(big.Rat), new(big.Rat)
	if chord.Sag != nil {
		sag.Set(chord.Sag)
	}
	if chord.Arc != nil {
		arc.Set(chord.Arc)
	}
	dep.Add(dep, sag)
	rhoMin := rhoV.Lo
	if rhoW.Lo.Cmp(rhoMin) < 0 {
		rhoMin = rhoW.Lo
	}
	rhoMax := rhoV.Hi
	if rhoW.Hi.Cmp(rhoMax) > 0 {
		rhoMax = rhoW.Hi
	}
	dr := proofbound.IntervalSub(rhoW, rhoV)
	dz := proofbound.IntervalSub(zetaW, zetaV)
	l, ok := proofbound.SqrtInterval(proofbound.IntervalAdd(proofbound.IntervalSquare(dr), proofbound.IntervalSquare(dz)))
	if !ok {
		return CellProof{}, false
	}
	h := new(big.Rat).Mul(proofbound.PiUpper, dt)
	k := new(big.Rat).Quo(pitch, new(big.Rat).Mul(big.NewRat(2, 1), proofbound.PiLower))
	reach := new(big.Rat).Add(rhoMax, sag)
	rate, ok := proofbound.SqrtInterval(Point(new(big.Rat).Add(new(big.Rat).Mul(reach, reach), new(big.Rat).Mul(k, k))))
	if !ok {
		return CellProof{}, false
	}
	one := big.NewRat(1, 1)
	helix := new(big.Rat).Mul(big.NewRat(2, 1), h)
	helix.Mul(helix, rate.Hi)
	ruling := l.Hi
	if arc.Cmp(ruling) > 0 {
		ruling = arc
	}

	// q = c·|Δρ|/ρ_min with CellDepartureUpper's own c.
	drAbs := proofbound.IntervalAbsUpper(dr)
	q := new(big.Rat)
	if !narrow || shifts(fractionOf(h), fractionOf(k), fractionOf(rhoMin)) {
		q.Quo(drAbs, rhoMin)
		if q.Cmp(one) > 0 {
			q = one
		}
	}
	alongS := new(big.Rat).Add(one, q)
	alongS.Mul(alongS, helix)
	alongL := new(big.Rat).Quo(drAbs, new(big.Rat).Mul(big.NewRat(4, 1), rhoMin))
	alongL.Add(alongL, one)
	alongL.Mul(alongL, q)
	alongL.Mul(alongL, helix)
	alongL.Add(alongL, ruling)
	swept := new(big.Rat).Mul(dep, alongL)
	swept.Mul(swept, alongS)

	if l.Lo.Sign() <= 0 {
		return CellProof{}, false
	}
	rate0 := new(big.Rat).Mul(l.Lo, rhoMin)
	if narrow {
		if rate0, ok = densityFloor(pitch, dr, rhoMin, l.Lo); !ok {
			return CellProof{}, false
		}
	}
	density := densityGapUpper(h, new(big.Rat).Mul(proofbound.PiLower, dt), k, rhoMax, drAbs,
		proofbound.IntervalAbsUpper(dz), rate0)
	if sag.Sign() > 0 {
		// 2h·[(Arc − L)·(ρ_max + Sag) + L·Sag + (8/3)·k·Sag]
		run := new(big.Rat).Sub(arc, l.Lo)
		if run.Sign() < 0 {
			run.SetInt64(0)
		}
		extra := new(big.Rat).Mul(run, reach)
		extra.Add(extra, new(big.Rat).Mul(l.Hi, sag))
		extra.Add(extra, new(big.Rat).Mul(new(big.Rat).Mul(big.NewRat(8, 3), k), sag))
		extra.Mul(extra, new(big.Rat).Mul(big.NewRat(2, 1), h))
		density.Add(density, extra)
	}
	return CellProof{
		Ruling:  proofbound.RatFloatUp(ruling),
		Helix:   proofbound.RatFloatUp(helix),
		Swept:   proofbound.RatFloatUp(swept),
		Density: proofbound.RatFloatUp(density),
	}, true
}

// densityFloor bounds J_S/2h below: J_S = 2h·sqrt(L²ρ² + k²Δρ²), so it is at
// least sqrt(L²ρ_min² + k²Δρ²) with k and |Δρ| read at their lower ends, and
// never below L·ρ_min.
func densityFloor(pitch *big.Rat, dr Iv, rhoMin, lLo *big.Rat) (*big.Rat, bool) {
	drLo := new(big.Rat)
	if dr.Lo.Sign() > 0 {
		drLo.Set(dr.Lo)
	} else if dr.Hi.Sign() < 0 {
		drLo.Neg(dr.Hi)
	}
	kdr := new(big.Rat).Quo(pitch, new(big.Rat).Mul(big.NewRat(2, 1), proofbound.PiUpper))
	kdr.Mul(kdr, drLo)
	low := new(big.Rat).Mul(lLo, rhoMin)
	square := new(big.Rat).Mul(low, low)
	root, ok := proofbound.SqrtInterval(Point(square.Add(square, kdr.Mul(kdr, kdr))))
	if !ok {
		return nil, false
	}
	if root.Lo.Cmp(low) > 0 {
		return root.Lo, true
	}
	return low, true
}

// densityGapUpper is CellProofUpper's Density integral over 2h·floor (densityFloor):
// hUp and hLo bound h above and below, and dr and dz bound |Δρ| and |Δζ|.
func densityGapUpper(hUp, hLo, k, rhoMax, dr, dz, floor *big.Rat) *big.Rat {
	h2 := new(big.Rat).Mul(hUp, hUp)
	h3 := new(big.Rat).Mul(h2, hUp)
	h4 := new(big.Rat).Mul(h2, h2)
	sq := func(x *big.Rat) *big.Rat { return new(big.Rat).Mul(x, x) }
	third := func(n int64, terms ...*big.Rat) *big.Rat {
		out := big.NewRat(n, 3)
		for _, t := range terms {
			out.Mul(out, t)
		}
		return out
	}
	num := third(16, h4, sq(k), sq(dr))
	num.Add(num, third(16, sq(rhoMax), sq(dr), h4))
	num.Add(num, third(4, sq(dz), sq(rhoMax), h4))
	num.Add(num, third(12, h3, k, dz, dr, rhoMax))
	den := new(big.Rat).Mul(big.NewRat(2, 1), hLo)
	den.Mul(den, floor)
	return num.Quo(num, den)
}

// Held is the float nearest an interval's midpoint, carried with the
// outward distance from it to the interval's far end: the bounded float every
// point of the interval lies within. ok is false when either is not finite.
func Held(x Iv) (proofbound.BoundedScalar, bool) {
	held := MidFloat(x)
	if proofbound.IsNonFinite(held) {
		return proofbound.BoundedScalar{}, false
	}
	bound := proofbound.IntervalFloatError(x, held)
	if proofbound.IsNonFinite(bound) {
		return proofbound.BoundedScalar{}, false
	}
	return proofbound.MeasuredScalar(held, bound), true
}

// Mul is a·b over bounded floats: the held product, rounded once by an
// explicit conversion so no step fuses it into a later addition, and a bound
// that charges both operands' bounds and that product's own exact rounding.
func Mul(a, b proofbound.BoundedScalar) proofbound.BoundedScalar {
	value := float64(a.Value * b.Value)
	return proofbound.MeasuredScalar(value, proofbound.AbsSumUpper(
		proofbound.ProductUpper(math.Abs(a.Value), b.Bound),
		proofbound.ProductUpper(math.Abs(b.Value), a.Bound),
		proofbound.ProductUpper(a.Bound, b.Bound),
		proofarith.MulRoundError(a.Value, b.Value, value),
	))
}

// Add is a + b over bounded floats, rounded once by an explicit conversion,
// charging both bounds and the sum's own exact rounding.
func Add(a, b proofbound.BoundedScalar) proofbound.BoundedScalar {
	value := float64(a.Value + b.Value)
	return proofbound.MeasuredScalar(value, proofbound.AbsSumUpper(a.Bound, b.Bound, proofarith.AddRoundError(a.Value, b.Value, value)))
}

// Mid is an interval's midpoint.
func Mid(x Iv) *big.Rat {
	m := new(big.Rat).Add(x.Lo, x.Hi)
	return m.Quo(m, big.NewRat(2, 1))
}

// MidFloat is Mid(x).Float64(): the float64 nearest the midpoint, ties to
// even. It skips Mid's two GCD normalizations, which dominate a helical mesh
// build, by rounding (aₙb_d + bₙa_d)/(2a_d b_d) once in a 53-bit big.Float
// quotient. That quotient is correctly rounded with an unbounded exponent, so
// it converts exactly wherever the float64 result is normal, zero or ±Inf. A
// midpoint below the normal range would round twice, so it takes Mid's path.
func MidFloat(x Iv) float64 {
	var num, cross, den big.Int
	num.Mul(x.Lo.Num(), x.Hi.Denom())
	cross.Mul(x.Hi.Num(), x.Lo.Denom())
	num.Add(&num, &cross)
	den.Mul(x.Lo.Denom(), x.Hi.Denom())
	den.Lsh(&den, 1)
	var n, d, q big.Float
	// SetInt is exact here: it widens a zero precision to the bit length. It
	// would overflow only for an integer past big.MaxExp (2^31) bits, a 256 MiB
	// numerator that no coil enclosure built from float64 inputs reaches, so no
	// guard checks for it.
	n.SetInt(&num)
	d.SetInt(&den)
	q.SetPrec(53).Quo(&n, &d)
	if q.MantExp(nil) < -1021 {
		f, _ := Mid(x).Float64()
		return f
	}
	f, _ := q.Float64()
	return f
}
