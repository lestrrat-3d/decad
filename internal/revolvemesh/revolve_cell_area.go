package revolvemesh

import (
	"math"
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// RevIvOf rounds an enclosure's rational ends outward to floats.
func RevIvOf(a proofbound.RatInterval) RevIv {
	return RevIv{proofbound.RatFloatDown(a.Lo), proofbound.RatFloatUp(a.Hi)}
}

func revIvVecOf(v proofbound.IvVec3) RevIvVec {
	return RevIvVec{RevIvOf(v[0]), RevIvOf(v[1]), RevIvOf(v[2])}
}

// RevIvAbs encloses |x|.
func RevIvAbs(x RevIv) RevIv {
	switch {
	case x.Lo >= 0:
		return x
	case x.Hi <= 0:
		return RevIv{-x.Hi, -x.Lo}
	}
	return RevIv{0, max(-x.Lo, x.Hi)}
}

// RevIvNorm encloses the length of a vector with the given components.
func RevIvNorm(components ...RevIv) RevIv {
	var sum RevIv
	for _, c := range components {
		c = RevIvAbs(c)
		sum = RevIvAdd(sum, RevIvMul(c, c))
	}
	return RevIv{max(0, RevDown(math.Sqrt(max(0, sum.Lo)))), RevUp(math.Sqrt(sum.Hi))}
}

// CellFrame is what every wall cell of one revolve mesh reads of its axis basis and its first angular interval: the axis
// direction w, the radial direction e(φ0), the chord e(φ1) − e(φ0), and |dφ|.
type CellFrame struct {
	axis, radial, chord RevIvVec
	Step                RevIv
}

// NewCellFrame encloses the frame from the exact basis. The chord is subtracted over the rationals.
func NewCellFrame(b RevolveBasis3Iv, angular RevolveAngular) CellFrame {
	turned := func(cos, sin proofbound.RatInterval) proofbound.IvVec3 {
		return proofbound.IvVec3Add(proofbound.IvVec3Mul(b.E0, cos), proofbound.IvVec3Mul(b.E1, sin))
	}
	return CellFrame{
		axis:   revIvVecOf(b.W),
		radial: revIvVecOf(turned(angular.CosIv[0], angular.SinIv[0])),
		chord: revIvVecOf(turned(
			proofbound.IntervalSub(angular.CosIv[1], angular.CosIv[0]),
			proofbound.IntervalSub(angular.SinIv[1], angular.SinIv[0]))),
		Step: RevIvAbs(RevIvOf(angular.Step)),
	}
}

// TwiceAreas encloses twice the areas of a cell's two ideal triangles: (p00, p10, p11), then (p00, p11, p01), whose
// area is also that of (p00, p10, p01) for a cell that ends on the axis.
//
// With A = p10 − p00 = Δz·w + Δρ·e(φ0) and C = e(φ1) − e(φ0), the other edges are p11 − p00 = A + ρ1·C and
// p01 − p00 = ρ0·C. So the cross products are ρ1·(A × C) and ρ0·(A × C), whatever the basis vectors are, and the axis
// position does not enter.
func (f CellFrame) TwiceAreas(lo, hi RevMeridian) [2]RevIv {
	dz := RevIvOf(proofbound.IntervalSub(hi.ZIv, lo.ZIv))
	dRho := RevIvOf(proofbound.IntervalSub(hi.RhoIv, lo.RhoIv))
	var along RevIvVec
	for k := range along {
		along[k] = RevIvAdd(RevIvMul(f.axis[k], dz), RevIvMul(f.radial[k], dRho))
	}
	n := RevIvCross(along, f.chord)
	norm := RevIvNorm(n[0], n[1], n[2])
	return [2]RevIv{RevIvMul(norm, RevIvAbs(RevIvOf(hi.RhoIv))), RevIvMul(norm, RevIvAbs(RevIvOf(lo.RhoIv)))}
}

// RevolveCellAreaSlack is agent-docs/tessellation-design.md §10.2's Ecell for one
// off-axis wall cell of a STRAIGHT generator, in closed form.
//
// Over the common domain (t, u) ∈ [0,1]² the true density is L·dφ·ρ(t), which
// does not depend on u, and the held density is each triangle's constant twice
// area. So each difference f(t) is linear in t. The fixed diagonal cuts the
// domain into {t ≥ u}, whose u-measure is t, and {t ≤ u}, whose u-measure is
// 1 − t.
//
// Every input is an enclosure, and the answer is an upper bound on
// ∫|Jtrue − Jheld| for EVERY member of it.
//
// The answer is a BOUND on the local density difference, never an estimate of
// the two areas' own gap, and §10.2 forbids it from cancelling. A planar
// annulus cell shows the difference plainly: its true density is linear in the
// meridian parameter while its flat facet's is constant, so the non-cancelling
// integral reads well above the near-agreement of the two total areas. That is
// the reading a later boolean needs, since a boolean can retain one sign lobe
// of an error whose whole-cell sum vanishes.
//
// rho0/rho1 are the cell's two meridian radii, meridian encloses L, step
// encloses |dφ|, and twoArea encloses twice each ideal triangle's area, in the
// order (diagonal-low half, diagonal-high half).
func RevolveCellAreaSlack(rho0, rho1 float64, meridian, step RevIv, twoArea [2]RevIv) float64 {
	scale := RevIvMul(meridian, step)
	true0, true1 := RevIvMul(scale, RevIv{rho0, rho0}), RevIvMul(scale, RevIv{rho1, rho1})
	low := absLinearMoment(RevIvSub(true0, twoArea[0]), RevIvSub(true1, twoArea[0]))
	// The weight 1 − t is the weight t with the two ends exchanged.
	high := absLinearMoment(RevIvSub(true1, twoArea[1]), RevIvSub(true0, twoArea[1]))
	return finiteUpper(RevUp(low + high))
}

// RevolveTrapezoidAreaSlack is the same cell's Ecell under a second pairing:
// each true point pairs with the point of the flat trapezoid at its own angle
// and meridian parameter (agent-docs/tessellation-design.md §15, T2). With h
// half the step, the densities' ratio stays within h² of 1 while h ≤ 1, so the
// cell's error is at most step³/8 · (ρ0 + ρ1) · L. It shrinks with the step on
// a slanted cell too, where RevolveCellAreaSlack does not. A wider step answers
// +Inf. rho0, rho1, meridian and step are enclosures; their upper ends serve.
func RevolveTrapezoidAreaSlack(rho0, rho1, meridian, step RevIv) float64 {
	if !(step.Hi <= 2) {
		return math.Inf(1)
	}
	cube := mulUp(mulUp(step.Hi, step.Hi), step.Hi)
	return finiteUpper(RevUp(mulUp(mulUp(cube, RevUp(rho0.Hi+rho1.Hi)), meridian.Hi) / 8))
}

// RevolveFanAreaSlack is RevolveCellAreaSlack for a cell with ONE ring on the
// axis: the held facets are a fan of single triangles rather than quads, and
// the domain is the whole unit square with the pole edge collapsed.
//
// With s the distance from the pole in the meridian parameter, the held map's
// Jacobian is s·|A × B| and the true one L·dφ·ρ·s, both linear through the
// pole, so the integral is half the magnitude of their difference at s = 1.
func RevolveFanAreaSlack(rhoOff float64, meridian, step, twoArea RevIv) float64 {
	gap := RevIvAbs(RevIvSub(RevIvMul(RevIvMul(meridian, step), RevIv{rhoOff, rhoOff}), twoArea))
	return finiteUpper(RevUp(gap.Hi / 2))
}

// absLinearMoment bounds ∫₀¹ |f(t)|·t dt upward for every linear f with f(0) in f0 and f(1) in f1. With g linear
// through a value inside each end and e linear through the ends' radii, |f| ≤ |g| + e. A g of one sign integrates in one
// piece, and a g that changes sign at s, with r = 1 − s, in two:
//
//	∫₀ˢ |g|·t dt = |a|·s²/6,   ∫ₛ¹ |g|·t dt = |b|·r·(s/2 + r/3)
//
// Every term is non-negative and grows with a, b, s and r, so rounding each up bounds the sum.
func absLinearMoment(f0, f1 RevIv) float64 {
	a, ea := revIvCenter(f0)
	b, eb := revIvCenter(f1)
	spread := linearMoment(ea, eb)
	size0, size1 := math.Abs(a), math.Abs(b)
	if a*b >= 0 {
		return RevUp(linearMoment(size0, size1) + spread)
	}
	whole := RevDown(size0 + size1)
	s, r := RevUp(size0/whole), RevUp(size1/whole)
	first := RevUp(mulUp(size0, mulUp(s, s)) / 6)
	second := mulUp(mulUp(size1, r), RevUp(RevUp(s/2)+RevUp(r/3)))
	return RevUp(RevUp(first+second) + spread)
}

// mulUp is a·b rounded up. The conversion keeps the compiler from fusing the product into the step up.
func mulUp(a, b float64) float64 { return RevUp(float64(a * b)) }

// linearMoment rounds ∫₀¹ (a + (b − a)·t)·t dt = (a + 2b)/6 upward for non-negative ends.
func linearMoment(a, b float64) float64 { return RevUp(RevUp(a+2*b) / 6) }

// revIvCenter returns a value inside x and an upper bound on its distance from both ends.
func revIvCenter(x RevIv) (float64, float64) {
	mid := min(max(x.Lo+(x.Hi-x.Lo)/2, x.Lo), x.Hi)
	return mid, max(RevUp(x.Hi-mid), RevUp(mid-x.Lo))
}

// finiteUpper turns an upper bound that lost its value on the way into +Inf, which every reader refuses.
func finiteUpper(x float64) float64 {
	if proofbound.IsNonFinite(x) {
		return math.Inf(1)
	}
	return x
}

// IvTwoTriangleArea encloses twice the area of a triangle whose corners are
// themselves enclosed — the |A × B| the held facet's own Jacobian is.
//
// Corners that are all point intervals, as held float64 vertices are, give a
// point |A × B|² whose two interval endpoints are the same rational, so that
// value is formed once and handed to the same square-root enclosure.
func IvTwoTriangleArea(p0, p1, p2 proofbound.IvVec3) (proofbound.RatInterval, bool) {
	if ivVec3IsPoint(p0) && ivVec3IsPoint(p1) && ivVec3IsPoint(p2) {
		var a, b [3]*big.Rat
		for k := range a {
			a[k] = proofarith.SubRat(new(big.Rat), p1[k].Lo, p0[k].Lo)
			b[k] = proofarith.SubRat(new(big.Rat), p2[k].Lo, p0[k].Lo)
		}
		normSq := new(big.Rat)
		for k := range a {
			i, j := (k+1)%3, (k+2)%3
			c := proofarith.MulRat(new(big.Rat), a[i], b[j])
			proofarith.SubRat(c, c, proofarith.MulRat(new(big.Rat), a[j], b[i]))
			proofarith.AddRat(normSq, normSq, proofarith.MulRat(c, c, c))
		}
		return proofbound.IntervalSqrt(proofbound.RatInterval{Lo: normSq, Hi: normSq})
	}
	n := proofbound.IvVec3Cross(proofbound.IvVec3Sub(p1, p0), proofbound.IvVec3Sub(p2, p0))
	return proofbound.IntervalSqrt(proofbound.IvVec3NormSq(n))
}

// ivVec3IsPoint reports whether every coordinate of v is a point interval.
func ivVec3IsPoint(v proofbound.IvVec3) bool {
	for _, c := range v {
		if c.Lo != c.Hi && proofarith.CmpRat(c.Lo, c.Hi) != 0 {
			return false
		}
	}
	return true
}
