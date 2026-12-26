package filletband

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// ExtentsOf encloses both ends of a band's projection in its face frame.
// Direction coefficients are the held projections of the world direction
// onto that frame; their placement error is charged by the caller. rho is
// the loop's local reach per corner (Loop.LocalReach), nil when it has none.
func ExtentsOf(pieces []Piece, walks []survey2d.SideWalk, corners []Corner, rho []float64,
	materialSign, heldRadius float64, radius, side Interval, coeff [3]float64,
	contour [2]*big.Rat) (Interval, Interval, error) {
	var positive, negative [3]*big.Rat
	for i, c := range coeff {
		q := proofarith.FloatRat(c)
		if q == nil {
			return Interval{}, Interval{}, fmt.Errorf(`%w: a fillet band's extent direction is not finite`, decaderr.ErrNotFinite)
		}
		positive[i], negative[i] = q, new(big.Rat).Neg(q)
	}
	hi, err := Extreme(pieces, radius, side, int64(materialSign), positive)
	if err != nil {
		return Interval{}, Interval{}, err
	}
	hi, err = WidenCurvedMiterExtent(walks, corners, heldRadius, radius, side, materialSign, positive, hi, contour[0])
	if err != nil {
		return Interval{}, Interval{}, err
	}
	hi, err = WidenNearTangentExtent(rho, positive, hi)
	if err != nil {
		return Interval{}, Interval{}, err
	}
	lo, err := Extreme(pieces, radius, side, int64(materialSign), negative)
	if err != nil {
		return Interval{}, Interval{}, err
	}
	lo, err = WidenCurvedMiterExtent(walks, corners, heldRadius, radius, side, materialSign, negative, lo, contour[1])
	if err != nil {
		return Interval{}, Interval{}, err
	}
	lo, err = WidenNearTangentExtent(rho, negative, lo)
	if err != nil {
		return Interval{}, Interval{}, err
	}
	return proofbound.IntervalNeg(lo), hi, nil
}

// WalkCoordUpper bounds the planar coordinates of the band's walk and its
// axial setback for the caller's frame placement allowance.
func WalkCoordUpper(walks []survey2d.SideWalk, axialUpper float64) float64 {
	upper := 0.0
	for _, w := range walks {
		upper = math.Max(upper, proofbound.AbsSumUpper(math.Abs(w.StartU), math.Abs(w.StartV)))
		upper = math.Max(upper, proofbound.AbsSumUpper(math.Abs(w.EndU), math.Abs(w.EndV)))
		if w.IsCircular() {
			upper = math.Max(upper, proofbound.AbsSumUpper(math.Abs(w.CU), math.Abs(w.CV), 2*w.Radius))
		}
	}
	return proofbound.AbsSumUpper(upper, 4*axialUpper)
}

// Extreme encloses the largest value of g·p over every patch of the band, p a
// point of the patch in F's frame and g = (gu, gv, gz) an exact direction in
// that frame (agent-docs/modify-design.md Part L §5.4). The band's ball centres run at
// the side level sideZ, r from ℓ into F's material, and the band climbs from
// sideZ toward F, along −m times F's normal.
//
// Each patch reads as a sinusoid K + A·cos φ + B·sin φ over its quarter
// φ ∈ [0, π/2], φ = 0 on the side contour and φ = π/2 on the cap contour,
// whose largest value is an endpoint or the interior stationary point
// (sinusoidMax). An LF1 patch's ruling at φ runs between its two end curves,
// so its end the sign of g along the walk picks gives the extreme; a torus
// patch's azimuth extreme is |g⊥| where g⊥'s direction lies in its window and
// the nearer window end otherwise (windowMax).
func Extreme(pieces []Piece, r, sideZ Interval, m int64, g [3]*big.Rat) (Interval, error) {
	mul, add := proofbound.IntervalMul, proofbound.IntervalAdd
	gzp := point(new(big.Rat).Mul(g[2], big.NewRat(-m, 1)))
	b := mul(r, gzp)
	gz := mul(point(g[2]), sideZ)
	var out Interval
	for i, p := range pieces {
		var e Interval
		switch p.Kind {
		case Cylinder:
			gt := add(mul(point(g[0]), p.Tau[0]), mul(point(g[1]), p.Tau[1]))
			gn := add(mul(point(g[0]), p.Nu[0]), mul(point(g[1]), p.Nu[1]))
			start, err := ratPoint(p.Start)
			if err != nil {
				return Interval{}, err
			}
			c0 := add(add(point(new(big.Rat).Add(new(big.Rat).Mul(g[0], start[0]), new(big.Rat).Mul(g[1], start[1]))), mul(r, gn)), gz)
			rgn := mul(r, gn)
			var cands []Interval
			if gt.Hi.Sign() >= 0 {
				// The ruling's far end, ℓ − κ₁·t along the walk, the radius
				// shorter where that end is cut back at a sphere corner.
				far := proofbound.IntervalSub(p.Length, mul(p.Kappa1, r))
				if p.Cut1 {
					far = proofbound.IntervalSub(far, r)
				}
				k := add(c0, mul(gt, far))
				a := proofbound.IntervalSub(mul(mul(gt, p.Kappa1), r), rgn)
				cands = append(cands, sinusoidMax(k, a, b))
			}
			if gt.Lo.Sign() <= 0 {
				// The ruling's near end, κ₀·t along the walk, or the radius
				// along it where that end is cut back at a sphere corner.
				k := add(c0, mul(mul(gt, p.Kappa0), r))
				if p.Cut0 {
					k = add(k, mul(gt, r))
				}
				a := proofbound.IntervalSub(proofbound.IntervalNeg(mul(mul(gt, p.Kappa0), r)), rgn)
				cands = append(cands, sinusoidMax(k, a, b))
			}
			e = hullMax(cands)
		case SphereOctant:
			// The octant about c = Vertex + r·(Tau + Nu) at sideZ spans the
			// directions across both walls (−Tau, −Nu) and toward F (−m
			// along its normal).
			v, err := ratPoint(p.Vertex)
			if err != nil {
				return Interval{}, err
			}
			gtau := add(mul(point(g[0]), p.Tau[0]), mul(point(g[1]), p.Tau[1]))
			gnu := add(mul(point(g[0]), p.Nu[0]), mul(point(g[1]), p.Nu[1]))
			gc := add(add(point(new(big.Rat).Add(new(big.Rat).Mul(g[0], v[0]), new(big.Rat).Mul(g[1], v[1]))),
				mul(r, add(gtau, gnu))), gz)
			e = add(gc, mul(r, octantMax([3]Interval{proofbound.IntervalNeg(gtau), proofbound.IntervalNeg(gnu), gzp})))
		default:
			centre := p.Center
			if p.Kind == HornTorus {
				centre = p.Vertex
			}
			c, err := ratPoint(centre)
			if err != nil {
				return Interval{}, err
			}
			gc := add(point(new(big.Rat).Add(new(big.Rat).Mul(g[0], c[0]), new(big.Rat).Mul(g[1], c[1]))), gz)
			mx, err := windowMax(p, g)
			if err != nil {
				return Interval{}, err
			}
			rm := mul(r, mx)
			var k, a Interval
			switch p.Kind {
			case InnerTorus:
				k, a = add(gc, mul(proofbound.IntervalSub(p.Radius, r), mx)), rm
			case OuterTorus:
				k, a = add(gc, mul(add(p.Radius, r), mx)), proofbound.IntervalNeg(rm)
			default:
				k, a = add(gc, rm), proofbound.IntervalNeg(rm)
			}
			e = sinusoidMax(k, a, b)
		}
		if i == 0 {
			out = e
			continue
		}
		out = hullMax([]Interval{out, e})
	}
	if len(pieces) == 0 {
		return Interval{}, fmt.Errorf(`%w: a loop fillet band holds no patch`, decaderr.ErrDegenerate)
	}
	return out, nil
}

// octantMax encloses the largest of h·u over unit u ≥ 0 componentwise: the
// norm of h's positive part where it has one, else h's largest component. It
// is at least h's largest component and at least the norm of the lower ends'
// positive parts.
func octantMax(h [3]Interval) Interval {
	lo, hi := h[0].Lo, h[0].Hi
	posLo, posHi := new(big.Rat), new(big.Rat)
	anyHi := false
	for _, v := range h {
		lo, hi = ratMax(lo, v.Lo), ratMax(hi, v.Hi)
		if v.Lo.Sign() > 0 {
			posLo.Add(posLo, new(big.Rat).Mul(v.Lo, v.Lo))
		}
		if v.Hi.Sign() > 0 {
			anyHi = true
			posHi.Add(posHi, new(big.Rat).Mul(v.Hi, v.Hi))
		}
	}
	if posLo.Sign() > 0 {
		if s, ok := proofbound.SqrtInterval(point(posLo)); ok {
			lo = ratMax(lo, s.Lo)
		}
	}
	if anyHi {
		s, ok := proofbound.SqrtInterval(point(posHi))
		if !ok {
			hi = new(big.Rat)
			for _, v := range h {
				hi.Add(hi, ratMax(v.Hi, new(big.Rat)))
			}
		} else {
			hi = s.Hi
		}
	}
	return proofbound.Interval(lo, hi)
}

// hullMax encloses the largest of several enclosed values.
func hullMax(vs []Interval) Interval {
	lo, hi := vs[0].Lo, vs[0].Hi
	for _, v := range vs[1:] {
		if v.Lo.Cmp(lo) > 0 {
			lo = v.Lo
		}
		if v.Hi.Cmp(hi) > 0 {
			hi = v.Hi
		}
	}
	return proofbound.Interval(lo, hi)
}

// sinusoidMax encloses max over φ ∈ [0, π/2] of K + A·cos φ + B·sin φ. The
// value is at least the larger endpoint, K + A or K + B. It is at most
// K + max(A, B) where both coefficients are non-positive, and otherwise at
// most K + √(A⁺² + B⁺²), A⁺ and B⁺ the coefficients' positive parts, which it
// reaches at the interior stationary point where both are positive.
func sinusoidMax(k, a, b Interval) Interval {
	lo := ratMax(a.Lo, b.Lo)
	if a.Lo.Sign() > 0 && b.Lo.Sign() > 0 {
		if s, ok := proofbound.SqrtInterval(point(new(big.Rat).Add(new(big.Rat).Mul(a.Lo, a.Lo), new(big.Rat).Mul(b.Lo, b.Lo)))); ok {
			lo = s.Lo
		}
	}
	var hi *big.Rat
	if a.Hi.Sign() <= 0 && b.Hi.Sign() <= 0 {
		hi = ratMax(a.Hi, b.Hi)
	} else {
		ap, bp := ratMax(a.Hi, new(big.Rat)), ratMax(b.Hi, new(big.Rat))
		s, ok := proofbound.SqrtInterval(point(new(big.Rat).Add(new(big.Rat).Mul(ap, ap), new(big.Rat).Mul(bp, bp))))
		if !ok {
			hi = new(big.Rat).Add(ap, bp)
		} else {
			hi = s.Hi
		}
	}
	return proofbound.Interval(new(big.Rat).Add(k.Lo, lo), new(big.Rat).Add(k.Hi, hi))
}

func ratMax(a, b *big.Rat) *big.Rat {
	if a.Cmp(b) >= 0 {
		return a
	}
	return b
}

// windowMax encloses the largest value of (gu, gv)·ρ̂ over the unit radial
// directions ρ̂ of a torus patch's azimuth window: |g⊥| where g⊥'s own
// direction lies in the window, and otherwise the larger of the window's two
// ends. A whole turn's window holds every direction. Membership is decided
// exactly over the window's two exact radial vectors, lowest angle first.
func windowMax(p Piece, g [3]*big.Rat) (Interval, error) {
	gp := ratVec{g[0], g[1]}
	n2 := gp.dot(gp)
	if n2.Sign() == 0 {
		return pointInt(0), nil
	}
	norm, err := sqrtOf(n2)
	if err != nil {
		return Interval{}, err
	}
	if p.WholeTurn {
		return norm, nil
	}
	lo, hi := p.Window[0], p.Window[1]
	var in bool
	if lo.cross(hi).Sign() > 0 || (lo.cross(hi).Sign() == 0 && lo.dot(hi).Sign() < 0) {
		// A window of at most a half turn.
		in = lo.cross(gp).Sign() >= 0 && gp.cross(hi).Sign() >= 0
	} else {
		in = hi.cross(gp).Sign() <= 0 || gp.cross(lo).Sign() <= 0
	}
	if in {
		return norm, nil
	}
	ulo, err := unit(lo)
	if err != nil {
		return Interval{}, err
	}
	uhi, err := unit(hi)
	if err != nil {
		return Interval{}, err
	}
	gv := ratVec2(gp)
	dlo := proofbound.IntervalAdd(proofbound.IntervalMul(gv[0], ulo[0]), proofbound.IntervalMul(gv[1], ulo[1]))
	dhi := proofbound.IntervalAdd(proofbound.IntervalMul(gv[0], uhi[0]), proofbound.IntervalMul(gv[1], uhi[1]))
	return hullMax([]Interval{dlo, dhi}), nil
}

// WidenCurvedMiterExtent includes corner portions that the straight-rate
// patch extrema omit. Their positions remain in proven corner disks, while
// their heights stay between the side and cap levels. The walks at the side
// level are on the body whole, so contour, where it is not nil, is a proven
// lower bound of the in-plane part of g's largest value over them: it reaches
// an arc's own far side, which no walk end does.
func WidenCurvedMiterExtent(walks []survey2d.SideWalk, corners []Corner, radius float64,
	r, side Interval, m float64, g [3]*big.Rat, old Interval, contour *big.Rat) (Interval, error) {
	hasCurved := false
	for _, class := range corners {
		hasCurved = hasCurved || class == CurvedMiter
	}
	if !hasCurved {
		return old, nil
	}
	capLevel := proofbound.IntervalAdd(side, proofbound.IntervalScale(r, big.NewRat(int64(-m), 1)))
	// The corner portions stand between the side and cap levels, so the most
	// the axial part of g adds is at one of them.
	var axial *big.Rat
	for _, v := range []*big.Rat{side.Lo, side.Hi, capLevel.Lo, capLevel.Hi} {
		if a := new(big.Rat).Mul(g[2], v); axial == nil || a.Cmp(axial) > 0 {
			axial = a
		}
	}
	planarNorm, ok := proofbound.SqrtInterval(proofbound.PointInterval(new(big.Rat).Add(
		new(big.Rat).Mul(g[0], g[0]), new(big.Rat).Mul(g[1], g[1]))))
	if !ok {
		return Interval{}, fmt.Errorf(`%w: a curved fillet extent has no planar direction bound`, decaderr.ErrUnsupported)
	}
	upper := old.Hi
	var lower *big.Rat
	consider := func(u, v, z Interval) {
		anchor := proofbound.IntervalAdd(proofbound.IntervalAdd(
			proofbound.IntervalMul(proofbound.PointInterval(g[0]), u),
			proofbound.IntervalMul(proofbound.PointInterval(g[1]), v)),
			proofbound.IntervalMul(proofbound.PointInterval(g[2]), z))
		if lower == nil || anchor.Lo.Cmp(lower) > 0 {
			lower = anchor.Lo
		}
	}
	for _, w := range walks {
		endError := proofarith.FloatRat(proofbound.WalkEndBoundAllow(w.StartBound))
		u := proofbound.IntervalWiden(proofbound.PointInterval(proofarith.FloatRat(w.StartU)), endError)
		v := proofbound.IntervalWiden(proofbound.PointInterval(proofarith.FloatRat(w.StartV)), endError)
		consider(u, v, side)
	}
	if contour != nil {
		at := proofbound.IntervalAdd(proofbound.PointInterval(contour),
			proofbound.IntervalMul(proofbound.PointInterval(g[2]), side))
		if lower == nil || at.Lo.Cmp(lower) > 0 {
			lower = at.Lo
		}
	}
	for k, class := range corners {
		if class != CurvedMiter {
			continue
		}
		cur := walks[k]
		prev := walks[(k+len(walks)-1)%len(walks)]
		reach, ok := CurvedMiterReachUpper(prev, cur, r)
		if !ok {
			return Interval{}, fmt.Errorf(`%w: a curved fillet extent has no corner reach bound`, decaderr.ErrUnsupported)
		}
		reachRat := proofarith.FloatRat(reach)
		corner := new(big.Rat).Add(new(big.Rat).Mul(g[0], proofarith.FloatRat(cur.StartU)),
			new(big.Rat).Mul(g[1], proofarith.FloatRat(cur.StartV)))
		candidate := new(big.Rat).Add(corner, new(big.Rat).Mul(planarNorm.Hi, reachRat))
		candidate.Add(candidate, axial)
		if candidate.Cmp(upper) > 0 {
			upper = candidate
		}
		foot, ok := CurvedMiterPoint(prev, cur, radius, radius, cur.StartU, cur.StartV)
		if !ok {
			return Interval{}, fmt.Errorf(`%w: a curved fillet extent has no cap endpoint`, decaderr.ErrUnsupported)
		}
		consider(foot[0], foot[1], capLevel)
	}
	if lower == nil {
		return old, nil
	}
	return proofbound.Interval(lower, upper), nil
}
