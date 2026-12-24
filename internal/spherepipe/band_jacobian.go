package spherepipe

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
)

// The Jacobian of a band patch in closed form (agent-docs/modify-design.md §4.11, "Band area").
//
// A band patch is P(u, λ) = proj(x), x = A(u) + λ·d(u) with d = B − A, and its Jacobian is J = det[P_u, P_λ, ν], ν the
// surface's outward unit normal at P. Write x_u = A′ + λ·d′; x_λ = d. On each surface J is a polynomial in λ over a
// power of a quadratic in λ, both with coefficients that depend on u alone:
//
//	J = (c0 + c1·λ + c2·λ²) / (n0 + n1·λ + n2·λ²)^p.
//
// Plane with unit normal n: P = x and ν = n, so J = det[x_u, d, n], p = 0 and
//
//	c0 = det[A′, d, n], c1 = det[d′, d, n], c2 = 0.
//
// Sphere with centre C and radius R: with y = x − C, ν = y/|y| and P = C + R·ν. ν_u is y_u/|y| plus a multiple of y,
// and ν_λ likewise, and a multiple of y adds nothing to a determinant whose last column is y. So J = R²·det[y_u, d, y]/|y|³.
// With y = y0 + λ·d, y0 = A − C, the λ·d part of the last column repeats the second column and drops out:
//
//	c0 = R²·det[A′, d, y0], c1 = R²·det[d′, d, y0], c2 = 0, p = 3/2, |y|² = y0·y0 + 2·λ·(y0·d) + λ²·(d·d).
//
// Cylinder through C with unit axis â and radius R: with y = x − C and q = y − (y·â)·â, ν = q/|q| and
// P = C + (y·â)·â + R·ν. ν, ν_u and ν_λ are all normal to â, so their determinant is zero, and
//
//	J = R·((y_u·â)·det[â, ν_λ, ν] − (d·â)·det[â, ν_u, ν]) = R·â·(v × y)/|q|², v = (y_u·â)·d − (d·â)·y_u = â × (d × y_u).
//
// With w = d × y_u, â·((â × w) × y) = (w·â)·(y·â) − w·y = −w·q = det[y_u, d, q], so J = R·det[y_u, d, q]/|q|². With
// q = q0 + λ·q1, q0 = y0 − (y0·â)·â and q1 = d − δ·â, δ = d·â, det[y_u, d, q1] = −δ·det[y_u, d, â]. With
// M0 = det[A′, d, â] and M1 = det[d′, d, â],
//
//	c0 = R·det[A′, d, q0], c1 = R·(det[d′, d, q0] − δ·M0), c2 = −R·δ·M1, p = 1, |q|² = q0·q0 + 2·λ·(q0·q1) + λ²·(q1·q1).
//
// The u-derivatives below are the product rule's, less the determinants with two equal columns: on a sphere y0′ = A′,
// so det[A′, d, y0′] = 0, on a cylinder det[A′, d, q0′] = −(A′·â)·M0, and det[d′, d′, ·] = 0 everywhere.
//
// Every coefficient is evaluated by outward-rounded intervals from enclosures of A, A′, A″, d, d′ and d″ over the
// station range, so each encloses its exact value there, and so do the quotient and its two partials below.

// The sphere's c grows as the fifth power of a length and the cylinder's as the fourth, where J grows as the square.
// So both are read with y0, d and their derivatives multiplied by κ, the power of two that brings κ·R into [1/2, 1).
// The multiplication is exact, and it cancels in the quotient: with every length but R times κ, the sphere's
// det[·]/|y|³ keeps its value, and the cylinder's det[·]/|q|² gains one factor κ, which R/κ in place of R takes out.
// The coefficients then have the size of J, and no term overflows or underflows before J itself does. A plane's c
// has the size of J already.

// unitScale returns κ and 1/κ for a surface of radius r, both exact powers of two.
func unitScale(r intervaljet.Interval) (float64, float64) {
	_, e := math.Frexp(r.Hi)
	e = min(max(e, -1000), 1000)
	return math.Ldexp(1, -e), math.Ldexp(1, e)
}

// times is v·k for a power of two k: exact while each factor is zero or its product rounds to more than 2^-1022 in
// size, and rounded outward elsewhere. 2^-1022 itself is left out because a smaller product can round up to it.
func (v ivec) times(k float64) ivec {
	exact := func(x float64) bool { return x == 0 || math.Abs(x*k) > 0x1p-1022 && math.Abs(x*k) <= math.MaxFloat64 }
	for i, x := range v {
		if exact(x.Lo) && exact(x.Hi) {
			v[i] = intervaljet.Interval{Lo: x.Lo * k, Hi: x.Hi * k}
			continue
		}
		v[i] = x.Mul(intervaljet.Point(k))
	}
	return v
}

// slope is a quantity's value and u-derivative over a station range.
type slope struct{ v, d intervaljet.Interval }

func (a slope) scale(k intervaljet.Interval) slope { return slope{a.v.Mul(k), a.d.Mul(k)} }

// polyAt is the value of the polynomial k[0] + k[1]·λ + k[2]·λ² and its two partials over λ ∈ L; its last term is read
// only when quadratic.
func polyAt(k [3]slope, L intervaljet.Interval, quadratic bool) intervaljet.Grad {
	v, du, dl := k[1].v, k[1].d, k[1].v
	if quadratic {
		t := L.Mul(k[2].v)
		v, du, dl = v.Add(t), du.Add(L.Mul(k[2].d)), dl.Add(t).Add(t)
	}
	return intervaljet.Grad{V: k[0].v.Add(L.Mul(v)), A: k[0].d.Add(L.Mul(du)), B: dl}
}

// det is det[a, b, c].
func det(a, b, c ivec) intervaljet.Interval { return a.dot(b.cross(c)) }

// bandPoly holds J's coefficients on one kind of surface: c and n as above, with n unset on a plane.
type bandPoly struct {
	kind surfaceKind
	c, n [3]slope
}

// bandPolyOf reads J's coefficients on s from the jets of A and of d = B − A over a station range.
func bandPolyOf(s Surface, a, d intervaljet.JVec) bandPoly {
	var y0, a1, a2, d0, d1, d2 ivec // A − C, A′, A″, d, d′, d″
	for i := range 3 {
		y0[i], a1[i], a2[i] = a[i].V.Sub(s.centre[i]), a[i].A, a[i].AA
		d0[i], d1[i], d2[i] = d[i].V, d[i].A, d[i].AA
	}
	two := intervaljet.Point(2)
	p := bandPoly{kind: s.kind}
	inverse := 1.0
	if s.kind != planeSurface {
		var k float64
		k, inverse = unitScale(s.radius)
		y0, a1, a2, d0, d1, d2 = y0.times(k), a1.times(k), a2.times(k), d0.times(k), d1.times(k), d2.times(k)
	}
	// against is c0 and c1 for a last column e that does not depend on u.
	against := func(e ivec) (slope, slope) {
		k := d0.cross(e)
		return slope{a1.dot(k), a2.dot(k).Add(det(a1, d1, e))}, slope{d1.dot(k), d2.dot(k)}
	}
	// square is |e0 + λ·e1|², e0 and e1 having u-derivatives f0 and f1.
	square := func(e0, f0, e1, f1 ivec) [3]slope {
		return [3]slope{
			{e0.dot(e0), e0.dot(f0).Mul(two)},
			{e0.dot(e1).Mul(two), f0.dot(e1).Add(e0.dot(f1)).Mul(two)},
			{e1.dot(e1), e1.dot(f1).Mul(two)},
		}
	}
	switch s.kind {
	case planeSurface:
		p.c[0], p.c[1] = against(s.axis)
	case sphereSurface:
		c0, c1 := against(y0)
		c1.d = c1.d.Add(det(d1, d0, a1))
		r2 := s.radius.Sq()
		p.c[0], p.c[1] = c0.scale(r2), c1.scale(r2)
		p.n = square(y0, a1, d0, d1)
	case cylinderSurface:
		flat := func(v ivec) (ivec, intervaljet.Interval) {
			along := v.dot(s.axis)
			return v.sub(s.axis.scale(along)), along
		}
		q0, _ := flat(y0)
		f0, sigma := flat(a1)
		q1, delta := flat(d0)
		f1, deltaU := flat(d1)
		c0, c1 := against(q0)
		m0, m1 := against(s.axis)
		c0.d = c0.d.Sub(sigma.Mul(m0.v))
		c1.d = c1.d.Add(det(d1, d0, f0)).Sub(deltaU.Mul(m0.v)).Sub(delta.Mul(m0.d))
		c1.v = c1.v.Sub(delta.Mul(m0.v))
		c2 := slope{delta.Mul(m1.v).Neg(), deltaU.Mul(m1.v).Add(delta.Mul(m1.d)).Neg()}
		radius := s.radius.Mul(intervaljet.Point(inverse))
		p.c = [3]slope{c0.scale(radius), c1.scale(radius), c2.scale(radius)}
		p.n = square(q0, f0, q1, f1)
	}
	return p
}

// weight is N^-p over λ ∈ L with N's enclosure and 1/N; ok is false when N may reach zero.
func (p bandPoly) weight(n intervaljet.Interval) (intervaljet.Interval, intervaljet.Interval, bool) {
	inv, ok := intervaljet.Point(1).Div(n)
	if !ok || !(n.Lo > 0) {
		return intervaljet.Interval{}, intervaljet.Interval{}, false
	}
	if p.kind == cylinderSurface {
		return inv, inv, true
	}
	root, ok := inv.Sqrt()
	return inv.Mul(root), inv, ok
}

// value encloses J over λ ∈ L.
func (p bandPoly) value(L intervaljet.Interval) (intervaljet.Interval, bool) {
	num := polyValue(p.c, L, p.kind == cylinderSurface)
	if p.kind == planeSurface {
		return num, true
	}
	w, _, ok := p.weight(polyValue(p.n, L, true))
	return num.Mul(w), ok
}

// polyValue is polyAt's value alone.
func polyValue(k [3]slope, L intervaljet.Interval, quadratic bool) intervaljet.Interval {
	v := k[1].v
	if quadratic {
		v = v.Add(L.Mul(k[2].v))
	}
	return k[0].v.Add(L.Mul(v))
}

// read encloses J and its two partials over λ ∈ L. With J = c·N^-p, each partial is
// N^-p·(∂c − p·c·∂N/N).
func (p bandPoly) read(L intervaljet.Interval) (intervaljet.Grad, bool) {
	num := polyAt(p.c, L, p.kind == cylinderSurface)
	if p.kind == planeSurface {
		return num, true
	}
	n := polyAt(p.n, L, true)
	w, inv, ok := p.weight(n.V)
	if !ok {
		return intervaljet.Grad{}, false
	}
	g := num.V.Mul(inv)
	if p.kind == sphereSurface {
		g = g.Mul(intervaljet.Point(1.5))
	}
	return intervaljet.Grad{
		V: num.V.Mul(w),
		A: num.A.Sub(g.Mul(n.A)).Mul(w),
		B: num.B.Sub(g.Mul(n.B)).Mul(w),
	}, true
}

// narrowed returns cell with each coordinate's value and first derivative also read by the mean value theorem from mid,
// the jets at a station at most h from every station of the range: f(u) = f(m) + f′(ξ)·(u − m). Both readings enclose
// the exact range, so their common part does. d = B − A gains most: over a range its two terms cancel only at equal
// stations, which their difference as intervals does not see.
func narrowed(cell, mid intervaljet.JVec, h float64) intervaljet.JVec {
	step := intervaljet.Interval{Lo: -h, Hi: h}
	meet := func(x, y intervaljet.Interval) intervaljet.Interval {
		return intervaljet.Interval{Lo: max(x.Lo, y.Lo), Hi: min(x.Hi, y.Hi)}
	}
	for i := range 3 {
		cell[i].A = meet(cell[i].A, mid[i].A.Add(cell[i].AA.Mul(step)))
		cell[i].V = meet(cell[i].V, mid[i].V.Add(cell[i].A.Mul(step)))
	}
	return cell
}
