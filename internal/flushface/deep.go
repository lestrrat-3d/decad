package flushface

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Deep reports whether point p of the outline's plane lies inside the region the outline bounds and farther than
// margin from every edge, both read in the plane that drops o.Axis (agent-docs/coplanar-contact-design.md §19.4). The
// projection never lengthens a distance, so a projected distance above margin is an in-plane distance above it too.
// Every acceptance is exact: the squared distance of p from each edge, and the side of p for each edge the ray toward
// +u crosses, are read in proof.Dyadic, exact over the held floats. A float distance below margin rejects at once, since rejecting
// is always sound. It steps budget once per edge.
func Deep(budget *proofbound.WorkBudget, o Outline, p r3.Vec, margin float64) (bool, error) {
	if len(o.Edges) == 0 || !finiteBound(margin) || !proofbound.FiniteVec(p) {
		return false, nil
	}
	m := proof.MustDyOf(margin)
	m2 := proof.DyMul(m, m)
	q := dyad2(p, o.Axis)
	pu, pv := proj(p, o.Axis)
	crossings := 0
	for _, e := range o.Edges {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if !proofbound.FiniteVec(e.A) || !proofbound.FiniteVec(e.B) {
			return false, nil
		}
		au, av := proj(e.A, o.Axis)
		bu, bv := proj(e.B, o.Axis)
		if segDistFloat(pu, pv, au, av, bu, bv) < margin*(1-1e-6) {
			return false, nil
		}
		a, b := dyad2(e.A, o.Axis), dyad2(e.B, o.Axis)
		if segWithin(q, a, b, m2) {
			return false, nil
		}
		// Half-open rule: an edge counts when exactly one end lies above p, and then it crosses the ray toward +u
		// when p lies on the side of the edge's line that its direction along v names. p is off the edge, so the
		// orientation is not zero.
		aAbove, bAbove := proof.DyCmp(a[1], q[1]) > 0, proof.DyCmp(b[1], q[1]) > 0
		if aAbove == bAbove {
			continue
		}
		up := proof.DyCmp(b[1], a[1])
		if up*dcross(dsub(b, a), dsub(q, a)).Sign() > 0 {
			crossings++
		}
	}
	return crossings%2 == 1, nil
}

// proj returns p's two coordinates in the plane that drops axis, in rat2's order.
func proj(p r3.Vec, axis int) (float64, float64) {
	c := [3]float64{p.X, p.Y, p.Z}
	switch axis {
	case 0:
		return c[1], c[2]
	case 1:
		return c[0], c[2]
	}
	return c[0], c[1]
}

// segDistFloat is the float distance from (pu, pv) to the segment from (au, av) to (bu, bv); it only screens.
func segDistFloat(pu, pv, au, av, bu, bv float64) float64 {
	du, dv := bu-au, bv-av
	wu, wv := pu-au, pv-av
	l2 := du*du + dv*dv
	t := 0.0
	if l2 > 0 {
		t = math.Max(0, math.Min(1, (wu*du+wv*dv)/l2))
	}
	return math.Hypot(wu-t*du, wv-t*dv)
}

// segWithin reports whether the squared distance from q to the segment from a to b is at most m2, exactly. Past
// neither end it compares cross² with m2·|b−a|², so nothing divides.
func segWithin(q, a, b dv, m2 proof.Dyadic) bool {
	d, w := dsub(b, a), dsub(q, a)
	l2 := ddot(d, d)
	t := ddot(w, d)
	if t.Sign() <= 0 || l2.Sign() == 0 {
		return proof.DyCmp(ddot(w, w), m2) <= 0
	}
	if proof.DyCmp(t, l2) >= 0 {
		qb := dsub(q, b)
		return proof.DyCmp(ddot(qb, qb), m2) <= 0
	}
	c := dcross(d, w)
	return proof.DyCmp(proof.DyMul(c, c), proof.DyMul(m2, l2)) <= 0
}

// dv is rv in proof.Dyadic, for the reads that take one step per outline edge.
type dv [2]proof.Dyadic

// dyad2 is rat2 in proof.Dyadic. Its caller has proven p finite.
func dyad2(p r3.Vec, axis int) dv {
	u, v := proj(p, axis)
	return dv{proof.MustDyOf(u), proof.MustDyOf(v)}
}

func dsub(p, q dv) dv {
	return dv{proof.DySubScalar(p[0], q[0]), proof.DySubScalar(p[1], q[1])}
}

func ddot(u, v dv) proof.Dyadic {
	return proof.DyAdd(proof.DyMul(u[0], v[0]), proof.DyMul(u[1], v[1]))
}

func dcross(u, v dv) proof.Dyadic {
	return proof.DySubScalar(proof.DyMul(u[0], v[1]), proof.DyMul(u[1], v[0]))
}
