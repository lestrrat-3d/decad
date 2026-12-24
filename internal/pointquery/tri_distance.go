package pointquery

import (
	"math/big"
)

// pairWitness is one candidate of the least distance between two closed triangles: its exact squared distance and
// the exact points a on the first triangle and b on the second that attain it.
type pairWitness struct {
	distance *big.Rat
	a, b     ratVec
}

// better reports whether w beats v: a smaller squared distance, or an equal one whose (a, b) is lexicographically
// smaller, comparing a.x, a.y, a.z, b.x, b.y, b.z as rationals. A witness with no distance never beats another.
func (w pairWitness) better(v pairWitness) bool {
	if w.distance == nil {
		return false
	}
	if v.distance == nil {
		return true
	}
	if c := w.distance.Cmp(v.distance); c != 0 {
		return c < 0
	}
	return lexCompare(w.a, w.b, v.a, v.b) < 0
}

// lexCompare orders the point pairs (a, b) and (c, d) lexicographically over their six exact coordinates.
func lexCompare(a, b, c, d ratVec) int {
	for i := range 3 {
		if s := a[i].Cmp(c[i]); s != 0 {
			return s
		}
	}
	for i := range 3 {
		if s := b[i].Cmp(d[i]); s != 0 {
			return s
		}
	}
	return 0
}

// pointLess reports whether p is lexicographically before q.
func pointLess(p, q ratVec) bool {
	for i := range 3 {
		if s := p[i].Cmp(q[i]); s != 0 {
			return s < 0
		}
	}
	return false
}

// along returns p + t·d.
func along(p, d ratVec, t *big.Rat) ratVec {
	var out ratVec
	for i := range out {
		out[i] = new(big.Rat).Add(p[i], new(big.Rat).Mul(t, d[i]))
	}
	return out
}

// segmentTriangleHit returns the lexicographically smallest point the closed segment pq shares with the closed
// triangle abc, whose exact normal is nonzero, and whether they share one. A segment that crosses the triangle's
// plane meets it in at most one point. A segment in the plane meets it in a sub-segment, whose lexicographically
// smallest point is one of its two ends, because the lexicographic order along a line follows its parameter one way.
func segmentTriangleHit(p, q, a, b, c ratVec) (ratVec, bool) {
	normal := cross(subtract(b, a), subtract(c, a))
	dp, dq := dot(normal, subtract(p, a)), dot(normal, subtract(q, a))
	if dp.Sign()*dq.Sign() > 0 {
		return ratVec{}, false
	}
	direction := subtract(q, p)
	corners := [3]ratVec{a, b, c}
	if dp.Sign() != 0 || dq.Sign() != 0 {
		// dp and dq differ: one is zero or they have opposite signs.
		t := new(big.Rat).Quo(dp, new(big.Rat).Sub(dp, dq))
		x := along(p, direction, t)
		for i := range corners {
			start, end := corners[i], corners[(i+1)%3]
			if dot(cross(subtract(end, start), subtract(x, start)), normal).Sign() < 0 {
				return ratVec{}, false
			}
		}
		return x, true
	}
	// In the plane, edge i keeps the points x with n·((end − start)×(x − start)) ≥ 0. Along x(t) = p + t·(q − p)
	// that is α + β·t ≥ 0, which clips t ∈ [0, 1] to [lo, hi].
	lo, hi := new(big.Rat), big.NewRat(1, 1)
	for i := range corners {
		start, end := corners[i], corners[(i+1)%3]
		edgeNormal := cross(normal, subtract(end, start))
		alpha := dot(edgeNormal, subtract(p, start))
		beta := dot(edgeNormal, direction)
		switch beta.Sign() {
		case 0:
			if alpha.Sign() < 0 {
				return ratVec{}, false
			}
		case 1:
			// t ≥ −α/β.
			if bound := new(big.Rat).Quo(new(big.Rat).Neg(alpha), beta); bound.Cmp(lo) > 0 {
				lo = bound
			}
		default:
			// t ≤ −α/β.
			if bound := new(big.Rat).Quo(new(big.Rat).Neg(alpha), beta); bound.Cmp(hi) < 0 {
				hi = bound
			}
		}
	}
	if lo.Cmp(hi) > 0 {
		return ratVec{}, false
	}
	first, last := along(p, direction, lo), along(p, direction, hi)
	if pointLess(last, first) {
		return last, true
	}
	return first, true
}

// segmentPairNearest returns the least squared distance between the closed segments p0p1 and q0q1, both of positive
// length, and the points on each that attain it. When the unconstrained minimiser of |p(s) − q(t)|² lies strictly
// inside both segments it is the unique answer. Otherwise the least distance is attained with one parameter at an
// end, so it is the best of the four end-to-segment candidates, ties broken lexicographically on the point pair.
func segmentPairNearest(p0, p1, q0, q1 ratVec) pairWitness {
	d1, d2, r := subtract(p1, p0), subtract(q1, q0), subtract(p0, q0)
	a, e, b := dot(d1, d1), dot(d2, d2), dot(d1, d2)
	c, f := dot(d1, r), dot(d2, r)
	denominator := new(big.Rat).Sub(new(big.Rat).Mul(a, e), new(big.Rat).Mul(b, b))
	if denominator.Sign() != 0 {
		s := new(big.Rat).Sub(new(big.Rat).Mul(b, f), new(big.Rat).Mul(c, e))
		s.Quo(s, denominator)
		t := new(big.Rat).Sub(new(big.Rat).Mul(a, f), new(big.Rat).Mul(b, c))
		t.Quo(t, denominator)
		one := big.NewRat(1, 1)
		if s.Sign() > 0 && s.Cmp(one) < 0 && t.Sign() > 0 && t.Cmp(one) < 0 {
			x, y := along(p0, d1, s), along(q0, d2, t)
			gap := subtract(x, y)
			return pairWitness{distance: dot(gap, gap), a: x, b: y}
		}
	}
	var best pairWitness
	for _, end := range [2]ratVec{p0, p1} {
		distance, foot := segmentNearestWithAxis(end, q0, q1, d2, e)
		if w := (pairWitness{distance: distance, a: end, b: foot}); w.better(best) {
			best = w
		}
	}
	for _, end := range [2]ratVec{q0, q1} {
		distance, foot := segmentNearestWithAxis(end, p0, p1, d1, a)
		if w := (pairWitness{distance: distance, a: foot, b: end}); w.better(best) {
			best = w
		}
	}
	return best
}

// trianglePairNearest returns the least squared distance between the closed triangles s and t, each with a nonzero
// exact normal, and the witness pair that attains it, s's point first. It checks all six exact segment–triangle
// intersections before comparing the six vertex–triangle and nine edge–edge candidates. Among equal candidates the
// lexicographically smallest point pair wins, so the witness depends on neither vertex nor edge order.
func trianglePairNearest(s, t [3]ratVec) (pairWitness, error) {
	return trianglePairNearestWithDisjointBoxes(s, t, false)
}

// trianglePairNearestWithDisjointBoxes skips the exact intersection checks when a positive box lower bound already
// proves the triangles disjoint.
func trianglePairNearestWithDisjointBoxes(s, t [3]ratVec, boxesDisjoint bool) (pairWitness, error) {
	if !boxesDisjoint {
		if x, ok := trianglePairHit(s, t); ok {
			return pairWitness{distance: new(big.Rat), a: x, b: x}, nil
		}
	}
	var best pairWitness
	for _, v := range s {
		distance, foot, err := triangleNearest(v, t[0], t[1], t[2])
		if err != nil {
			return pairWitness{}, err
		}
		if w := (pairWitness{distance: distance, a: v, b: foot}); w.better(best) {
			best = w
		}
	}
	for _, v := range t {
		distance, foot, err := triangleNearest(v, s[0], s[1], s[2])
		if err != nil {
			return pairWitness{}, err
		}
		if w := (pairWitness{distance: distance, a: foot, b: v}); w.better(best) {
			best = w
		}
	}
	for i := range 3 {
		for j := range 3 {
			if w := segmentPairNearest(s[i], s[(i+1)%3], t[j], t[(j+1)%3]); w.better(best) {
				best = w
			}
		}
	}
	return best, nil
}

// trianglePairHit returns the lexicographically smallest of the points the six exact segment–triangle tests of s and
// t report, and whether the closed triangles share a point.
func trianglePairHit(s, t [3]ratVec) (ratVec, bool) {
	var hit ratVec
	found := false
	consider := func(x ratVec) {
		if !found || pointLess(x, hit) {
			hit, found = x, true
		}
	}
	for i := range 3 {
		if x, ok := segmentTriangleHit(s[i], s[(i+1)%3], t[0], t[1], t[2]); ok {
			consider(x)
		}
		if x, ok := segmentTriangleHit(t[i], t[(i+1)%3], s[0], s[1], s[2]); ok {
			consider(x)
		}
	}
	return hit, found
}
