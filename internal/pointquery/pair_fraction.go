package pointquery

import (
	"github.com/lestrrat-3d/decad/internal/proof"
)

// planeSeparates reports whether the corners of t all lie strictly on one side
// of the plane through s with normal n, so the two triangles share no point.
func planeSeparates(s, t *[3]proof.DyV3, n proof.DyV3) bool {
	side := proof.DvDot(n, proof.DvSub(t[0], s[0])).Sign()
	return side != 0 && proof.DvDot(n, proof.DvSub(t[1], s[0])).Sign() == side &&
		proof.DvDot(n, proof.DvSub(t[2], s[0])).Sign() == side
}

// edgesInnerFraction is the squared distance between the segment from p0 along
// d1 and the segment from q0 along d2 when their nearest points lie strictly
// inside both, and false otherwise. With n = d1×d2 and r = q0−p0 it is the
// squared distance of the two lines, (r·n)²/|n|², and the nearest points lie at
// ((r×d2)·n)/|n|² of the first segment and ((r×d1)·n)/|n|² of the second.
func edgesInnerFraction(p0, q0, d1, d2 proof.DyV3) (dyFraction, bool) {
	n := proof.DvCross(d1, d2)
	den := proof.DvDot(n, n)
	if den.IsZero() {
		return dyFraction{}, false
	}
	inside := func(num proof.Dyadic) bool { return num.Sign() > 0 && proof.DyCmp(num, den) < 0 }
	r := proof.DvSub(q0, p0)
	if !inside(proof.DvDot(proof.DvCross(r, d2), n)) || !inside(proof.DvDot(proof.DvCross(r, d1), n)) {
		return dyFraction{}, false
	}
	offset := proof.DvDot(r, n)
	return dyFraction{proof.DyMul(offset, offset), den}, true
}

// trianglePairFraction is the squared distance of trianglePairNearest for two
// triangles that share no point, without its witness and without reducing a
// fraction. The least distance of such a pair is attained at a corner of one
// triangle or strictly inside an edge of each.
func trianglePairFraction(s, t *[3]proof.DyV3) (dyFraction, error) {
	best, err := triangleDistanceFraction(s[0], t[0], t[1], t[2])
	if err != nil {
		return dyFraction{}, err
	}
	for k := 1; k < 6; k++ {
		p, tri := &s[k%3], t
		if k >= 3 {
			p, tri = &t[k-3], s
		}
		f, err := triangleDistanceFraction(*p, tri[0], tri[1], tri[2])
		if err != nil {
			return dyFraction{}, err
		}
		if f.less(best) {
			best = f
		}
	}
	var edges [3]proof.DyV3
	for j := range edges {
		edges[j] = proof.DvSub(t[(j+1)%3], t[j])
	}
	for i := range 3 {
		edge := proof.DvSub(s[(i+1)%3], s[i])
		for j := range 3 {
			if f, ok := edgesInnerFraction(s[i], t[j], edge, edges[j]); ok && f.less(best) {
				best = f
			}
		}
	}
	return best, nil
}
