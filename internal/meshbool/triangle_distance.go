package meshbool

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// TriTriDistanceExceeds reports whether the closed float triangles ta and tb
// provably stand farther apart than slack. It answers true only when both of
// these hold, for every input, including NaN, infinite and out-of-range ones:
//
//   - The float reading is far: TriTriDistance(ta, tb) > slack.
//   - A proof shows that the exact distance between the two triangles exceeds
//     slack: a gap along an axis, float error charged, or
//     triDistanceExactAbove's exact distance. The axes are triGapAbove's
//     seventeen and the offset between the float closest points of the
//     nearest edge pair, which triTriDistanceEdgeOffset returns with the
//     float reading.
//
// The float reading alone decides only "near". Its candidates carry an
// absolute float error of about eps*m (m the largest coordinate magnitude),
// far more for two edges near parallel, where SegSegDist3's a*c - b*b
// cancels, and for a sliver facet, whose float normal is tilted. The
// relative nudge TriTriDistance applies does not cover that error, so the
// float reading can exceed slack while the exact distance does not.
//
// The answer never turns from false to true as slack grows. The float
// reading, the axis thresholds and the exact comparison are each monotone in
// slack, so a pair far at one slack is far at every smaller one.
//
// The float reading skips the distance candidates that a separating axis
// along a facet normal proves exceed slack, and answers from the rest exactly
// as TriTriDistance's minimum would. Such an axis is one of triGapAbove's, so
// it also proves the exact distance. A pair that neither normal separates
// takes TriTriDistance in full, and then needs one of the other sixteen axes
// or the exact distance. Any direction n separates the triangles by at least
// the gap of their projections over |n|, so an axis needs no exactness of its
// own. The nearest-edge offset is the separating direction of a pair whose
// nearest points lie on an edge of each, and a facet normal is that of a pair
// whose nearest point lies inside a facet. So among pairs inside the axes'
// range, the exact distance runs for one whose distance lies within the axis
// threshold's margin of slack, or whose float closest points are poorly
// placed (two edges near parallel). Corners past 2^200 in magnitude, and a
// negative slack, skip the axes and go straight to triDistanceExactAbove.
//
// TriTriDistance(ta, tb) > slack holds exactly when every one of its fifteen
// candidates d satisfies d > 0 and fl(d*(1-1e-12)) > slack: the minimum is
// one of them (NaN wins the fold, and x -> fl(x*c) is monotone for x > 0),
// and a candidate failing the test makes the result 0, or a value no larger
// than its own, that is not above slack.
//
// The skip applies only to finite slack >= 0 and corners whose coordinates
// are finite with magnitude at most m <= 2^200, so no step of TriTriDistance
// overflows or produces a NaN. Let n be the facet normal PointTriDistance
// projects along (triNormal). The interval of the corners' projections onto
// n is separated by a gap G from the other facet's: then every point of one
// facet lies at least G/|n| from every point of the other, and from the
// other's corner along n. axisGapExceeds proves G/|n| >= thr with
// thr = slack + (slack+m)*2^-26 + 2^-199, charging each projection's float
// error at 2^-49*|n|_1*m (above 4*gamma3*|n|_1*m) and the remaining few
// roundings to its 2^-40 margins.
//
// Every candidate is the float length of the difference of two computed
// points. A segment candidate's points lie within 9*eps*m of points of the
// two closed segments (s and t are clamped into [0, 1]), and a foot
// candidate's length is within 18*eps of the point's distance along n to the
// facet's first corner, less 16*eps*m (eps = 2^-53, nn >= 2^-300 keeps the
// underflow terms below 2^-900). So each skipped candidate is at least
// D*(1-2^-48) - 2^-47*m with D >= thr, which exceeds slack*(1+2^-27) + 2^-200,
// and its fl(d*(1-1e-12)) exceeds slack. An axis along A's normal bounds the
// edge candidates and B's corners' foot candidates on A; B's normal bounds
// the edge candidates and A's corners' foot candidates on B. The foot
// candidates no axis bounds are computed by PointTriDistance's own foot code
// (pointTriFoot): an edge fallback it takes is bounded by either axis.
// Without a normal axis the float reading is TriTriDistance's own.
func TriTriDistanceExceeds(ta, tb [3]r3.Vec, slack float64) bool {
	m, ok := triPairScale(ta, tb)
	if !ok || !(slack >= 0 && slack <= math.MaxFloat64) {
		return TriTriDistance(ta, tb) > slack && triDistanceExactAbove(ta, tb, slack)
	}
	far, exact := triTriDistanceFloatDecision(ta, tb, m, slack, nil)
	return far || exact && triDistanceExactAbove(ta, tb, slack)
}

// separatingAxis holds the direction that last separated a pair with no
// separating facet normal. Pairs classified one after another are usually
// separated by the same direction. The zero value holds none, since
// axisGapExceeds refuses a zero vector. It belongs to one loop on one
// goroutine.
type separatingAxis struct {
	n r3.Vec
	// first is the first operand's facet of the last pair. A scan lists the candidates of one facet together, so its
	// corners are usually the ones the pair before read.
	first facetCorners
	// byProof takes a gap an axis proves as the answer, with no foot candidate read (ProofRun).
	byProof bool
}

// facetCorners is one facet's corners, held for the loop that reads them. The mesh must not move meanwhile.
type facetCorners struct {
	mesh  *BoolMesh
	facet int
	at    [3]r3.Vec
}

// corners is TriCorners(m, i) for the first operand of a pair.
func (s *separatingAxis) corners(m *BoolMesh, i int) [3]r3.Vec {
	if s.first.mesh != m || s.first.facet != i {
		s.first = facetCorners{mesh: m, facet: i, at: TriCorners(m, i)}
	}
	return s.first.at
}

// DistanceRun tests many pairs in turn, each as TriTriDistanceExceeds does. It
// keeps the direction that last separated a pair (separatingAxis). The zero
// value is ready, and it belongs to one loop on one goroutine.
type DistanceRun struct{ axis separatingAxis }

// ProofRun is a DistanceRun whose Exceeds is also true wherever an axis alone proves the exact distance above slack.
// The projection onto any finite direction bounds the distance from below, so such a pair needs no float reading of
// its feet; that reading can fail a proven pair where a facet is thin.
func ProofRun() DistanceRun { return DistanceRun{axis: separatingAxis{byProof: true}} }

// Exceeds is TriTriDistanceExceeds, or for a ProofRun true in those cases and the ones ProofRun names.
func (r *DistanceRun) Exceeds(ta, tb [3]r3.Vec, slack float64) bool {
	return triTriDistanceExceedsFrom(ta, tb, slack, &r.axis)
}

// triTriDistanceExceedsFrom is TriTriDistanceExceeds for a caller that tests
// many pairs in turn and keeps axis between them. The answer is the same.
func triTriDistanceExceedsFrom(ta, tb [3]r3.Vec, slack float64, axis *separatingAxis) bool {
	m, ok := triPairScale(ta, tb)
	if !ok || !(slack >= 0 && slack <= math.MaxFloat64) {
		return TriTriDistanceExceeds(ta, tb, slack)
	}
	far, exact := triTriDistanceFloatDecision(ta, tb, m, slack, axis)
	return far || exact && triDistanceExactAbove(ta, tb, slack)
}

// triTriDistanceFloatDecision reports a proven far pair or a float reading
// that still needs the exact distance test. Its inputs passed triPairScale.
//
// With a nil last, or when a normal axis clears, or when either facet's area is
// not proven (areaProven), it works as TriTriDistanceExceeds documents.
// Otherwise it tries last's direction and then the edge axes before it
// computes the float distance. A direction that clears thr needs no exactness
// and no margin beyond axisGapExceeds's own, whichever pair it came from: the
// projection argument bounds the distance between the two triangles below for
// any finite n, so every segment candidate exceeds slack, and only the six
// foot candidates remain to be read. The answer for the float distance is then
// the one computed in full. An edge axis of this pair is one the full path
// also tries. A carried direction may not be: the full path could instead
// reach far through triDistanceExactAbove, which answers true for two facets
// of nonzero area that far apart and false for a facet of zero area. Hence the
// area condition. On success last holds the direction that cleared.
func triTriDistanceFloatDecision(ta, tb [3]r3.Vec, m, slack float64, last *separatingAxis) (bool, bool) {
	thr := slack + (slack+m)*0x1p-26 + 0x1p-199
	na, nb := triNormal(ta), triNormal(tb)
	clearA := axisGapExceeds(na, ta, tb, m, thr)
	clearB := axisGapExceeds(nb, ta, tb, m, thr)
	if !clearA && !clearB {
		edgesFailed := false
		if last != nil && areaProven(na, m) && areaProven(nb, m) {
			if axisGapExceeds(last.n, ta, tb, m, thr) {
				return last.byProof || feetExceed(ta, tb, na, nb, slack), false
			}
			if n, ok := edgeAxisAbove(ta, tb, na, nb, m, thr); ok {
				last.n = n
				return last.byProof || feetExceed(ta, tb, na, nb, slack), false
			}
			edgesFailed = true
		}
		d, offset := triTriDistanceEdgeOffset(ta, tb)
		if !(d > slack) {
			return false, false
		}
		far := axisGapExceeds(offset, ta, tb, m, thr)
		if far && last != nil {
			last.n = offset
		}
		far = far || !edgesFailed && edgeAxesGapExceeds(ta, tb, na, nb, m, thr)
		return far, !far
	}
	if last != nil && last.byProof {
		return true, false
	}
	for i := range 3 {
		if !clearB {
			if d, foot := pointTriFoot(ta[i], tb, nb); foot && !distanceCandidateExceeds(d, slack) {
				return false, false
			}
		}
		if !clearA {
			if d, foot := pointTriFoot(tb[i], ta, na); foot && !distanceCandidateExceeds(d, slack) {
				return false, false
			}
		}
	}
	return true, false
}

// feetExceed reports whether all six foot candidates of TriTriDistance that
// have a foot exceed slack: each corner against the other facet's plane.
func feetExceed(ta, tb [3]r3.Vec, na, nb r3.Vec, slack float64) bool {
	for i := range 3 {
		if d, foot := pointTriFoot(ta[i], tb, nb); foot && !distanceCandidateExceeds(d, slack) {
			return false
		}
		if d, foot := pointTriFoot(tb[i], ta, na); foot && !distanceCandidateExceeds(d, slack) {
			return false
		}
	}
	return true
}

// areaProven reports whether the float normal n = triNormal(t) of a facet
// whose coordinates have magnitude at most m <= 2^200 proves the exact normal
// nonzero. Let eps = 2^-53. Each edge component is a difference of two
// coordinates, so its exact value E is at most 2m and its float value is
// E(1+d), |d| <= eps. A component of n is the rounded difference of two
// rounded products of such values, so it is within gamma4 (just over 4*eps)
// of the exact component relative to |E1*F1| + |E2*F2| <= 8*m^2, plus 2^-1073
// for products that underflow: within 2^-47.9*m^2 + 2^-1073. A component
// above 2^-46*m^2 + 2^-1000 therefore has a nonzero exact value. A facet of
// zero area never passes.
func areaProven(n r3.Vec, m float64) bool {
	bound := float64(m*m)*0x1p-46 + 0x1p-1000
	return absFloat(n.X) > bound || absFloat(n.Y) > bound || absFloat(n.Z) > bound
}

// edgeAxesGapExceeds reports whether one of the fifteen axes triGapAbove
// tries after the facet normals na and nb proves a gap over thr: each edge
// crossed with its own facet's normal, and the nine edge-edge cross products.
// m and thr are as axisGapExceeds takes them.
func edgeAxesGapExceeds(ta, tb [3]r3.Vec, na, nb r3.Vec, m, thr float64) bool {
	_, ok := edgeAxisAbove(ta, tb, na, nb, m, thr)
	return ok
}

// edgeAxisAbove is the first of edgeAxesGapExceeds's axes that proves the gap.
func edgeAxisAbove(ta, tb [3]r3.Vec, na, nb r3.Vec, m, thr float64) (r3.Vec, bool) {
	for i := range 3 {
		ea, eb := ta[(i+1)%3].Sub(ta[i]), tb[(i+1)%3].Sub(tb[i])
		if n := ea.Cross(na); axisGapExceeds(n, ta, tb, m, thr) {
			return n, true
		}
		if n := eb.Cross(nb); axisGapExceeds(n, ta, tb, m, thr) {
			return n, true
		}
		for j := range 3 {
			ej := tb[(j+1)%3].Sub(tb[j])
			if n := ea.Cross(ej); axisGapExceeds(n, ta, tb, m, thr) {
				return n, true
			}
		}
	}
	return r3.Vec{}, false
}

// triDistanceExactAbove reports whether the exact distance between the closed
// float triangles ta and tb exceeds slack. A non-finite corner, a NaN slack
// and an infinite one answer false. A slack below zero is below every
// distance and answers true. Otherwise disjointTriDistance2Above decides on
// the corners' exact rationals: at slack zero it answers whether the
// triangles are disjoint. It refuses a degenerate triangle.
func triDistanceExactAbove(ta, tb [3]r3.Vec, slack float64) bool {
	for _, t := range [2]*[3]r3.Vec{&ta, &tb} {
		for _, v := range t {
			if proofbound.IsNonFinite(v.X) || proofbound.IsNonFinite(v.Y) || proofbound.IsNonFinite(v.Z) {
				return false
			}
		}
	}
	if slack < 0 {
		return true
	}
	if !(slack <= math.MaxFloat64) {
		return false
	}
	bound2 := proof.FloatRat(slack)
	bound2.Mul(bound2, bound2)
	a := [3]proof.Xpt{proof.XptOf(ta[0]), proof.XptOf(ta[1]), proof.XptOf(ta[2])}
	b := [3]proof.Xpt{proof.XptOf(tb[0]), proof.XptOf(tb[1]), proof.XptOf(tb[2])}
	return disjointTriDistance2Above(a, b, bound2)
}

// distanceCandidateExceeds reports whether the TriTriDistance candidate d,
// were it the minimum, would make TriTriDistance exceed slack.
func distanceCandidateExceeds(d, slack float64) bool {
	return d > 0 && d*(1-1e-12) > slack
}

// triPairScale is the largest coordinate magnitude of the six corners, and
// whether every coordinate is finite with magnitude at most 2^200.
func triPairScale(ta, tb [3]r3.Vec) (float64, bool) {
	m := max(triScale(ta), triScale(tb))
	if !(m <= 0x1p200) {
		return 0, false
	}
	return m, true
}

// triScale is the largest coordinate magnitude of t, or NaN when it has a NaN coordinate.
func triScale(t [3]r3.Vec) float64 { return max(vecScale(t[0]), vecScale(t[1]), vecScale(t[2])) }

func vecScale(v r3.Vec) float64 { return max(absFloat(v.X), absFloat(v.Y), absFloat(v.Z)) }

// axisGapExceeds reports whether the corners of ta and tb project onto n in
// intervals whose gap, divided by |n|, provably exceeds thr. m bounds every
// coordinate magnitude, as triPairScale returns it. It refuses an axis with
// n·n below 2^-300.
func axisGapExceeds(n r3.Vec, ta, tb [3]r3.Vec, m, thr float64) bool {
	if !(n.Dot(n) >= 0x1p-300) {
		return false
	}
	loA, hiA := n.Dot(ta[0]), n.Dot(ta[0])
	loB, hiB := n.Dot(tb[0]), n.Dot(tb[0])
	for i := 1; i < 3; i++ {
		if p := n.Dot(ta[i]); p < loA {
			loA = p
		} else if p > hiA {
			hiA = p
		}
		if p := n.Dot(tb[i]); p < loB {
			loB = p
		} else if p > hiB {
			hiB = p
		}
	}
	gap := loB - hiA
	if g := loA - hiB; g > gap {
		gap = g
	}
	l1 := absFloat(n.X) + absFloat(n.Y) + absFloat(n.Z)
	return gap-l1*m*0x1p-49 > n.Len()*thr*(1+0x1p-40)
}

// absFloat is |x| by comparison: the race build instruments math.Abs.
func absFloat(x float64) float64 {
	if x < 0 {
		return -x
	}
	return x
}

// DisjointTriDistanceAbove proves that two closed, nondegenerate triangles
// have Euclidean distance strictly greater than bound. It refuses a pair that
// touches or intersects, an invalid bound, or a degenerate triangle. The
// exact separating-axis pass proves disjointness before the distance pass;
// the vertex-face and edge-edge candidates are complete only for disjoint
// triangles. All comparisons use rational coordinates and the exact dyadic
// value of bound.
func DisjointTriDistanceAbove(a, b [3]proof.Xpt, bound float64) bool {
	if bound <= 0 || math.IsNaN(bound) || math.IsInf(bound, 0) {
		return false
	}
	bound2 := proof.FloatRat(bound)
	bound2.Mul(bound2, bound2)
	return disjointTriDistance2Above(a, b, bound2)
}

// awayFromTri points from about the nearest point of t to p.
func awayFromTri(p r3.Vec, t [3]r3.Vec) r3.Vec {
	n := triNormal(t)
	if _, ok := pointTriFoot(p, t, n); ok {
		return n
	}
	best, away := posInf, r3.Vec{}
	for i := range 3 {
		q, v := t[i], t[(i+1)%3].Sub(t[i])
		off := p.Sub(q.Add(v.Scale(Clamp01(v.Dot(p.Sub(q)), v.Dot(v)))))
		if d := off.Dot(off); d < best {
			best, away = d, off
		}
	}
	return away
}

// pointTriDistanceExceeds reports whether p provably stands farther than by from the closed triangle t. PointTriDistance
// alone is off by the rounding of t's own coordinates, and by more on a thin t. t may be collapsed.
func pointTriDistanceExceeds(p r3.Vec, t [3]r3.Vec, by float64) bool {
	// The way from the nearest point of t parts the two by their whole distance, so it nearly always settles the answer.
	at := [3]r3.Vec{p, p, p}
	if m, ok := triPairScale(at, t); ok && by >= 0 && axisGapExceeds(awayFromTri(p, t), at, t, m, by) {
		return true
	}
	if !(PointTriDistance(p, t) > by) || !finiteVec(p) || !finiteVec(t[0]) || !finiteVec(t[1]) || !finiteVec(t[2]) {
		return false
	}
	if TriTriDistanceExceeds([3]r3.Vec{p, p, p}, t, by) {
		return true
	}
	by2 := proof.FloatRat(by)
	by2.Mul(by2, by2)
	x, tri := proof.XptOf(p), [3]proof.Xpt{proof.XptOf(t[0]), proof.XptOf(t[1]), proof.XptOf(t[2])}
	normal := proof.Xcross(proof.Xsub(tri[1], tri[0]), proof.Xsub(tri[2], tri[0]))
	if d2, inside := exactPointFaceDistance2(x, tri, normal); inside {
		return d2.Cmp(by2) > 0
	}
	for i := range 3 {
		if exactPointSegmentDistance2(x, tri[i], tri[(i+1)%3]).Cmp(by2) <= 0 {
			return false
		}
	}
	return true
}

// segSegDistanceExceeds reports whether the closed segments p and q provably stand farther apart than by. SegSegDist3
// alone is off by the rounding of their coordinates, and by more where they run near parallel.
func segSegDistanceExceeds(p, q [2]r3.Vec, by float64) bool {
	if !(SegSegDist3(p[0], p[1], q[0], q[1]) > by) || !finiteVec(p[0]) || !finiteVec(p[1]) || !finiteVec(q[0]) || !finiteVec(q[1]) {
		return false
	}
	if TriTriDistanceExceeds([3]r3.Vec{p[0], p[1], p[1]}, [3]r3.Vec{q[0], q[1], q[1]}, by) {
		return true
	}
	by2 := proof.FloatRat(by)
	by2.Mul(by2, by2)
	a, b := [2]proof.Xpt{proof.XptOf(p[0]), proof.XptOf(p[1])}, [2]proof.Xpt{proof.XptOf(q[0]), proof.XptOf(q[1])}
	if d2, inside := exactEdgeEdgeDistance2(a[0], proof.Xsub(a[1], a[0]), b[0], proof.Xsub(b[1], b[0])); inside && d2.Cmp(by2) <= 0 {
		return false
	}
	for i := range 2 {
		if exactPointSegmentDistance2(a[i], b[0], b[1]).Cmp(by2) <= 0 || exactPointSegmentDistance2(b[i], a[0], a[1]).Cmp(by2) <= 0 {
			return false
		}
	}
	return true
}

// disjointTriDistance2Above is DisjointTriDistanceAbove against the exact
// squared bound bound2 >= 0. At bound2 zero it proves the closed triangles
// disjoint: an axis gap is then above the bound, and a pair no axis separates
// is refused.
func disjointTriDistance2Above(a, b [3]proof.Xpt, bound2 *big.Rat) bool {
	var ae, be [3]proof.Xpt
	for i := range 3 {
		ae[i] = proof.Xsub(a[(i+1)%3], a[i])
		be[i] = proof.Xsub(b[(i+1)%3], b[i])
	}
	na := proof.Xcross(ae[0], ae[1])
	nb := proof.Xcross(be[0], be[1])
	if proof.XdotSign(na, na) == 0 || proof.XdotSign(nb, nb) == 0 {
		return false
	}
	separated := false
	for _, axis := range [2]proof.Xpt{na, nb} {
		gap, above := exactTriangleAxisGap(a, b, axis, bound2)
		if above {
			return true
		}
		separated = separated || gap
	}
	for i := range 3 {
		for j := range 3 {
			gap, above := exactTriangleAxisGap(a, b, proof.Xcross(ae[i], be[j]), bound2)
			if above {
				return true
			}
			separated = separated || gap
		}
		for _, axis := range [2]proof.Xpt{proof.Xcross(ae[i], na), proof.Xcross(be[i], nb)} {
			gap, above := exactTriangleAxisGap(a, b, axis, bound2)
			if above {
				return true
			}
			separated = separated || gap
		}
	}
	if !separated {
		return false
	}

	for i := range 3 {
		if d2, interior := exactPointFaceDistance2(a[i], b, nb); interior && d2.Cmp(bound2) <= 0 {
			return false
		}
		if d2, interior := exactPointFaceDistance2(b[i], a, na); interior && d2.Cmp(bound2) <= 0 {
			return false
		}
		for j := range 3 {
			if exactPointSegmentDistance2(a[i], b[j], b[(j+1)%3]).Cmp(bound2) <= 0 ||
				exactPointSegmentDistance2(b[i], a[j], a[(j+1)%3]).Cmp(bound2) <= 0 {
				return false
			}
		}
	}
	for i := range 3 {
		for j := range 3 {
			if d2, interior := exactEdgeEdgeDistance2(a[i], ae[i], b[j], be[j]); interior && d2.Cmp(bound2) <= 0 {
				return false
			}
		}
	}
	return true
}

// exactTriangleAxisGap returns whether the projected intervals have a strict
// gap and whether that gap alone proves distance greater than bound.
func exactTriangleAxisGap(a, b [3]proof.Xpt, axis proof.Xpt, bound2 *big.Rat) (bool, bool) {
	norm2 := proof.XdotRat(axis, axis)
	if norm2.Sign() == 0 {
		return false, false
	}
	minA, maxA := proof.XdotRat(axis, a[0]), proof.XdotRat(axis, a[0])
	minB, maxB := proof.XdotRat(axis, b[0]), proof.XdotRat(axis, b[0])
	for i := 1; i < 3; i++ {
		p := proof.XdotRat(axis, a[i])
		if p.Cmp(minA) < 0 {
			minA = p
		}
		if p.Cmp(maxA) > 0 {
			maxA = p
		}
		p = proof.XdotRat(axis, b[i])
		if p.Cmp(minB) < 0 {
			minB = p
		}
		if p.Cmp(maxB) > 0 {
			maxB = p
		}
	}
	gap := new(big.Rat).Sub(minA, maxB)
	if reverse := new(big.Rat).Sub(minB, maxA); reverse.Cmp(gap) > 0 {
		gap = reverse
	}
	if gap.Sign() <= 0 {
		return false, false
	}
	gap2 := new(big.Rat).Mul(gap, gap)
	return true, gap2.Cmp(new(big.Rat).Mul(bound2, norm2)) > 0
}

// exactPointFaceDistance2 returns the squared normal distance only when the
// point's orthogonal projection lies in the closed triangle.
func exactPointFaceDistance2(p proof.Xpt, tri [3]proof.Xpt, normal proof.Xpt) (*big.Rat, bool) {
	u := proof.Xsub(tri[1], tri[0])
	v := proof.Xsub(tri[2], tri[0])
	w := proof.Xsub(p, tri[0])
	uu, uv, vv := proof.XdotRat(u, u), proof.XdotRat(u, v), proof.XdotRat(v, v)
	wu, wv := proof.XdotRat(w, u), proof.XdotRat(w, v)
	det := new(big.Rat).Sub(new(big.Rat).Mul(uu, vv), new(big.Rat).Mul(uv, uv))
	if det.Sign() <= 0 {
		return nil, false
	}
	s := new(big.Rat).Sub(new(big.Rat).Mul(wu, vv), new(big.Rat).Mul(wv, uv))
	t := new(big.Rat).Sub(new(big.Rat).Mul(wv, uu), new(big.Rat).Mul(wu, uv))
	if s.Sign() < 0 || t.Sign() < 0 || new(big.Rat).Add(s, t).Cmp(det) > 0 {
		return nil, false
	}
	wn := proof.XdotRat(w, normal)
	return new(big.Rat).Quo(new(big.Rat).Mul(wn, wn), proof.XdotRat(normal, normal)), true
}

// exactPointSegmentDistance2 covers both endpoints and the open segment.
func exactPointSegmentDistance2(p, a, b proof.Xpt) *big.Rat {
	u := proof.Xsub(b, a)
	w := proof.Xsub(p, a)
	uu, wu := proof.XdotRat(u, u), proof.XdotRat(w, u)
	if uu.Sign() == 0 || wu.Sign() <= 0 {
		return proof.XdotRat(w, w)
	}
	if wu.Cmp(uu) >= 0 {
		v := proof.Xsub(p, b)
		return proof.XdotRat(v, v)
	}
	return new(big.Rat).Sub(proof.XdotRat(w, w),
		new(big.Rat).Quo(new(big.Rat).Mul(wu, wu), uu))
}

// exactEdgeEdgeDistance2 returns the squared distance only when both closest
// points of the supporting lines lie in their closed segments. Endpoint
// cases, including parallel segments, are checked by point-segment distance.
func exactEdgeEdgeDistance2(a proof.Xpt, u proof.Xpt, b proof.Xpt, v proof.Xpt) (*big.Rat, bool) {
	w := proof.Xsub(a, b)
	uu, uv, vv := proof.XdotRat(u, u), proof.XdotRat(u, v), proof.XdotRat(v, v)
	wu, wv := proof.XdotRat(w, u), proof.XdotRat(w, v)
	det := new(big.Rat).Sub(new(big.Rat).Mul(uu, vv), new(big.Rat).Mul(uv, uv))
	if det.Sign() <= 0 {
		return nil, false
	}
	s := new(big.Rat).Sub(new(big.Rat).Mul(uv, wv), new(big.Rat).Mul(vv, wu))
	t := new(big.Rat).Sub(new(big.Rat).Mul(uu, wv), new(big.Rat).Mul(uv, wu))
	if s.Sign() < 0 || s.Cmp(det) > 0 || t.Sign() < 0 || t.Cmp(det) > 0 {
		return nil, false
	}
	s.Quo(s, det)
	t.Quo(t, det)
	d2 := proof.XdotRat(w, w)
	d2.Add(d2, new(big.Rat).Mul(wu, s))
	d2.Sub(d2, new(big.Rat).Mul(wv, t))
	return d2, true
}
