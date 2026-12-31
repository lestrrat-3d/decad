package pointquery

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// maxSurfacePairs bounds exact simplex-pair evaluations per query.
var maxSurfacePairs uint64 = proofbound.MaxFacetPairTestsPerCall

// surfaceAxisFilter lets tests and benchmarks compare the exact skip filter.
var surfaceAxisFilter = true

// SurfaceDistance returns the boundary distance, including the two displacement bounds.
func SurfaceDistance(ctx context.Context, a, b *Surface) (SurfaceReading, error) {
	if ctx == nil || a == nil || b == nil {
		return SurfaceReading{}, fmt.Errorf("%w: surface distance needs two surfaces and a context", decaderr.ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return SurfaceReading{}, err
	}
	if a == b {
		v := a.smallest
		return SurfaceReading{Distance: zeroLength(), MeshDistance: zeroLength(), A: v, B: v}, nil
	}
	w, _, err := surfacePairSearch(ctx, a, b, nil)
	if err != nil {
		return SurfaceReading{}, err
	}
	charge := new(big.Rat).Add(proof.FloatRat(a.bound), proof.FloatRat(b.bound))
	return surfaceReading(w.distance, w.a, w.b, charge)
}

// SurfaceFartherThan reports whether the triangle sets prove a separation greater than distance.
func SurfaceFartherThan(ctx context.Context, a, b *Surface, distance float64) (bool, error) {
	if ctx == nil || a == nil || b == nil {
		return false, fmt.Errorf("%w: surface threshold needs two surfaces and a context", decaderr.ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return false, err
	}
	if math.IsNaN(distance) || math.IsInf(distance, 0) {
		return false, fmt.Errorf("%w: nonfinite surface distance", decaderr.ErrNotFinite)
	}
	if distance < 0 {
		return false, fmt.Errorf("%w: negative surface distance", decaderr.ErrNegativeMagnitude)
	}
	if a == b {
		return false, nil
	}
	sum := new(big.Rat).Add(proof.FloatRat(distance), proof.FloatRat(a.bound))
	sum.Add(sum, proof.FloatRat(b.bound))
	limit := new(big.Rat).Mul(sum, sum)
	_, farther, err := surfacePairSearch(ctx, a, b, limit)
	return farther, err
}

// surfacePairSearch traverses node pairs with strict pruning so that ties remain visible.
// A non-nil limit requests a threshold proof and stops at the first pair within it.
func surfacePairSearch(ctx context.Context, a, b *Surface, limit *big.Rat) (pairWitness, bool, error) {
	exactA, exactB := newLazyVertices(a.verts), newLazyVertices(b.verts)
	corners := func(exact *lazyVertices, s simplex) [3]ratVec {
		switch s.kind {
		case simplexPoint:
			return [3]ratVec{exact.at(int(s.v[0]))}
		case simplexSegment:
			return [3]ratVec{exact.at(int(s.v[0])), exact.at(int(s.v[1]))}
		default:
			return [3]ratVec{exact.at(int(s.v[0])), exact.at(int(s.v[1])), exact.at(int(s.v[2]))}
		}
	}
	bestUpper := math.Inf(1)
	if limit != nil {
		bestUpper = proofbound.RatFloatUp(limit)
	}
	ta, tb := &a.tree, &b.tree
	heap := make(pairHeap, 0, 64)
	heap.push(pairEntry{lower: boxPairLower(&ta.nodes[0].lo, &ta.nodes[0].hi, &tb.nodes[0].lo, &tb.nodes[0].hi)})
	var best pairWitness
	var ties surfaceTieSkip
	var pairs uint64
	pops := 0
	for len(heap) > 0 {
		top := heap.pop()
		if top.lower > bestUpper {
			break
		}
		pops++
		if pops%256 == 0 {
			if err := ctx.Err(); err != nil {
				return pairWitness{}, false, err
			}
		}
		na, nb := &ta.nodes[top.na], &tb.nodes[top.nb]
		if ties.boxesDominated(&na.lo, &na.hi, &nb.lo, &nb.hi) {
			continue
		}
		if na.leafCount > 0 && nb.leafCount > 0 {
			// A slot box lies inside its leaf's box, so a slot farther than
			// bestUpper from the other leaf's box is farther from each of its
			// slots; bestUpper never grows, so such a row or column stays out.
			var columns [distanceLeafSize]bool
			for k := range nb.leafCount {
				sb := nb.leafStart + k
				columns[k] = boxPairLower(&na.lo, &na.hi, &tb.boxLo[sb], &tb.boxHi[sb]) <= bestUpper
			}
			for sa := na.leafStart; sa < na.leafStart+na.leafCount; sa++ {
				if boxPairLower(&ta.boxLo[sa], &ta.boxHi[sa], &nb.lo, &nb.hi) > bestUpper {
					continue
				}
				for k := range nb.leafCount {
					if !columns[k] {
						continue
					}
					sb := nb.leafStart + k
					lower := boxPairLower(&ta.boxLo[sa], &ta.boxHi[sa], &tb.boxLo[sb], &tb.boxHi[sb])
					if lower > bestUpper || ties.boxesDominated(&ta.boxLo[sa], &ta.boxHi[sa], &tb.boxLo[sb], &tb.boxHi[sb]) {
						continue
					}
					x, y := a.simplices[ta.order[sa]], b.simplices[tb.order[sb]]
					threshold := limit
					if threshold == nil {
						threshold = best.distance
					}
					if surfaceAxisFilter && threshold != nil && x.kind == simplexTriangle && y.kind == simplexTriangle {
						// bestUpper is threshold rounded up: limitUp, or best.distance rounded up.
						c := surfaceAxisCompareUp(a.verts, b.verts, x, y, threshold, bestUpper)
						if c > 0 || c == 0 && limit == nil && ties.cornerNotBefore(&ta.boxLo[sa], &ta.boxHi[sa], &tb.boxLo[sb], &tb.boxHi[sb]) {
							continue
						}
					}
					pairs++
					if pairs > maxSurfacePairs {
						return pairWitness{}, false, proofbound.WithWorkLimit(fmt.Errorf("%w: mesh surface needs more than %d pair tests", decaderr.ErrUnsupported, maxSurfacePairs), "mesh surface pairs", pairs, maxSurfacePairs)
					}
					var w pairWitness
					var err error
					if limit == nil && lower > 0 && x.kind == simplexTriangle && y.kind == simplexTriangle {
						// The boxes are apart, so the triangles share no point. An empty or farther witness proves this
						// pair neither improves on best nor ties it; better rejects both.
						va := [3]r3.Vec{a.verts[x.v[0]], a.verts[x.v[1]], a.verts[x.v[2]]}
						vb := [3]r3.Vec{b.verts[y.v[0]], b.verts[y.v[1]], b.verts[y.v[2]]}
						w, err = trianglePairWithin(&va, &vb, corners(exactA, x), corners(exactB, y), true, bestUpper)
					} else {
						w, err = simplexPairNearest(corners(exactA, x), corners(exactB, y), x.kind, y.kind, lower > 0)
					}
					if err != nil {
						return pairWitness{}, false, err
					}
					if limit != nil {
						if w.distance.Cmp(limit) <= 0 {
							return pairWitness{}, false, nil
						}
						continue
					}
					if w.better(best) {
						best = w
						bestUpper = proofbound.RatFloatUp(w.distance)
						ties.set(best, bestUpper)
					}
				}
			}
			continue
		}
		ca, cb := [2]int32{top.na, -1}, [2]int32{top.nb, -1}
		if na.leafCount == 0 {
			ca = [2]int32{na.left, na.right}
		}
		if nb.leafCount == 0 {
			cb = [2]int32{nb.left, nb.right}
		}
		for _, i := range ca {
			for _, j := range cb {
				if i < 0 || j < 0 {
					continue
				}
				x, y := &ta.nodes[i], &tb.nodes[j]
				if lower := boxPairLower(&x.lo, &x.hi, &y.lo, &y.hi); lower <= bestUpper {
					heap.push(pairEntry{lower: lower, na: i, nb: j})
				}
			}
		}
	}
	if err := ctx.Err(); err != nil {
		return pairWitness{}, false, err
	}
	if limit != nil {
		return pairWitness{}, true, nil
	}
	if best.distance == nil {
		return pairWitness{}, false, fmt.Errorf("%w: no mesh surface pair", decaderr.ErrUnsupported)
	}
	return best, false, nil
}

// surfaceReading publishes the exact mesh distance and its charged interval.
func surfaceReading(d2 *big.Rat, a, b ratVec, charge *big.Rat) (SurfaceReading, error) {
	root, ok := proofbound.IntervalSqrt(proofbound.PointInterval(d2))
	if !ok {
		return SurfaceReading{}, fmt.Errorf("%w: surface distance has no square root", decaderr.ErrUnsupported)
	}
	mesh, ok := RatIntervalMeasurement(root.Lo, root.Hi)
	if !ok {
		return SurfaceReading{}, fmt.Errorf("%w: surface mesh distance is not finite", decaderr.ErrUnsupported)
	}
	lo := new(big.Rat).Sub(root.Lo, charge)
	if lo.Sign() < 0 {
		lo.SetInt64(0)
	}
	hi := new(big.Rat).Add(root.Hi, charge)
	distance, ok := RatIntervalMeasurement(lo, hi)
	if !ok {
		return SurfaceReading{}, fmt.Errorf("%w: surface distance is not finite", decaderr.ErrUnsupported)
	}
	pa, ra, err := roundPoint(a)
	if err != nil {
		return SurfaceReading{}, err
	}
	pb, rb, err := roundPoint(b)
	if err != nil {
		return SurfaceReading{}, err
	}
	return SurfaceReading{Distance: distance, MeshDistance: mesh, A: pa, B: pb, OffSurface: max(ra, rb)}, nil
}

// surfaceAxisCompare compares the triangle pair's exact squared distance with
// the exact threshold through separating axes. It returns 1 when some axis
// proves the distance exceeds the threshold, 0 when some axis proves it is at
// least the threshold and none proves more, and -1 otherwise. Projection onto a
// unit axis cannot increase distance; a 0 only proves a lower bound, so callers
// skip such a pair only when it cannot hold a better tying witness.
func surfaceAxisCompare(av, bv []r3.Vec, a, b simplex, threshold *big.Rat) int {
	return surfaceAxisCompareUp(av, bv, a, b, threshold, proofbound.RatFloatUp(threshold))
}

// surfaceAxisCompareUp is surfaceAxisCompare with thresholdUp, a float no less
// than threshold. A float pass over every axis returns 1 as soon as
// axisFloatSeparates proves one; the exact pass runs only when none does.
// Both passes return 1 exactly when some axis proves the threshold exceeded,
// so the result does not depend on the float pass.
func surfaceAxisCompareUp(av, bv []r3.Vec, a, b simplex, threshold *big.Rat, thresholdUp float64) int {
	va := [3]r3.Vec{av[a.v[0]], av[a.v[1]], av[a.v[2]]}
	vb := [3]r3.Vec{bv[b.v[0]], bv[b.v[1]], bv[b.v[2]]}
	ea := [3]r3.Vec{va[1].Sub(va[0]), va[2].Sub(va[1]), va[0].Sub(va[2])}
	eb := [3]r3.Vec{vb[1].Sub(vb[0]), vb[2].Sub(vb[1]), vb[0].Sub(vb[2])}
	na, nb := ea[0].Cross(ea[1]), eb[0].Cross(eb[1])
	axes := [18]r3.Vec{na, nb}
	for i := range 3 {
		for j := range 3 {
			axes[2+3*i+j] = ea[i].Cross(eb[j])
		}
		// In-plane edge normals separate parallel triangles, whose edge
		// crosses all lie along the shared normal.
		axes[11+i] = na.Cross(ea[i])
		axes[14+i] = nb.Cross(eb[i])
	}
	for _, axis := range axes[:17] {
		if axisFloatSeparates(&va, &vb, axis, thresholdUp) {
			return 1
		}
	}
	// The last axis joins float nearest points of the pair. It is the true
	// nearest direction to rounding, so it separates pairs whose nearest
	// points are vertex to vertex or vertex to edge, which no other axis does.
	axes[17] = witnessAxis(&va, &vb)
	if axisFloatSeparates(&va, &vb, axes[17], thresholdUp) {
		return 1
	}
	da, db := [3]proof.DyV3{}, [3]proof.DyV3{}
	for i := range 3 {
		da[i] = proof.DyVec(va[i])
		db[i] = proof.DyVec(vb[i])
	}
	result := -1
	for _, axis := range axes {
		if !proofbound.FiniteVec(axis) || axis == (r3.Vec{}) {
			continue
		}
		n := proof.DyVec(axis)
		amin, amax := proof.DvDot(n, da[0]), proof.DvDot(n, da[0])
		bmin, bmax := proof.DvDot(n, db[0]), proof.DvDot(n, db[0])
		for i := 1; i < 3; i++ {
			p, q := proof.DvDot(n, da[i]), proof.DvDot(n, db[i])
			amin = proof.DyMin(amin, p)
			amax = proof.DyMax(amax, p)
			bmin = proof.DyMin(bmin, q)
			bmax = proof.DyMax(bmax, q)
		}
		gap := proof.DyMax(proof.DySubScalar(bmin, amax), proof.DySubScalar(amin, bmax))
		if proof.DyCmp(gap, proof.DyZero()) <= 0 {
			continue
		}
		gap2 := proof.DyMul(gap, gap).Rat()
		axis2 := proof.DvDot(n, n).Rat()
		c := gap2.Cmp(new(big.Rat).Mul(threshold, axis2))
		if c > 0 {
			return 1
		}
		if c == 0 {
			result = 0
		}
	}
	return result
}

// axisFloatSeparates reports whether float arithmetic proves that the
// triangles va and vb project onto the axis n, read as an exact vector, with a
// gap g where g² > threshold·(n·n), for any threshold ≤ thresholdUp. False
// proves nothing. With u = 2⁻⁵³ and m the float sum |n_x·v_x| + |n_y·v_y| +
// |n_z·v_z| for a corner v, each float projection is within γ₃·(1+4u)·m of the
// exact one, fused or not, so each float gap is within 9u·M of the exact gap
// for M the largest m; e = M·2⁻⁴⁸ + 2⁻¹⁰⁰⁰ covers that and any underflow in the
// products. lo = gap − e then lies at least 23u·M below the exact gap, and
// lo ≤ 2M, so the exact gap is at least lo·(1 + 11u). That slack covers the
// roundings of lo, lo², n·n and thresholdUp·(n·n), under 6u together. lo² and
// n·n must be at least 2⁻⁹⁰⁰ so that their roundings stay relative. A
// nonfinite projection or gap returns false.
func axisFloatSeparates(va, vb *[3]r3.Vec, n r3.Vec, thresholdUp float64) bool {
	project := func(v r3.Vec) (float64, float64) {
		x, y, z := n.X*v.X, n.Y*v.Y, n.Z*v.Z
		return x + y + z, math.Abs(x) + math.Abs(y) + math.Abs(z)
	}
	amin, m := project(va[0])
	amax := amin
	bmin, mb := project(vb[0])
	bmax := bmin
	m = max(m, mb)
	for i := 1; i < 3; i++ {
		p, mp := project(va[i])
		q, mq := project(vb[i])
		amin, amax = min(amin, p), max(amax, p)
		bmin, bmax = min(bmin, q), max(bmax, q)
		m = max(m, mp, mq)
	}
	e := m*0x1p-48 + 0x1p-1000
	gap := max(bmin-amax, amin-bmax)
	// A fused projection can overflow while its separately rounded |n_i·v_i|
	// stays finite, so every projection and the gap must be finite.
	if !(gap > e) || !floatFinite(amin, amax, bmin, bmax, gap) {
		return false
	}
	if thresholdUp == 0 {
		return true
	}
	lo := gap - e
	lhs := lo * lo
	n2 := n.X*n.X + n.Y*n.Y + n.Z*n.Z
	if !(lhs >= 0x1p-900 && n2 >= 0x1p-900) {
		return false
	}
	return lhs > thresholdUp*n2
}

// floatFinite reports whether every value is finite.
func floatFinite(values ...float64) bool {
	for _, v := range values {
		if !(math.Abs(v) <= math.MaxFloat64) {
			return false
		}
	}
	return true
}

// surfaceTieSkip prunes node and slot pairs that cannot change a distance
// query's witness once a best pair exists (G6). A pair is skipped only when an
// exact lower bound on its squared distance is at least best's and the
// lexicographically smallest corners of its two boxes are not before best's
// witness: every point pair it holds is then farther than best, or ties it with
// a witness that is not lexicographically smaller. Pruning by strict float
// bounds alone keeps every tying pair, which on parallel faces is most of them.
type surfaceTieSkip struct {
	best pairWitness
	// lower is a float no greater than best.distance. down and up round best's
	// six witness coordinates (A then B) down and up, so most comparisons stay
	// in floats; rounded is false until the first corner compare needs them.
	lower    float64
	down, up [6]float64
	rounded  bool
	scratch  big.Rat
}

// set records a new best; upper is best.distance rounded up.
func (s *surfaceTieSkip) set(best pairWitness, upper float64) {
	s.best = best
	// upper is best.distance itself or the next float above it, so the float
	// below upper does not exceed best.distance.
	s.lower = proof.NextDown(upper)
	s.rounded = false
}

// boxesDominated reports whether every point pair drawn from the two boxes is
// at least as far apart as best and none that ties best has a witness
// lexicographically before best's.
func (s *surfaceTieSkip) boxesDominated(alo, ahi, blo, bhi *[3]float64) bool {
	if s.best.distance == nil || boxPairUpper(alo, ahi, blo, bhi) < s.lower {
		return false
	}
	sq, sum := boxGapSquares(alo, ahi, blo, bhi)
	switch sum.Rat().Cmp(s.best.distance) {
	case -1:
		return false
	case 1:
		return true
	}
	return s.tiesNotBefore(alo, ahi, blo, bhi, sq, sum, true)
}

// cornerNotBefore is tiesNotBefore for a pair whose distance is already
// known to be at least best's.
func (s *surfaceTieSkip) cornerNotBefore(alo, ahi, blo, bhi *[3]float64) bool {
	if s.best.distance == nil {
		return false
	}
	sq, sum := boxGapSquares(alo, ahi, blo, bhi)
	return s.tiesNotBefore(alo, ahi, blo, bhi, sq, sum, false)
}

// tiesNotBefore reports whether no point pair drawn from the boxes at
// exactly best's distance has a witness (A, B) lexicographically before
// best's. sq holds the boxes' exact squared gap on each axis and sum their
// total. Such a pair has (A_k − B_k)² ≤ best − (sum − sq_k), since its other two axis
// separations are at least their box gaps. A negative residual means no pair
// ties; otherwise A_k ≥ max(alo_k, blo_k − r_k) and B_k ≥ max(blo_k, alo_k − r_k)
// for r_k at least the residual's square root, and r_k is 0 when the residual is
// 0, as on two flush parallel faces. exact states that sum is best's distance:
// r_k is then the gap on axis k itself, so the facing box face bounds that
// coordinate exactly. A caller that has not compared the two passes false.
// Every coordinate of A and B is at least those corners, so a corner pair not
// before best's witness rules out a smaller witness.
func (s *surfaceTieSkip) tiesNotBefore(alo, ahi, blo, bhi *[3]float64, sq [3]proof.Dyadic, sum proof.Dyadic, exact bool) bool {
	var ca, cb [3]float64
	for k := range 3 {
		if exact {
			switch {
			case ahi[k] < blo[k]:
				ca[k], cb[k] = ahi[k], blo[k]
			case bhi[k] < alo[k]:
				ca[k], cb[k] = alo[k], bhi[k]
			default:
				ca[k], cb[k] = max(alo[k], blo[k]), max(alo[k], blo[k])
			}
			continue
		}
		residual := new(big.Rat).Sub(s.best.distance, proof.DySubScalar(sum, sq[k]).Rat())
		switch residual.Sign() {
		case -1:
			return true
		case 0:
			ca[k], cb[k] = max(alo[k], blo[k]), max(alo[k], blo[k])
		default:
			r := proof.NextUp(math.Sqrt(proofbound.RatFloatUp(residual)))
			ca[k] = max(alo[k], proof.NextDown(blo[k]-r))
			cb[k] = max(blo[k], proof.NextDown(alo[k]-r))
		}
	}
	if !s.rounded {
		for i := range 3 {
			s.down[i], s.up[i] = proofbound.RatFloatDown(s.best.a[i]), proofbound.RatFloatUp(s.best.a[i])
			s.down[3+i], s.up[3+i] = proofbound.RatFloatDown(s.best.b[i]), proofbound.RatFloatUp(s.best.b[i])
		}
		s.rounded = true
	}
	for i := range 6 {
		f, r := ca[i%3], s.best.a[i%3]
		if i >= 3 {
			f, r = cb[i%3], s.best.b[i%3]
		}
		var c int
		switch {
		case f > s.up[i]:
			c = 1
		case f < s.down[i]:
			c = -1
		default:
			c = s.scratch.SetFloat64(f).Cmp(r)
		}
		if c != 0 {
			return c > 0
		}
	}
	return true
}

// boxPairUpper rounds each step of boxPairLower up instead, so it is no less
// than the exact squared box gap.
func boxPairUpper(alo, ahi, blo, bhi *[3]float64) float64 {
	var result float64
	for k := range 3 {
		var gap float64
		switch {
		case ahi[k] < blo[k]:
			gap = proof.NextUp(blo[k] - ahi[k])
		case bhi[k] < alo[k]:
			gap = proof.NextUp(alo[k] - bhi[k])
		default:
			continue
		}
		result = proof.NextUp(result + proof.NextUp(gap*gap))
	}
	return result
}

// boxGapSquares returns the exact squared gap between two boxes with finite
// corners on each axis, and their sum.
func boxGapSquares(alo, ahi, blo, bhi *[3]float64) ([3]proof.Dyadic, proof.Dyadic) {
	var sq [3]proof.Dyadic
	sum := proof.DyZero()
	for k := range 3 {
		var gap proof.Dyadic
		switch {
		case ahi[k] < blo[k]:
			gap = proof.DySubScalar(proof.MustDyOf(blo[k]), proof.MustDyOf(ahi[k]))
		case bhi[k] < alo[k]:
			gap = proof.DySubScalar(proof.MustDyOf(alo[k]), proof.MustDyOf(bhi[k]))
		default:
			continue
		}
		sq[k] = proof.DyMul(gap, gap)
		sum = proof.DyAdd(sum, sq[k])
	}
	return sq, sum
}
