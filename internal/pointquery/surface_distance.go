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
		if na.leafCount > 0 && nb.leafCount > 0 {
			for sa := na.leafStart; sa < na.leafStart+na.leafCount; sa++ {
				for sb := nb.leafStart; sb < nb.leafStart+nb.leafCount; sb++ {
					lower := boxPairLower(&ta.boxLo[sa], &ta.boxHi[sa], &tb.boxLo[sb], &tb.boxHi[sb])
					if lower > bestUpper {
						continue
					}
					x, y := a.simplices[ta.order[sa]], b.simplices[tb.order[sb]]
					threshold := limit
					if threshold == nil {
						threshold = best.distance
					}
					if surfaceAxisFilter && threshold != nil && x.kind == simplexTriangle && y.kind == simplexTriangle && surfaceAxisSeparated(a.verts, b.verts, x, y, threshold) {
						continue
					}
					pairs++
					if pairs > maxSurfacePairs {
						return pairWitness{}, false, proofbound.WithWorkLimit(fmt.Errorf("%w: mesh surface needs more than %d pair tests", decaderr.ErrUnsupported, maxSurfacePairs), "mesh surface pairs", pairs, maxSurfacePairs)
					}
					w, err := simplexPairNearest(corners(exactA, x), corners(exactB, y), x.kind, y.kind, lower > 0)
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

// surfaceAxisSeparated skips a pair only when exact projections show that its
// distance exceeds the exact threshold. Projection onto a unit axis cannot
// increase distance, and strict comparison retains equal-distance witnesses.
func surfaceAxisSeparated(av, bv []r3.Vec, a, b simplex, threshold *big.Rat) bool {
	va := [3]r3.Vec{av[a.v[0]], av[a.v[1]], av[a.v[2]]}
	vb := [3]r3.Vec{bv[b.v[0]], bv[b.v[1]], bv[b.v[2]]}
	ea := [3]r3.Vec{va[1].Sub(va[0]), va[2].Sub(va[1]), va[0].Sub(va[2])}
	eb := [3]r3.Vec{vb[1].Sub(vb[0]), vb[2].Sub(vb[1]), vb[0].Sub(vb[2])}
	axes := [11]r3.Vec{ea[0].Cross(ea[1]), eb[0].Cross(eb[1])}
	for i := range 3 {
		for j := range 3 {
			axes[2+3*i+j] = ea[i].Cross(eb[j])
		}
	}
	da, db := [3]proof.DyV3{}, [3]proof.DyV3{}
	for i := range 3 {
		da[i] = proof.DyVec(va[i])
		db[i] = proof.DyVec(vb[i])
	}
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
		if gap2.Cmp(new(big.Rat).Mul(threshold, axis2)) > 0 {
			return true
		}
	}
	return false
}
