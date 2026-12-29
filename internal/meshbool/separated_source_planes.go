package meshbool

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// sourcePlane is the plane facet i's true piece lies within delta of, as
// SetChargedSlabBounds was given it. ok is false for a facet that has none.
func (bm *BoolMesh) sourcePlane(i int) (frame r3.Frame, delta float64, ok bool) {
	if bm.lazy == nil || bm.lazy.plane == nil {
		return r3.Frame{}, 0, false
	}
	bm.lazy.mu.Lock()
	defer bm.lazy.mu.Unlock()
	frame, delta, ok = bm.lazy.plane(i)
	return frame, delta, ok && delta >= 0 && !math.IsInf(delta, 0)
}

// truePlane is the plane facet i's true piece lies within delta of: its source
// plane, or the plane SourcePlaneOf names, or its own plane when its bound is
// zero, because its true piece then lies in the held facet.
func (bm *BoolMesh) truePlane(i int) (plane slabPlane, delta float64, ok bool) {
	if frame, delta, ok := bm.sourcePlane(i); ok {
		plane, ok := slabPlaneOf(frame)
		return plane, delta, ok
	}
	if bm.SourcePlaneOf != nil {
		if source, ok := bm.SourcePlaneOf(i); ok && source.delta >= 0 && !math.IsInf(source.delta, 0) {
			return source.plane, source.delta, true
		}
	}
	if bm.wholeBound(i) != 0 {
		return slabPlane{}, 0, false
	}
	t := bm.Tris[i]
	plane, ok = slabPlaneThrough(bm.Verts[t[0]], bm.Verts[t[1]], bm.Verts[t[2]])
	return plane, 0, ok
}

// wholeBound is FacetBound[i], or the whole bound of the facet's planar face when
// that is larger: FacetBound alone does not reach the true trim beside a chord.
// SourceBound says it more closely where it is stated.
func (bm *BoolMesh) wholeBound(i int) float64 {
	if bm.SourceBound != nil {
		return bm.SourceBound(i)
	}
	if bm.PlanarFull == nil {
		return bm.FacetBound[i]
	}
	return max(bm.FacetBound[i], bm.PlanarFull[i])
}

// separatedSourcePlanes reports whether the true and the held pieces of facets
// fis of ma and fjs of mb are proven disjoint by the planes they come from,
// however close those planes are.
//
// Let T be the plane of the first facet of fjs. For any facet t of either side
// let S be its own plane (truePlane), its true piece within delta of S and its
// corners within h of S, beta = wholeBound(t) and phi the angle between S and T.
// A true point x of t lies within beta of a point y of t. Along the normal of S
// the two differ by at most h + delta, and across it by at most beta, so their
// distances from T differ by at most
//
//	e(t) = h + delta + beta*sin(phi).
//
// The facets of fjs therefore reach at most the largest e(t) plus corner
// distance from T, held and true. When every corner of every facet t of fis lies
// on one side of T, farther from it than that reach plus e(t), no point of fis
// meets a point of fjs. The distances are compared exactly and every term rounds
// up.
//
// The planes of both sides are tried as T.
func separatedSourcePlanes(budget *proofbound.WorkBudget, ma *BoolMesh, fis []int, mb *BoolMesh, fjs []int) (bool, error) {
	return separatedSourcePlanesBy(budget, ma, fis, mb, fjs, 0)
}

// separatedSourcePlanesBy is separatedSourcePlanes for true points that may lie
// extra farther off than the planes on record say, in any direction and on
// either side together. The gap it asks for is wider by extra.
func separatedSourcePlanesBy(budget *proofbound.WorkBudget, ma *BoolMesh, fis []int, mb *BoolMesh, fjs []int, extra float64) (bool, error) {
	apart, err := separatedByPlane(budget, ma, fis, mb, fjs, extra)
	if err != nil || apart {
		return apart, err
	}
	return separatedByPlane(budget, mb, fjs, ma, fis, extra)
}

// separatedByPlane is separatedSourcePlanesBy with the plane of the first facet
// of fjs as T.
func separatedByPlane(budget *proofbound.WorkBudget, ma *BoolMesh, fis []int, mb *BoolMesh, fjs []int, extra float64) (bool, error) {
	if len(fis) == 0 || len(fjs) == 0 {
		return false, nil
	}
	target, _, ok := mb.truePlane(fjs[0])
	if !ok {
		return false, nil
	}
	reach := 0.0
	for _, j := range fjs {
		if err := budget.Step(); err != nil {
			return false, err
		}
		off, ok := mb.offPlane(j, target)
		if !ok {
			return false, nil
		}
		reach = max(reach, proofbound.AbsSumUpper(target.farthest(mb, j), off))
	}
	side := 0
	for _, i := range fis {
		if err := budget.Step(); err != nil {
			return false, err
		}
		off, ok := ma.offPlane(i, target)
		need := proofbound.AbsSumUpper(reach, off)
		if extra > 0 {
			need = proofbound.AbsSumUpper(need, extra)
		}
		if !ok || proofbound.IsNonFinite(need) {
			return false, nil
		}
		least := proof.DyOfFinite(need)
		least = proof.DyMul(proof.DyMul(least, least), target.nn)
		for _, v := range ma.Tris[i] {
			s := target.along(ma.Verts[v])
			sign := proof.DyCmp(s, proof.DyZero())
			if sign == 0 || side != 0 && sign != side || proof.DyCmp(proof.DyMul(s, s), least) <= 0 {
				return false, nil
			}
			side = sign
		}
	}
	return true, nil
}

// offPlane is separatedSourcePlanes's e(t) for facet i against plane target.
func (bm *BoolMesh) offPlane(i int, target slabPlane) (float64, bool) {
	if bm.wholeBound(i) == 0 {
		return 0, true
	}
	source, delta, ok := bm.truePlane(i)
	if !ok {
		return 0, false
	}
	return proofbound.AbsSumUpper(source.farthest(bm, i), delta, proofbound.ProductUpper(bm.wholeBound(i), source.sine(target))), true
}

// slabPlane is a plane in exact arithmetic: through o, normal to n, with
// nn the squared length of n.
type slabPlane struct {
	o, n proof.DyV3
	nn   proof.Dyadic
}

func slabPlaneOf(frame r3.Frame) (slabPlane, bool) {
	if !finiteVec(frame.Origin()) || !finiteVec(frame.U()) || !finiteVec(frame.V()) {
		return slabPlane{}, false
	}
	return newSlabPlane(proof.DyVec(frame.Origin()), proof.DyVec(frame.U()), proof.DyVec(frame.V()))
}

func slabPlaneThrough(a, b, c r3.Vec) (slabPlane, bool) {
	if !finiteVec(a) || !finiteVec(b) || !finiteVec(c) {
		return slabPlane{}, false
	}
	o := proof.DyVec(a)
	return newSlabPlane(o, proof.DvSub(proof.DyVec(b), o), proof.DvSub(proof.DyVec(c), o))
}

func newSlabPlane(o, u, v proof.DyV3) (slabPlane, bool) {
	p := slabPlane{o: o, n: proof.DvCross(u, v)}
	p.nn = proof.DvDot(p.n, p.n)
	return p, !p.nn.IsZero()
}

// along is the signed distance of v from p times the length of p.n.
func (p slabPlane) along(v r3.Vec) proof.Dyadic {
	return proof.DvDot(p.n, proof.DvSub(proof.DyVec(v), p.o))
}

// farthest is the largest distance of a corner of facet i of bm from p, rounded up.
func (p slabPlane) farthest(bm *BoolMesh, i int) float64 { return p.farthestOf(TriCorners(bm, i)) }

// sine is the sine of the angle between p and q, rounded up.
func (p slabPlane) sine(q slabPlane) float64 {
	cross := proof.DvCross(p.n, q.n)
	return ratioSqrtUp(proof.DvDot(cross, cross), proof.DyMul(p.nn, q.nn))
}

// farthestOf is the largest distance of a corner of t from p, rounded up.
func (p slabPlane) farthestOf(t [3]r3.Vec) float64 {
	far := proof.DyZero()
	for _, v := range t {
		s := p.along(v)
		far = proof.DyMax(far, proof.DyMul(s, s))
	}
	return ratioSqrtUp(far, p.nn)
}

// ratioSqrtUp is the square root of num/den rounded up, for num >= 0 and
// den > 0. It reduces the fraction only where DyRatioSqrtUp declines.
func ratioSqrtUp(num, den proof.Dyadic) float64 {
	if up, ok := proof.DyRatioSqrtUp(num, den); ok {
		return up
	}
	return proofbound.RatSqrtUp(proof.QuoRat(new(big.Rat), num.Rat(), den.Rat()))
}
