package meshbool

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// witnessBounds holds how far each facet's true piece can lie from the held
// facet, for the witness margin (agent-docs/evaluator-design.md §9, "A witness
// clears every facet's own bound"). The proximity gate sets it from the faces
// it reads; the per-facet bounds are filled on the first witness that needs
// them. It belongs to one goroutine, like the mesh's other lazy caches.
type witnessBounds struct {
	faces []faceFacets
	// worst is at least every facet's bound.
	worst float64
	at    []float64
	// around remembers aroundWitness's answers for the facets of this mesh.
	around map[aroundKey]aroundDepth
}

// aroundKey names a facet and the mesh its neighbours were tried against.
type aroundKey struct {
	other *BoolMesh
	facet int
}

// aroundDepth is the largest depth the neighbours of a facet have passed and the
// smallest they have failed. A witness past a depth is one past any smaller, so
// each answers for every depth on its side.
type aroundDepth struct{ passed, failed float64 }

// setWitnessBounds records the faces the proximity gate read for bm.
func (bm *BoolMesh) setWitnessBounds(faces []faceFacets) {
	w := &witnessBounds{faces: faces}
	for _, f := range faces {
		// Written so a NaN delta makes worst NaN, which no comparison passes.
		if !(f.delta <= w.worst) {
			w.worst = f.delta
		}
	}
	bm.witness = w
}

// witnessWorst is a bound no facet of bm exceeds: the largest face bound the
// gate read, or the largest whole facet bound of a mesh no gate has read.
func (bm *BoolMesh) witnessWorst() float64 {
	if bm.witness == nil {
		w := &witnessBounds{}
		for i := range bm.Tris {
			if b := bm.wholeBound(i); !(b <= w.worst) {
				w.worst = b
			}
		}
		bm.witness = w
	}
	return bm.witness.worst
}

// witnessFacetBounds is the bound of every facet: its whole bound, or its
// face's bound when that is smaller, as for a shifted operand, whose facet
// bounds also carry the shift.
func (bm *BoolMesh) witnessFacetBounds() []float64 {
	bm.witnessWorst()
	w := bm.witness
	if w.at == nil {
		w.at = make([]float64, len(bm.Tris))
		for i := range w.at {
			w.at[i] = bm.wholeBound(i)
		}
		for _, f := range w.faces {
			for _, i := range f.facets {
				w.at[i] = min(w.at[i], f.delta)
			}
		}
	}
	return w.at
}

// witnessBoundAt is how far the true piece of facet i can lie from the held
// facet within reach of pf: the facet's bound, or its planar bound where that
// is smaller and the box of reach plus that bound about pf stays clear of the
// chords of its face (localSlackFromContacts reads the same record).
func (bm *BoolMesh) witnessBoundAt(i int, bound float64, pf r3.Vec, reach float64) float64 {
	if bm.PlanarOwn == nil || !(bm.PlanarOwn[i] < bound) {
		return bound
	}
	reach = proofbound.AbsSumUpper(reach, bm.PlanarOwn[i])
	lo := r3.Vec{X: math.Nextafter(pf.X-reach, math.Inf(-1)), Y: math.Nextafter(pf.Y-reach, math.Inf(-1)), Z: math.Nextafter(pf.Z-reach, math.Inf(-1))}
	hi := r3.Vec{X: math.Nextafter(pf.X+reach, math.Inf(1)), Y: math.Nextafter(pf.Y+reach, math.Inf(1)), Z: math.Nextafter(pf.Z+reach, math.Inf(1))}
	if ChordClear(lo, hi, bm.PlanarChords[i], bm.PlanarReach[i]) {
		return bm.PlanarOwn[i]
	}
	return bound
}

// witnessClears reports whether p, a point of facet fi of m with float
// rounding pf, is proven farther from every facet of other than the sum of the
// two facets' bounds. A true point of m then lies on the same side of other's
// true boundary as p does of the held one, whichever face of other comes
// nearest (agent-docs/evaluator-design.md §9). b is a depth p is already proven
// to exceed, which settles the answer when no bound of either mesh passes it.
// step, when not nil, is charged once per box and facet read.
func witnessClears(p proof.Xpt, pf r3.Vec, m *BoolMesh, fi int, other *BoolMesh, b float64, step func() error) (bool, error) {
	if proofbound.AbsSumUpper(m.witnessWorst(), other.witnessWorst()) <= b {
		return true, nil
	}
	mag := max(math.Abs(pf.X), math.Abs(pf.Y), math.Abs(pf.Z), other.depthCoordReach())
	if !(mag <= depthReachLimit) {
		return false, nil
	}
	round, scanErr := PointRoundBound(p, pf), depthErrBound(mag)
	own := m.witnessBoundAt(fi, m.witnessFacetBounds()[fi], pf, round)
	if proofbound.AbsSumUpper(own, other.witnessWorst()) <= b {
		return true, nil
	}
	bounds := other.witnessFacetBounds()
	// beyond reports that a computed distance proves p farther than own plus bound.
	beyond := func(dist, bound float64) bool {
		return depthCertFrom(dist, round, scanErr) > proofbound.AbsSumUpper(own, bound)
	}
	clears := func(i int) bool {
		if beyond(PointBoxDist(pf, other.Boxes[i]), bounds[i]) {
			return true
		}
		dist := depthFacetDistance(pf, TriCorners(other, i), other.depthNormal(i))
		if beyond(dist, bounds[i]) {
			return true
		}
		return beyond(dist, other.witnessBoundAt(i, bounds[i], pf, proofbound.AbsSumUpper(own, round)))
	}
	var walk func(level, j int) (bool, error)
	walk = func(level, j int) (bool, error) {
		if step != nil {
			if err := step(); err != nil {
				return false, err
			}
		}
		if level < 0 {
			return clears(j), nil
		}
		if beyond(PointBoxDist(pf, other.depthLevels[level][j]), other.witnessWorst()) {
			return true, nil
		}
		n := len(other.Tris)
		if level > 0 {
			n = len(other.depthLevels[level-1])
		}
		for k := j * depthFanout; k < min((j+1)*depthFanout, n); k++ {
			if ok, err := walk(level-1, k); err != nil || !ok {
				return false, err
			}
		}
		return true, nil
	}
	if top := len(other.depthLevels) - 1; top >= 0 && other.depthBlocksFit(len(other.Tris)) {
		return walk(top, 0)
	}
	for i := range other.Tris {
		if ok, err := walk(-1, i); err != nil || !ok {
			return false, err
		}
	}
	return true, nil
}

// knowsFaces reports whether bm records which facets share a source face, which
// aroundWitness needs.
func (bm *BoolMesh) knowsFaces() bool { return len(bm.Src) == len(bm.Tris) }

// aroundWitness reports whether a sample point of a facet of m that shares a
// corner with facet fi, on the same source face, is a witness past b in its own
// right. It answers for a point of fi that lies deeper than b strictly inside
// other but too near another face of other to clear that face's bound: the face
// it stands on may go deep enough one facet further on
// (agent-docs/evaluator-design.md §9, "A witness clears every facet's own
// bound"). At most MaxDepthWitnessFacets neighbours are tried, in facet order.
// witness is asked about each sample of facet i. bm must know its faces. step, when not nil, is charged
// once per facet of m.
func (bm *BoolMesh) aroundWitness(ctx context.Context, fi int, other *BoolMesh, b float64,
	witness func(i int) (bool, error), step func() error) (bool, error) {
	bm.witnessWorst()
	key := aroundKey{other: other, facet: fi}
	known, seen := bm.witness.around[key]
	if !seen {
		known = aroundDepth{passed: math.Inf(-1), failed: math.Inf(1)}
	}
	switch {
	case b <= known.passed:
		return true, nil
	case b >= known.failed:
		return false, nil
	}
	found, tried := false, 0
	for i := range bm.Tris {
		if step != nil {
			if err := step(); err != nil {
				return false, err
			}
		}
		if i == fi || bm.Src[i] != bm.Src[fi] || !shareCorner(bm.Tris[i], bm.Tris[fi]) {
			continue
		}
		if tried++; tried > MaxDepthWitnessFacets {
			break
		}
		if err := ctx.Err(); err != nil {
			return false, err
		}
		ok, err := witness(i)
		if err != nil {
			return false, err
		}
		if ok {
			found = true
			break
		}
	}
	if found {
		known.passed = b
	} else {
		known.failed = b
	}
	if bm.witness.around == nil {
		bm.witness.around = map[aroundKey]aroundDepth{}
	}
	bm.witness.around[key] = known
	return found, nil
}

func shareCorner(a, b [3]int) bool {
	for _, v := range a {
		if v == b[0] || v == b[1] || v == b[2] {
			return true
		}
	}
	return false
}
