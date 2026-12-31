package facetproof

import (
	"context"
	"fmt"
	"math"
	"sync"
	"unsafe"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// PlacedMesh carries the held geometry and bounds after a faceted placement.
type PlacedMesh struct {
	Verts       []r3.Vec
	Tris        [][3]int
	VertexBound []float64
	MeshBound   float64
	VolSymDiff  float64
	AreaSlack   float64
	// Grown is the most the placement raised one vertex's bound, measured before a
	// Rebuild renumbers the vertices, plus the lift of the Rebuild's splits.
	Grown float64
	// PointRound bounds how far the placement's float image of a point that is no vertex lies from the image the placed
	// mesh denotes. It is zero where the image is exact.
	PointRound func(r3.Vec) float64
	// Held checks that the rounding folded no facet through another, and that a
	// Rebuild dropped none that the kept ones leave uncovered. It is nil when
	// every vertex is its exact image. The placement leaves it unrun.
	Held *topo.HeldCheck
	// moved and axes are what Held scans, kept so Rebuild can restate it.
	// allow is each vertex's rounding allowance, zero for an exact image. exact
	// is the image each vertex was rounded from, dropped by a rebuild. A placement
	// that keeps no images sets exactOf, which builds the one a rebuild reads.
	moved   []bool
	exact   []proof.Xpt
	exactOf func(int) proof.Xpt
	allow   []float64
	axes    [3]r3.Vec
	// symFactor, symSwept and symSplit are what SymDiffOf reads.
	symFactor, symSwept, symSplit float64
}

// SymDiffOf is the image's volume error where the source's is volSymDiff. VolSymDiff is that of the source's own.
func (p *PlacedMesh) SymDiffOf(volSymDiff float64) float64 {
	out := proofbound.AbsSumUpper(proofbound.ProductUpper(p.symFactor, volSymDiff), p.symSwept)
	if p.symSplit > 0 {
		out = proofbound.AbsSumUpper(out, p.symSplit)
	}
	return out
}

// Rebuild gives every facet a plane again where rounding took it away
// (meshbool.RebuildRounded), since such a facet refuses every later Boolean.
// It also welds edges too short to survive the rounding.
// src is the source group of each facet. It returns the facets' groups after
// the rebuild and whether anything changed. A rebuild replaces Verts, Tris and
// VertexBound and restates Held over them. A weld stays inside the rounding
// allowance AreaSlack and VolSymDiff already charge, unless it dropped a spike
// or fin whole, which Held checks for. A split of a nearly flat facet moves the
// held surface past that allowance, so both bounds take the split's charge.
func (p *PlacedMesh) Rebuild(ctx context.Context, src []int) ([]int, bool, error) {
	return p.rebuild(src, func(m meshbool.RoundedMesh) (meshbool.RoundedMesh, bool, error) {
		return meshbool.RebuildRounded(ctx, m)
	}, func() error { return nil })
}

// RebuildWithin is Rebuild that also charges budget one step for each facet and
// vertex it reads.
func (p *PlacedMesh) RebuildWithin(ctx context.Context, budget *proofbound.WorkBudget, src []int) ([]int, bool, error) {
	return p.rebuild(src, func(m meshbool.RoundedMesh) (meshbool.RoundedMesh, bool, error) {
		return meshbool.RebuildRoundedWithin(ctx, budget, m)
	}, budget.Step)
}

func (p *PlacedMesh) rebuild(src []int, round func(meshbool.RoundedMesh) (meshbool.RoundedMesh, bool, error),
	step func() error) ([]int, bool, error) {
	if p.Held == nil {
		return src, false, nil
	}
	m, changed, err := round(meshbool.RoundedMesh{
		Verts: p.Verts, Tris: p.Tris, Src: src, VertexBound: p.VertexBound, Moved: p.moved, Allow: p.allow, Exact: p.exact, ExactOf: p.exactOf})
	if err != nil || !changed {
		return src, false, err
	}
	meshBound := 0.0
	for _, tri := range m.Tris {
		if err := step(); err != nil {
			return src, false, err
		}
		meshBound = max(meshBound, m.VertexBound[tri[0]], m.VertexBound[tri[1]], m.VertexBound[tri[2]])
	}
	p.Verts, p.Tris, p.VertexBound, p.moved, p.allow = m.Verts, m.Tris, m.VertexBound, m.Moved, m.Allow
	p.exact, p.exactOf = nil, nil
	p.MeshBound = meshBound
	p.Grown = proofbound.AbsSumUpper(p.Grown, m.SplitLift)
	if m.SplitArea > 0 {
		p.AreaSlack = proofbound.AbsSumUpper(p.AreaSlack, m.SplitArea)
	}
	if m.SplitVolume > 0 {
		p.VolSymDiff = proofbound.AbsSumUpper(p.VolSymDiff, m.SplitVolume)
		p.symSplit = m.SplitVolume
	}
	if proofbound.IsNonFinite(p.MeshBound) || proofbound.IsNonFinite(p.AreaSlack) ||
		proofbound.IsNonFinite(p.VolSymDiff) {
		return src, false, fmt.Errorf("%w: the rebuilt placement has no finite proof", decaderr.ErrUnsupported)
	}
	// Every weld and every split marks the vertex it leaves as moved.
	p.Held = newHeldScan(p.Verts, p.Tris, p.moved, p.axes, p.VertexBound, m.Dropped)
	return m.Src, true, nil
}

// pointRound is PlacedMesh.PointRound for a placement by delta, whose denoted map lies within gap of it where gap is
// not nil.
func pointRound(delta r3.Transform, gap *denotingGap) func(r3.Vec) float64 {
	basis, tr := delta.Basis(), delta.Translation()
	maxTrans := math.Max(math.Abs(tr.X), math.Max(math.Abs(tr.Y), math.Abs(tr.Z)))
	return func(v r3.Vec) float64 {
		image := delta.Apply(v)
		if !proofbound.AllFinite([]r3.Vec{v, image, basis.EX, basis.EY, basis.EZ, tr}) {
			return math.Inf(1)
		}
		maxAbs := math.Max(math.Abs(v.X), math.Max(math.Abs(v.Y), math.Abs(v.Z)))
		round := 0.0
		if !proof.XptDenotes(proof.ExactAffineImage(basis.EX, basis.EY, basis.EZ, tr, v), image) {
			round = proofbound.RigidRoundAllow(maxAbs, maxTrans)
		}
		if gap != nil {
			round = proofbound.AbsSumUpper(round, proofbound.ProductUpper(gap.linear, maxAbs), gap.translation)
		}
		return round
	}
}

// placeParallelMin is the vertex count from which PlaceMesh computes its exact
// images on several goroutines.
const placeParallelMin = 1024

// PlaceMesh rounds each exact affine image to its nearest float, records the
// check that the held facets stay embedded, and charges the stored basis's
// exact stretch and determinant before each vertex's own rounding.
// Large meshes compute the vertex images on several goroutines; the budget
// steps and the first non-representable vertex are read in vertex order on the
// calling goroutine.
func PlaceMesh(ctx context.Context, budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int,
	vertexBound []float64, volSymDiff, areaSlack, stretch, volumeCharge float64,
	delta r3.Transform) (PlacedMesh, error) {
	return placeMesh(ctx, budget, verts, tris, vertexBound, volSymDiff, areaSlack, stretch, volumeCharge, delta,
		orderedwork.EachWorkers(len(verts), placeParallelMin))
}

func placeMesh(ctx context.Context, budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int,
	vertexBound []float64, volSymDiff, areaSlack, stretch, volumeCharge float64,
	delta r3.Transform, workers int) (PlacedMesh, error) {
	return placeMeshGap(ctx, budget, verts, tris, vertexBound, volSymDiff, areaSlack, stretch, volumeCharge,
		delta, workers, nil)
}

// PlaceMeshReplay uses serial placement and the shared counter for every proof phase.
func PlaceMeshReplay(ctx context.Context, budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int,
	vertexBound []float64, volSymDiff, areaSlack, stretch, volumeCharge float64, delta r3.Transform) (PlacedMesh, error) {
	if budget == nil {
		return PlacedMesh{}, fmt.Errorf("%w: bounded placement requires a budget", decaderr.ErrUnsupported)
	}
	return placeMeshGapBudget(ctx, budget, verts, tris, vertexBound, volSymDiff, areaSlack, stretch, volumeCharge, delta, 1, nil, true)
}

// PlaceMeshDenoting places verts by d exactly as PlaceMesh does, for a source
// that the result denotes under an exactly orthogonal map Q with translation
// t, where linearGap bounds the entrywise absolute sum of Q - D and
// translationGap bounds the entrywise absolute sum of t - tD (D, tD being d's
// basis and translation read exactly). Q keeps length, area and volume, so the
// stretch and determinant charges are zero. Each vertex instead pays
// linearGap * max|v_j| + translationGap, because a true point within beta of
// the held source vertex v lies within |p - v| + |(Q - D)v| + |t - tD| of D v
// + tD before the vertex's own rounding.
//
// linearGap and translationGap must be finite and non-negative.
func PlaceMeshDenoting(ctx context.Context, budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int,
	vertexBound []float64, volSymDiff, areaSlack float64, d r3.Transform,
	linearGap, translationGap float64) (PlacedMesh, error) {
	if proofbound.IsNonFinite(linearGap) || proofbound.IsNonFinite(translationGap) ||
		linearGap < 0 || translationGap < 0 {
		return PlacedMesh{}, fmt.Errorf("%w: placement gap is not a finite bound", decaderr.ErrUnsupported)
	}
	return placeMeshGap(ctx, budget, verts, tris, vertexBound, volSymDiff, areaSlack, 0, 0, d,
		orderedwork.EachWorkers(len(verts), placeParallelMin), &denotingGap{linear: linearGap, translation: translationGap})
}

// denotingGap is the distance between the float placement and the exactly
// orthogonal map the placed mesh denotes.
type denotingGap struct {
	linear, translation float64
}

func placeMeshGap(ctx context.Context, budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int,
	vertexBound []float64, volSymDiff, areaSlack, stretch, volumeCharge float64,
	delta r3.Transform, workers int, gap *denotingGap) (PlacedMesh, error) {
	return placeMeshGapBudget(ctx, budget, verts, tris, vertexBound, volSymDiff, areaSlack, stretch, volumeCharge, delta, workers, gap, false)
}

func placeMeshGapBudget(ctx context.Context, budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int,
	vertexBound []float64, volSymDiff, areaSlack, stretch, volumeCharge float64,
	delta r3.Transform, workers int, gap *denotingGap, replay bool) (PlacedMesh, error) {
	if proofbound.IsNonFinite(volSymDiff) || proofbound.IsNonFinite(areaSlack) ||
		proofbound.IsNonFinite(stretch) || proofbound.IsNonFinite(volumeCharge) ||
		volSymDiff < 0 || areaSlack < 0 || stretch < 0 || volumeCharge < 0 ||
		len(verts) != len(vertexBound) {
		return PlacedMesh{}, fmt.Errorf("%w: placement has no finite source proof", decaderr.ErrUnsupported)
	}
	if replay {
		if len(verts) > 65536 || len(tris) > 65536 {
			return PlacedMesh{}, fmt.Errorf("%w: bounded placement facet cap exceeded", decaderr.ErrUnsupported)
		}
		if err := budget.Reserve(12*uint64(len(verts)) + 8*uint64(len(tris)) + 10); err != nil {
			return PlacedMesh{}, err
		}
		if _, err := budget.StepN(8*uint64(len(verts)) + 6*uint64(len(tris))); err != nil {
			return PlacedMesh{}, err
		}
	}
	if replay {
		for _, size := range []uint64{uint64(unsafe.Sizeof(r3.Vec{})), uint64(unsafe.Sizeof(float64(0))), uint64(unsafe.Sizeof(float64(0))), uint64(unsafe.Sizeof(proof.Xpt{})), uint64(unsafe.Sizeof(false)), uint64(unsafe.Sizeof(float64(0)))} {
			if err := budget.ReserveBytesMul(uint64(len(verts)), size); err != nil {
				return PlacedMesh{}, err
			}
		}
	}
	next := PlacedMesh{Verts: make([]r3.Vec, len(verts)), Tris: tris}
	tr := delta.Translation()
	maxTrans := math.Max(math.Abs(tr.X), math.Max(math.Abs(tr.Y), math.Abs(tr.Z)))
	vertexAllow := make([]float64, len(verts))
	extra := make([]float64, len(verts))
	// Only a bounded replay keeps the exact images; its meter charges them.
	var exact []proof.Xpt
	if replay {
		exact = make([]proof.Xpt, len(verts))
	}
	// denotes[i] records that the placed vertex is its exact image. The
	// recorded check scans the facets around every other vertex.
	denotes := make([]bool, len(verts))
	basis := delta.Basis()
	next.PointRound = pointRound(delta, gap)
	// An image panics on a non-finite coordinate, so such a placement takes
	// the vertex-order path.
	if workers >= 2 && (!proofbound.AllFinite(verts) ||
		!proofbound.AllFinite([]r3.Vec{basis.EX, basis.EY, basis.EZ, tr})) {
		workers = 1
	}
	place := func(i int) error {
		v := verts[i]
		maxAbs := math.Max(math.Abs(v.X), math.Max(math.Abs(v.Y), math.Abs(v.Z)))
		vertexAllow[i] = proofbound.RigidRoundAllow(maxAbs, maxTrans)
		if gap != nil {
			extra[i] = proofbound.AbsSumUpper(proofbound.ProductUpper(gap.linear, maxAbs), gap.translation)
		}
		var image proof.DyV3
		if replay {
			var err error
			exact[i], err = proof.ReplayExactAffineImage(ctx, basis.EX, basis.EY, basis.EZ, tr, v, replayExactMeter{budget})
			if err != nil {
				return err
			}
			next.Verts[i], err = proof.ReplayXptVec(ctx, exact[i], replayExactMeter{budget})
			if err != nil {
				return err
			}
		} else {
			image = proof.DyAffineImage(basis.EX, basis.EY, basis.EZ, tr, v)
			next.Verts[i] = image.Vec()
		}
		// An image that is itself a float, as a whole-number translation of whole-number coordinates is, has no
		// rounding to allow for: the placed vertex is the exact image.
		if proofbound.FiniteVec(next.Verts[i]) {
			same := false
			if replay {
				var err error
				same, err = proof.ReplayXptDenotes(ctx, exact[i], next.Verts[i], replayExactMeter{budget})
				if err != nil {
					return err
				}
			} else {
				same = image.Denotes(next.Verts[i])
			}
			if same {
				vertexAllow[i] = 0
				denotes[i] = true
			}
		}
		return nil
	}
	if workers >= 2 {
		if _, err := orderedwork.Each(len(verts), workers, 512, budget.Err, place); err != nil {
			return PlacedMesh{}, err
		}
	}
	for i := range verts {
		if err := budget.Step(); err != nil {
			return PlacedMesh{}, err
		}
		if workers < 2 {
			if err := place(i); err != nil {
				return PlacedMesh{}, err
			}
		}
		if !proofbound.FiniteVec(next.Verts[i]) {
			return PlacedMesh{}, fmt.Errorf("%w: a placed vertex is not representable", decaderr.ErrUnsupported)
		}
	}
	if err := budget.Err(); err != nil {
		return PlacedMesh{}, err
	}
	if delta.IsReflection() {
		if replay {
			if err := budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof([3]int{}))); err != nil {
				return PlacedMesh{}, err
			}
		}
		next.Tris = make([][3]int, len(tris))
		for i, t := range tris {
			if err := budget.Step(); err != nil {
				return PlacedMesh{}, err
			}
			next.Tris[i] = [3]int{t[0], t[2], t[1]}
		}
	}
	// The source area reads only verts and tris, which nothing writes during
	// the call, so it runs beside the embedding check and gives the same float
	// sum in the same facet order as a serial call would.
	var heldArea float64
	var areaDone sync.WaitGroup
	if replay {
		heldArea = MeshAreaUpper(verts, tris)
	} else {
		areaDone.Go(func() { heldArea = MeshAreaUpper(verts, tris) })
	}
	var err error
	moved := make([]bool, len(denotes))
	for i, same := range denotes {
		moved[i] = !same
	}
	next.moved, next.allow, next.exact, next.axes = moved, vertexAllow, exact, [3]r3.Vec{basis.EX, basis.EY, basis.EZ}
	if !replay {
		next.exactOf = func(i int) proof.Xpt {
			return proof.ExactAffineImage(basis.EX, basis.EY, basis.EZ, tr, verts[i])
		}
	}
	next.Held = heldScan(next.Verts, next.Tris, next.moved, next.axes, nil, meshbool.DroppedFacets{})
	allow := 0.0
	next.VertexBound = make([]float64, len(vertexBound))
	lengthStretch := proofbound.AbsSumUpper(1, stretch)
	for i, beta := range vertexBound {
		a := vertexAllow[i]
		if gap != nil {
			a = proofbound.AbsSumUpper(a, extra[i])
		}
		allow = math.Max(allow, a)
		next.VertexBound[i] = proofbound.AbsSumUpper(proofbound.ProductUpper(lengthStretch, beta), a)
		next.Grown = max(next.Grown, next.VertexBound[i]-beta)
	}
	next.MeshBound = FacetBoundMax(next.Tris, next.VertexBound)
	var areaUpper float64
	var allows []float64
	if replay {
		areaUpper, allows, err = proofbound.PerturbedAreaUpperAllowsReplay(ctx, budget, next.Verts, next.Tris, allow)
	} else {
		areaUpper, allows, err = proofbound.PerturbedAreaUpperAllowsContext(ctx, next.Verts, next.Tris, allow)
	}
	areaDone.Wait()
	if err != nil {
		return PlacedMesh{}, err
	}
	next.symFactor, next.symSwept = proofbound.AbsSumUpper(1, volumeCharge), proofbound.SweptVolumeAllow(allow, areaUpper)
	next.VolSymDiff = next.SymDiffOf(volSymDiff)
	areaRound := 0.0
	for i := range next.Tris {
		if err := budget.Step(); err != nil {
			return PlacedMesh{}, err
		}
		areaRound = proofbound.AbsSumUpper(areaRound, allows[i])
	}
	// True and held tangent planes can gain opposite area changes under the
	// same nearly orthonormal map. Charge each against its own area: if their
	// old difference is E and held area is H, the new difference is at most
	// (1+e)E + 2eH before held-coordinate rounding.
	next.AreaSlack = proofbound.AbsSumUpper(areaSlack,
		proofbound.ProductUpper(stretch, areaSlack),
		proofbound.ProductUpper(2, proofbound.ProductUpper(stretch, heldArea)), areaRound)
	if proofbound.IsNonFinite(next.MeshBound) || proofbound.IsNonFinite(next.VolSymDiff) ||
		proofbound.IsNonFinite(next.AreaSlack) {
		return PlacedMesh{}, fmt.Errorf("%w: placement has no finite image proof", decaderr.ErrUnsupported)
	}
	return next, nil
}

// FacetBoundMax is the largest held facet bound over the mesh.
func FacetBoundMax(tris [][3]int, beta []float64) float64 {
	out := 0.0
	for _, t := range tris {
		out = max(out, beta[t[0]], beta[t[1]], beta[t[2]])
	}
	return out
}
