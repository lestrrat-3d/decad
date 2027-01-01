package capblend

import (
	"context"
	"errors"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/capband"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/triangulation"
	"github.com/lestrrat-3d/units"
)

// This builder owns tessellation increment T7 (agent-docs/tessellation-reach-design.md
// §7). Each wall walk is chorded once at one count. The trimmed side wall,
// chamfer band and cap contour reuse that count and its vertex indices, so
// their shared boundary closes without welding or dropping cells.

// TessellateMesh builds and audits the cap-blend mesh node. Its body and mesh
// arguments must not be nil. Loft occupied-volume proof stays with the root
// handle and runs after this common build returns.
func TessellateMesh(ctx context.Context, b *topo.Body, cbp Payload, chord float64, proveVolume bool, mesh *topo.Mesh) ([]LoopMesh, []float64, error) {
	return tessellateMesh(ctx, b, cbp, chord, proveVolume, mesh, nil)
}

// TessellateDisplacedMesh is TessellateMesh for a displaced cap-loop chamfer
// (agent-docs/prism-boolean-design.md Part K §8.7): the same core with the payload's
// LoopDelta reserved from the chord budget and charged into every facet bound,
// area slack and occupied-volume term.
func TessellateDisplacedMesh(ctx context.Context, b *topo.Body, dp DisplacedPayload, chord float64,
	proveVolume bool, mesh *topo.Mesh) ([]LoopMesh, []float64, error) {
	if err := validateLoopDelta(dp.Base, dp.LoopDelta); err != nil {
		return nil, nil, err
	}
	return tessellateMesh(ctx, b, dp.Base, chord, proveVolume, mesh, dp.LoopDelta)
}

// tessellateMesh is the core of TessellateMesh and TessellateDisplacedMesh.
// loopDelta is nil for a plain payload.
func tessellateMesh(ctx context.Context, b *topo.Body, cbp Payload, chord float64, proveVolume bool,
	mesh *topo.Mesh, loopDelta []float64) ([]LoopMesh, []float64, error) {
	if err := ctx.Err(); err != nil {
		return nil, nil, err
	}
	// Every mesh vertex of a displaced loop lands on the RECORDED section, which
	// lies within that loop's displacement of the section it denotes. The largest
	// displacement is reserved from the chord budget before a chord is chosen, as
	// internal/prismtess reserves a prism's SectionDelta (agent-docs/
	// tessellation-design.md §5): both downward nudges are proven margin.
	maxDelta := maxOf(loopDelta)
	if maxDelta > 0 {
		chord = freeform.DownRound(freeform.DownRound(chord - maxDelta))
		if chord <= 0 {
			return nil, nil, fmt.Errorf(`%w: the requested tolerance leaves no chord budget above the body's own section displacement %s; retry with a tolerance greater than %s`,
				decaderr.ErrUnsupported, units.Millimeters(maxDelta), units.Millimeters(maxDelta))
		}
	}
	if b == nil {
		return nil, nil, fmt.Errorf("%w: cap-blend mesh body is nil", decaderr.ErrDegenerate)
	}
	if mesh == nil {
		return nil, nil, fmt.Errorf("%w: cap-blend mesh output is nil", decaderr.ErrDegenerate)
	}
	byRole := map[string]*topo.Face{}
	for _, f := range topobuild.Faces(b) {
		for _, o := range f.Origins {
			byRole[o.Role] = f
		}
	}
	faceOfRole := func(role string) (*topo.Face, error) {
		f, ok := byRole[role]
		if !ok {
			return nil, fmt.Errorf(`%w: the body carries no face for role %q`, decaderr.ErrDegenerate, role)
		}
		return f, nil
	}
	geomOfRole := map[string]capband.Patch{}
	for _, p := range cbp.Patches {
		geomOfRole[p.Role] = p.Geom
	}
	capStart, err := faceOfRole(provenance.RoleCapStart)
	if err != nil {
		return nil, nil, err
	}
	capEnd, err := faceOfRole(provenance.RoleCapEnd)
	if err != nil {
		return nil, nil, err
	}

	work := freeform.NewFreeformWork()
	budget := proofbound.NewWorkBudget(ctx)
	loops := cbp.Loops()
	lms := make([]LoopMesh, len(loops))
	for li, loop := range loops {
		lm, err := countLoop(ctx, budget, cbp, li, loop, chord, nil, work)
		if err != nil {
			return nil, nil, err
		}
		lms[li] = lm
	}
	faces := meshFaces{ofRole: faceOfRole, geom: geomOfRole, capStart: capStart, capEnd: capEnd}

	// Trimmed wall strips (strips.go) are a trial off the caller's work budget:
	// whatever it meets, down to the last audit, the index-paired loops above
	// still hold and have paid for no more than themselves. Their samples wait,
	// since a body of one loop with strips never reads them.
	free := proofbound.WithWork(ctx, nil)
	trial := new(topo.Mesh)
	var out []LoopMesh
	var motion []float64
	strips, stripped := stripLoops(free, cbp, lms, chord)
	if stripped {
		out, motion, err = assembleMesh(free, proofbound.NewWorkBudget(free), cbp, strips, faces, proveVolume, trial, loopDelta)
		// Strips prove no occupied volume, so they replace no mesh that does.
		stripped = err == nil && !trial.SymDiffOK
	}
	if stripped && len(lms) == 1 {
		*mesh = *trial
		return out, motion, nil
	}
	for li := range lms {
		if err := sampleLoop(ctx, budget, cbp, &lms[li], stripped); err != nil {
			return nil, nil, err
		}
	}
	if stripped {
		// A clearance refusal asks for a finer chord, which tightens every face.
		// The strips' ring may clear where the index-paired one does not, and
		// must not keep the other faces from that chord.
		for _, start := range []bool{true, false} {
			if _, err := capRings(ctx, cbp, lms, start); err != nil {
				return nil, nil, err
			}
		}
		*mesh = *trial
		return out, motion, nil
	}
	return assembleMesh(ctx, budget, cbp, lms, faces, proveVolume, mesh, loopDelta)
}

// errStripsWider ends a trial whose figures StripsWithin does not hold to the
// index-paired mesh's. It never leaves this package.
var errStripsWider = errors.New("trimmed wall strips state a wider mesh")

// meshFaces resolves the faces a mesh names and the patches they were built from.
type meshFaces struct {
	ofRole           func(string) (*topo.Face, error)
	geom             map[string]capband.Patch
	capStart, capEnd *topo.Face
}

// assembleMesh builds and audits the mesh of the chorded loops lms.
func assembleMesh(ctx context.Context, budget *proofbound.WorkBudget, cbp Payload, lms []LoopMesh, faces meshFaces,
	proveVolume bool, mesh *topo.Mesh, loopDelta []float64) ([]LoopMesh, []float64, error) {
	pl := cbp.PrismLike(0, 0)
	maxDelta := maxOf(loopDelta)
	ldAt := func(li int) float64 {
		if loopDelta == nil {
			return 0
		}
		return loopDelta[li]
	}
	if proveVolume {
		for li := range lms {
			if err := CapMotion(ctx, budget, cbp, &lms[li]); err != nil {
				return nil, nil, err
			}
		}
	}

	store, motion, err := Vertices(budget, cbp, pl, lms, mesh, proveVolume)
	if err != nil {
		return nil, nil, err
	}
	if _, err := tessellation.StoreMax(store); err != nil {
		return nil, nil, err
	}

	// faceExtra is every displacement a face carries BESIDE its own vertices'
	// store term, which tessellation.ComposeCapBlendBounds adds per face at the end.
	faceExtra := map[*topo.Face]float64{}
	bump := func(f *topo.Face, v float64) {
		if v > faceExtra[f] {
			faceExtra[f] = v
		}
	}

	// Trimmed side walls: the prism's own cells between the loop's two rings.
	// A draft view has none: its band runs the whole sweep, and its one side
	// ring is the near cap's rim (capblend.DraftNearRing).
	if !cbp.Draft {
		for li := range lms {
			lm := &lms[li]
			axial := math.Max(lm.ZLo.Bound, lm.ZHi.Bound)
			height := math.Abs(lm.ZHi.Value - lm.ZLo.Value)
			n := len(lm.Walks)
			for i, w := range lm.Walks {
				if err := budget.Step(); err != nil {
					return nil, nil, err
				}
				face, err := faces.ofRole(fmt.Sprintf("side(%d,%d)", lm.LoopIndex, w.Segs[0]))
				if err != nil {
					return nil, nil, err
				}
				bump(face, proofbound.AbsSumUpper(lm.SideSag[i], axial, ldAt(li)))
				mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack, tessellation.WalkWallSlack(w.SegmentWalk, lm.Count[i], height))
				for k := range lm.Count[i] {
					g0 := lm.SideStart[i] + k
					g1 := lm.SideStart[i] + k + 1
					if k == lm.Count[i]-1 {
						g1 = lm.SideStart[(i+1)%n]
					}
					topobuild.AddTriangle(mesh, [3]int{lm.SideLo[g0], lm.SideLo[g1], lm.SideHi[g1]}, face)
					topobuild.AddTriangle(mesh, [3]int{lm.SideLo[g0], lm.SideHi[g1], lm.SideHi[g0]}, face)
				}
			}
		}
	}

	// Chamfer bands: the patch cells between the side ring at the band's own
	// side level and the cap contour ring at its cap level.
	for li := range lms {
		lm := &lms[li]
		if lm.OnStart {
			if err := EmitBand(budget, mesh, cbp, lm, true, faces.ofRole, faces.geom, bump, nil); err != nil {
				return nil, nil, err
			}
		}
		if lm.OnEnd {
			if err := EmitBand(budget, mesh, cbp, lm, false, faces.ofRole, faces.geom, bump, nil); err != nil {
				return nil, nil, err
			}
		}
	}

	// Cap faces. Each is bounded, per loop, by that loop's contour ring where it
	// is chamfered on this cap and by its original ring where it is not — the
	// mixed profile capblend.Build builds the same two faces from.
	if err := emitCap(ctx, mesh, cbp, lms, true, faces.capStart, bump, maxDelta); err != nil {
		return nil, nil, err
	}
	if err := emitCap(ctx, mesh, cbp, lms, false, faces.capEnd, bump, maxDelta); err != nil {
		return nil, nil, err
	}

	// A reflected placement flips handedness, turning every counter-clockwise
	// winding clockwise; reversing them restores outward orientation.
	if pl.Reflected() {
		for i := range mesh.Triangles {
			mesh.Triangles[i][1], mesh.Triangles[i][2] = mesh.Triangles[i][2], mesh.Triangles[i][1]
		}
	}

	if err := tessellation.RequireClosedMesh(mesh.Triangles); err != nil {
		return nil, nil, fmt.Errorf(`%w: this %s's cells do not close into a watertight boundary`, decaderr.ErrUnsupported, cbp.Noun())
	}
	if err := tessellation.RequireVertexLinks(ctx, len(mesh.Vertices), mesh.Triangles); err != nil {
		return nil, nil, err
	}
	if err := tessellation.RequireCapBlendFacetAreas(mesh.Vertices, mesh.Triangles, cbp.Noun()); err != nil {
		return nil, nil, err
	}
	if tessellation.OrientationSign(mesh.Vertices, mesh.Triangles, pl.Point(0, 0, cbp.Z0)) <= 0 {
		return nil, nil, fmt.Errorf(`%w: this %s's assembled cells do not enclose a positive volume`, decaderr.ErrUnsupported, cbp.Noun())
	}

	faceBounds, err := tessellation.ComposeCapBlendBounds(mesh.Source, mesh.Triangles, faceExtra, store, cbp.Noun())
	if err != nil {
		return nil, nil, err
	}
	for f, bound := range faceBounds {
		topobuild.SetFaceBound(mesh, f, bound)
	}
	storeArea := tessellation.StoreAreaAllow(mesh.Vertices, mesh.Triangles, store)
	if slices.ContainsFunc(lms, func(lm LoopMesh) bool { return lm.HasStrips() }) {
		loops := make([]*LoopMesh, len(lms))
		for li := range lms {
			loops[li] = &lms[li]
		}
		if !StripsWithin(mesh, store, storeArea, 1, loops...) {
			return nil, nil, errStripsWider
		}
	}
	mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack, storeArea)
	if cbp.LoftSource != nil {
		for face, bound := range mesh.FaceBound {
			topobuild.SetFaceBound(mesh, face, proofbound.AbsSumUpper(bound, cbp.LoftSource.Proof.FacetDeparture))
		}
		mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack, cbp.LoftSource.Proof.AreaSlack)
	}
	var tubes []float64
	if proveVolume && maxDelta > 0 {
		// Per displaced loop (never a chamfered one): the tube its recorded
		// boundary can differ from the denoted one by, over the loop's chorded
		// walks. The walls take it through the loop's own wall height, each cap
		// takes it once (§8.7).
		tubes = make([]float64, len(lms))
		for li := range lms {
			ld := ldAt(li)
			if ld <= 0 {
				continue
			}
			lm := &lms[li]
			n := len(lm.Loop.Segments)
			perimeter := proofbound.BoundedScalar{}
			for _, w := range lm.Walks {
				perimeter = proofbound.BoundedAdd(perimeter, proofbound.MeasuredScalar(w.Length, w.LengthBound))
			}
			tube := proofbound.SectionDisplacementArea(ld, n, proofbound.AbsSumUpper(perimeter.Value, perimeter.Bound))
			tubes[li] = tube
			wallHeight := math.Abs(lm.ZHi.Value - lm.ZLo.Value)
			mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack,
				proofbound.ProductUpper(proofbound.SectionDisplacementLength(ld, n), wallHeight), tube, tube)
		}
	}
	if proofbound.IsNonFinite(mesh.AreaSlack) {
		return nil, nil, fmt.Errorf(`%w: this %s mesh states no finite area slack`, decaderr.ErrUnsupported, cbp.Noun())
	}
	if !proveVolume {
		// The level withholds every volume proof (tessellateContext's
		// withholdProofs), so none is built.
		return lms, motion, nil
	}
	if cbp.LoftSource != nil {
		return lms, motion, nil
	}
	refusal, err := OccupiedVolumeAdmission(budget, cbp)
	if err != nil {
		return nil, nil, err
	}
	if refusal != nil {
		// agent-docs/tessellation-reach-design.md §7: this band's cells are not proven
		// to reproduce the exact offset family slice by slice, so the mesh serves
		// export alone and booloperand.RequireVolumeProof/meshbool.OperandSymDiff refuse it
		// with the same reason.
		mesh.SymDiffOK = false
		return lms, motion, nil //nolint:nilerr // refusal is the admission result; err was checked above
	}
	// Occupied volume (agent-docs/tessellation-reach-design.md §7): the ideal
	// polyhedron B1 differs from the body by its chord polygons' circular
	// segments, slice by slice, and the held mesh differs from B1 by its
	// vertices' motion alone, since the two share one triangle index set.
	motionMax, err := tessellation.StoreMax(motion)
	if err != nil {
		return nil, nil, err
	}
	// agent-docs/tessellation-reach-design.md §7.1: a restated arc moves B1's
	// stations onto the restated circle, so every vertex may stand that much
	// farther from its ideal point.
	shift, err := OffRadiusMotion(cbp, lms)
	if err != nil {
		return nil, nil, err
	}
	motionMax = proofbound.AbsSumUpper(motionMax, shift)
	terms := []float64{
		ChordVolume(cbp, lms),
		proofbound.SweptVolumeAllow(motionMax, proofbound.PerturbedAreaUpper(mesh.Vertices, mesh.Triangles, motionMax)),
	}
	// A draft or chamfer band's near-tangent joins (agent-docs/modify-design.md Part D
	// §9.1.1) leave B1's slices short of chord polygons near each such
	// corner, and a restated arc (§7.1) moves the body B1 stands for; a band
	// with neither adds no term, so its sum is unchanged.
	corner, err := NearTangentVolume(budget, cbp, lms)
	if err != nil {
		return nil, nil, err
	}
	if corner > 0 {
		terms = append(terms, corner)
	}
	restated, err := OffRadiusVolume(cbp, lms)
	if err != nil {
		return nil, nil, err
	}
	if restated > 0 {
		terms = append(terms, restated)
	}
	if tubes != nil {
		// The occupied volume between the recorded and the denoted section is
		// the displacement tube over the sweep, each level's axial displacement
		// included in its height (§8.7).
		heightUp := proofbound.AbsSumUpper(proofbound.UpRound(math.Abs(cbp.Z1-cbp.Z0)), cbp.Z0Delta, cbp.Z1Delta)
		for _, tube := range tubes {
			if tube > 0 {
				terms = append(terms, proofbound.ProductUpper(tube, heightUp))
			}
		}
	}
	total, err := tessellation.SymDiff(terms)
	if err != nil {
		return nil, nil, err
	}
	mesh.VolSymDiff = total
	mesh.SymDiffOK = true
	return lms, motion, nil
}

// Vertices writes every loop's mesh vertices. Every sample of a loop
// owns one vertex per level the loop reaches: the side ring at zLo and zHi, and
// the cap contour ring at whichever cap(s) the selection named. store is
// agent-docs/tessellation-reach-design.md §3's deltaStore, one entry per vertex.
//
// motion, built only when proveVolume, is §7's per-vertex displacement from
// the ideal polyhedron B1, a parallel array: the vertex's plane-local
// displacement (the side station's own bound, or the cap station's capMotion),
// the rounding prismrecord.Payload.PointRound measures, and the proven bound on the level
// it stands at, summed outward. The rounding is measured once per vertex and
// read by both arrays.
func Vertices(budget *proofbound.WorkBudget, cbp Payload, pl prismrecord.Payload, lms []LoopMesh, mesh *topo.Mesh, proveVolume bool) ([]float64, []float64, error) {
	var store, motion []float64
	addVertex := func(p sectionrecord.Point2, z, plane float64) (int, float64) {
		held := pl.Point(p.U, p.V, z)
		mesh.Vertices = append(mesh.Vertices, held)
		round := pl.PointRound(p.U, p.V, z, held)
		store = append(store, proofbound.AbsSumUpper(plane, round))
		return len(mesh.Vertices) - 1, round
	}
	startLevel := cbp.CapBandLevel(cbp.Z0, 1)
	endLevel := cbp.CapBandLevel(cbp.Z1, -1)
	for li := range lms {
		lm := &lms[li]
		var sideErr error
		if cbp.Draft {
			lm.SideLo, lm.SideHi, sideErr = DraftNearRing(
				budget, lm.SidePts, lm.SideBound, lm.ZLo, addVertex, &motion, proveVolume)
		} else {
			lm.SideLo, lm.SideHi, sideErr = SideRing(
				budget, lm.SidePts, lm.SideBound, lm.ZLo, lm.ZHi, addVertex, &motion, proveVolume)
		}
		if sideErr != nil {
			return nil, nil, sideErr
		}
		if len(lm.CapPts) == 0 {
			continue
		}
		lm.CapLoV = make([]int, len(lm.CapPts))
		lm.CapHiV = make([]int, len(lm.CapPts))
		for j, p := range lm.CapPts {
			if err := budget.Step(); err != nil {
				return nil, nil, err
			}
			plane := proofbound.WalkEndBoundAllow(lm.CapBound[j])
			var round float64
			if lm.OnStart {
				lm.CapLoV[j], round = addVertex(p, cbp.Z0, plane)
				if proveVolume {
					motion = append(motion, proofbound.AbsSumUpper(lm.CapMotion[j], round, startLevel.Bound))
				}
			}
			if lm.OnEnd {
				lm.CapHiV[j], round = addVertex(p, cbp.Z1, plane)
				if proveVolume {
					motion = append(motion, proofbound.AbsSumUpper(lm.CapMotion[j], round, endLevel.Bound))
				}
			}
		}
	}
	// The seam points of trimmed wall strips, after every ring so that a mesh
	// without them numbers its vertices as before. A loop that holds them has a
	// sharp miter, which proves no occupied volume, so their motion is zero and
	// never read.
	for li := range lms {
		lm := &lms[li]
		add := func(capZ, matSign float64) []int {
			var out []int
			for _, v := range lm.SeamVertices(cbp, capZ, matSign) {
				id, _ := addVertex(v.P, v.Z, v.Bound)
				out = append(out, id)
				if proveVolume {
					motion = append(motion, 0)
				}
			}
			return out
		}
		if lm.OnStart {
			lm.SeamLo = add(cbp.Z0, 1)
		}
		if lm.OnEnd {
			lm.SeamHi = add(cbp.Z1, -1)
		}
	}
	return store, motion, nil
}

// capFace holds one cap's rings: every ring's points and mesh vertices, the
// points of each loop, the largest sagitta and the largest contour displacement.
type capFace struct {
	pts         []sectionrecord.Point2
	vtx         []int
	loopIdx     [][]int
	trim, delta float64
}

// capRings gathers the ring that bounds one cap face per loop:
// the offset contour ring where that loop is chamfered on this cap, and the
// original ring where it is not. The rings must clear one another by more than
// their own sagitta tubes, or a cap at this tolerance cannot prove it represents
// the region's topology and refuses rather than return a pinched mesh.
func capRings(ctx context.Context, cbp Payload, lms []LoopMesh, start bool) (capFace, error) {
	var pts []sectionrecord.Point2
	var vtx []int
	var loopIdx [][]int
	var sag []float64
	trim, delta := 0.0, 0.0
	for li := range lms {
		lm := &lms[li]
		chamfered := lm.OnStart
		if !start {
			chamfered = lm.OnEnd
		}
		ringPts, ringV := lm.SidePts, lm.SideLo
		ringSag := tessellation.CapBlendRingSagitta(lm.Proof(), false)
		if !start {
			ringV = lm.SideHi
		}
		if chamfered {
			ringPts, ringV = lm.CapPts, lm.CapLoV
			if !start {
				ringV = lm.CapHiV
			}
			ringSag = tessellation.CapBlendRingSagitta(lm.Proof(), true)
			d, ok := cbp.BandDelta[BandKey{Loop: lm.LoopIndex, Start: start}]
			if !ok {
				return capFace{}, fmt.Errorf(`%w: the payload states no contour displacement for the chamfer band on loop %d`, decaderr.ErrDegenerate, lm.LoopIndex)
			}
			delta = math.Max(delta, d)
			if cbp.Fillet {
				ringPts, ringV = tessellation.CompactCapBlendRing(ringPts, ringV)
			}
		}
		base := len(pts)
		pts = append(pts, ringPts...)
		vtx = append(vtx, ringV...)
		idx := make([]int, len(ringPts))
		for k := range ringPts {
			idx[k] = base + k
		}
		loopIdx = append(loopIdx, idx)
		sag = append(sag, ringSag)
		trim = math.Max(trim, ringSag)
	}
	if err := tessellation.RequireLoopClearance(ctx, pts, loopIdx, sag); err != nil {
		return capFace{}, err
	}
	return capFace{pts: pts, vtx: vtx, loopIdx: loopIdx, trim: trim, delta: delta}, nil
}

// emitCap triangulates one cap face over its rings (capRings).
func emitCap(ctx context.Context, m *topo.Mesh, cbp Payload, lms []LoopMesh, start bool, face *topo.Face,
	bump func(*topo.Face, float64), displaced float64) error {
	rings, err := capRings(ctx, cbp, lms, start)
	if err != nil {
		return err
	}
	// This cap's own chord-versus-curve deficit: the planar area between each
	// bounding ring and the curve it chords, one term per loop, the same charge
	// tessellation.WalkAreaSlack makes per cap for a prism.
	for li := range lms {
		lm := &lms[li]
		chamfered := lm.OnStart
		if !start {
			chamfered = lm.OnEnd
		}
		m.AreaSlack = proofbound.AbsSumUpper(m.AreaSlack,
			tessellation.CapBlendRingSegmentArea(lm.Proof(), chamfered, cbp.LoopOffset(lm.LoopIndex)))
	}
	tris, err := triangulation.Triangulate(ctx, rings.pts, rings.loopIdx)
	if err != nil {
		return err
	}
	vtx := rings.vtx
	for _, tri := range tris {
		if start {
			topobuild.AddTriangle(m, [3]int{vtx[tri[0]], vtx[tri[2]], vtx[tri[1]]}, face)
			continue
		}
		topobuild.AddTriangle(m, [3]int{vtx[tri[0]], vtx[tri[1]], vtx[tri[2]]}, face)
	}
	axial := cbp.Z0Delta
	if !start {
		axial = cbp.Z1Delta
	}
	bump(face, proofbound.AbsSumUpper(rings.trim, rings.delta, axial, displaced))
	return nil
}
