// Package prismtess assembles a prism payload's chorded mesh over topology nodes.
package prismtess

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"
	"unsafe"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stationbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/triangulation"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Build chords one prism payload into a transient mesh node. ctx and b must
// be non-nil; b must carry the live faces built from pp. The caller births
// the returned node in one root Mesh.
func Build(ctx context.Context, b *topo.Body, pp prismrecord.Payload,
	wallRole func(loop, seg int) string, chord float64, verifyAll bool,
	countFloor func(loop, seg int) int, freeformTarget float64) (*topo.Mesh, error) {
	return BuildLimited(ctx, b, pp, wallRole, chord, nil, verifyAll, countFloor, freeformTarget)
}

// BuildLimited is Build with the loops limits names chorded at a finer tolerance.
func BuildLimited(ctx context.Context, b *topo.Body, pp prismrecord.Payload,
	wallRole func(loop, seg int) string, chord float64, limits tessellation.LoopLimits, verifyAll bool,
	countFloor func(loop, seg int) int, freeformTarget float64) (*topo.Mesh, error) {
	return build(ctx, b, pp, wallRole, chord, limits, verifyAll, countFloor, freeformTarget, nil, nil)
}

// BuildRectangleReplay builds a recorded rectangular solid under one replay budget.
func BuildRectangleReplay(ctx context.Context, b *topo.Body, pp prismrecord.Payload,
	chord float64, budget *proofbound.ReplayBudget) (*topo.Mesh, error) {
	if budget == nil {
		return nil, fmt.Errorf("%w: bounded prism requires a budget", decaderr.ErrUnsupported)
	}
	return build(ctx, b, pp, nil, chord, nil, true, nil, 0, budget, nil)
}

func build(ctx context.Context, b *topo.Body, pp prismrecord.Payload,
	wallRole func(loop, seg int) string, chord float64, limits tessellation.LoopLimits, verifyAll bool,
	countFloor func(loop, seg int) int, freeformTarget float64, replay *proofbound.ReplayBudget, obs *Observation) (*topo.Mesh, error) {
	if replay != nil {
		if err := rectanglePlanReplay(ctx, pp, verifyAll, countFloor, freeformTarget, replay); err != nil {
			return nil, err
		}
	}
	// sheet is agent-docs/surface-design.md §4.1's own flag, read once: a surface
	// result omits both caps from its wall build (internal/prismrecord/build.go), and every
	// arm below that would otherwise touch a cap face, a cap triangulation or
	// a cap's own area/volume term reads it to skip that half of the work
	// rather than fault a role the build never minted.
	sheet := pp.SurfaceResult

	// Every mesh vertex lands on the RECORDED section, which a payload carrying a
	// section displacement holds only within that displacement of the section its
	// construction DENOTES (agent-docs/prism-boolean-design.md §7). The displacement is
	// therefore part of the mesh's deviation before a single chord is chosen, so
	// agent-docs/tessellation-design.md §5 RESERVES it from the chord budget here, and a
	// tolerance that cannot pay for it refuses, the same shape as
	// facetedrecord.Restate's refusal of a tolerance below a held mesh bound. The
	// reservation keeps chording plus this displacement within tol; it covers no
	// other term, so the per-end axial displacement added at the end of the build
	// can still lift the complete Bound above tol, which §1's Tolerance row
	// allows. Both downward nudges are proven margin:
	// the subtraction's own rounding is at most half an ulp, which the first
	// covers, and the second pays for the upward-rounded sum this bound is
	// published through at the end of the build. Every payload a caller draws
	// carries a zero displacement and chords against the requested tolerance
	// unchanged.
	budget := chord
	if pp.SectionDelta > 0 {
		budget = freeform.DownRound(freeform.DownRound(chord - pp.SectionDelta))
		if budget <= 0 {
			requested := units.Millimeters(chord)
			displacement := units.Millimeters(pp.SectionDelta)
			return nil, fmt.Errorf(`%w: requested tolerance %s leaves no chord budget above the body's own section displacement %s; retry with a tolerance greater than %s`, decaderr.ErrUnsupported, requested, displacement, displacement)
		}
	}

	// Facets remember their source face (agent-docs/evaluator-design.md §9); the
	// provenance roles are how the payload's walks name the faces evalPrism
	// built from them.
	var byRole map[string]*topo.Face
	var replayRoles *topobuild.ReplayRoles
	if replay != nil {
		var err error
		replayRoles, err = rectangleRolesReplay(ctx, b, replay)
		if err != nil {
			return nil, err
		}
	} else {
		byRole = map[string]*topo.Face{}
		for _, f := range topobuild.Faces(b) {
			for _, o := range f.Origins {
				byRole[o.Role] = f
			}
		}
	}
	faceOfRole := func(role string) (*topo.Face, error) {
		f, ok := byRole[role]
		if replayRoles != nil {
			var err error
			f, ok, err = replayRoles.Lookup(ctx, role)
			if err != nil {
				return nil, err
			}
		}
		if !ok {
			return nil, fmt.Errorf(`%w: the body carries no face for role %q`, decaderr.ErrDegenerate, role)
		}
		return f, nil
	}
	// A sheet's build never attaches capStart/capEnd to the shell
	// (internal/prismrecord/build.go), so byRole carries no such role for one: leave both
	// nil and skip every cap-only step below rather than fault a role this
	// evaluator's own reach never minted.
	var capStart, capEnd *topo.Face
	if !sheet {
		var err error
		capStart, err = faceOfRole(provenance.RoleCapStart)
		if err != nil {
			return nil, err
		}
		capEnd, err = faceOfRole(provenance.RoleCapEnd)
		if err != nil {
			return nil, err
		}
	}

	if obs != nil {
		obs.bottom, obs.top = capStart, capEnd
	}
	// One boundary polyline per loop: sample j is walk j's own start (the
	// junction shared with the previous walk) plus, for a circular walk, its
	// interior chord samples. Each 2D sample owns one bottom and one top mesh
	// vertex, so every face that meets a boundary curve reuses the SAME
	// chording — watertightness by construction.
	mesh := new(topo.Mesh)
	var chorded []tessellation.PrismLoop[*topo.Face]
	var slivers, sagittas, walls [][]float64
	var shapes []tessellation.LoopShape
	var section *keptPrism // what this mesh leaves for the body under another placement
	reused := false
	var roleOf map[*topo.Face]string
	// A loop chorded finer than the others is neither kept nor read from a kept section.
	if replay == nil && obs == nil && countFloor == nil && freeformTarget == 0 && len(limits) == 0 {
		if k, ok := b.KeptMesh.(*keptPrism); ok && k.fits(pp, chord) {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
			if chorded, reused = k.chorded(byRole); reused {
				section, slivers, sagittas, walls, shapes = k, k.slivers, k.sagittas, k.walls, slices.Clone(k.shapes)
			}
		}
		if !reused {
			section, roleOf = newKept(pp, chord), map[*topo.Face]string{}
		}
	}
	// One free-form counter for the whole chorded record (see tessellation.ChordLoop).
	work := freeform.NewFreeformWork()
	if freeformTarget > 0 {
		work.RaiseLimit(sweeprecord.CompositeFitWorkLimit)
	}
	// The build that produced this body raised its own ceiling with the
	// record's cubic piece count (prismrecord.Build), and replaying its charge
	// below must meet the same ceiling or a record that built would refuse
	// to tessellate.
	work.RaiseLimit(freeform.SpanWorkLimit(sectionrecord.SplinePieces(
		append([]sectionrecord.LoopRecord{pp.Profile.Outer}, pp.Profile.Holes...)...)))
	// The build that produced this body already resolved every boundary
	// segment's walk and published the set onto the payload (internal/prismrecord/build.go,
	// agent-docs/evaluator-design.md §8). A tessellation is one of the passes
	// agent-docs/spline-design.md §5.2 names as free to REPLAY that recorded charge
	// instead of doing the work again: chording reads the walks back and
	// charges this fresh counter what resolving them cost, so the ceiling binds
	// the chording exactly as resolving would have. A payload carrying no
	// resolution of THIS record — a boolean result, a modify op's rewritten
	// section, a body an older evaluator built — leaves pw nil and every loop
	// resolves through walkOf as before.
	pw := pp.Walks
	if !reused && pw.Reusable(pp.Profile) {
		// The build admitted this charge under its own reconstruction ceiling,
		// so replaying it is bound by that same figure, never a larger one.
		work.RaiseReconstructionLimit(pw.ReconstructionSpent)
		if err := pw.Charge(work); err != nil {
			return nil, err
		}
	} else {
		pw = nil
	}
	loops := append([]sectionrecord.LoopRecord{pp.Profile.Outer}, pp.Profile.Holes...)
	if reused {
		loops = nil
	}
	stationBound := stationbound.ChordStationBoundFunc(ctx)
	for li, loop := range loops {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		var floor func(survey2d.SideWalk) int
		if countFloor != nil {
			floor = func(w survey2d.SideWalk) int { return countFloor(li, w.Segs[0]) }
		}
		var cl tessellation.ChordSamples[*topo.Face]
		var err error
		if replay != nil {
			cl, err = tessellation.ChordRectangleReplay(ctx, loop, budget, pp.Z1-pp.Z0, work, pw,
				func(w survey2d.SideWalk) (*topo.Face, error) {
					return faceOfRole(fmt.Sprintf("side(0,%d)", w.Segs[0]))
				}, replay)
		} else {
			cl, err = tessellation.ChordObserved(ctx, loop, limits.Chord(li, budget), pp.Z1-pp.Z0, work, pw, li, func(w survey2d.SideWalk) (*topo.Face, error) {
				role := wallRole(li, w.Segs[0])
				f, err := faceOfRole(role)
				if roleOf != nil && err == nil {
					roleOf[f] = role
				}
				return f, err
			}, stationBound, floor, freeformTarget, obs.loop(ctx, li, loop))
		}
		if err != nil {
			return nil, err
		}
		if obs != nil {
			obs.finish(ctx, cl)
		}
		slivers, sagittas = append(slivers, cl.SliverOf), append(sagittas, cl.SagOf)
		walls = append(walls, cl.WallOf)
		tol := limits.Chord(li, budget)
		if countFloor != nil {
			// The floor may already hold the loop finer than its tolerance.
			tol = min(tol, cl.MaxSag)
		}
		shapes = append(shapes, cl.Shape(li, tol, nil, pp.SectionDelta))
		chorded = append(chorded, tessellation.PrismLoop[*topo.Face]{Samples: cl.Samples, FaceOf: cl.FaceOf,
			SagOf: cl.SagOf, BoundOf: cl.BoundOf, MaxSag: cl.MaxSag,
			WallSlack: cl.WallSlack, CapSlack: cl.CapSlack, SegmentArea: cl.SegmentArea,
			Walks: cl.Walks, PerimeterUpper: cl.PerimeterUpper})
		if section != nil {
			section.add(chorded[li], roleOf)
		}
	}
	if section != nil && !reused {
		section.slivers, section.sagittas, section.walls, section.shapes = slivers, sagittas, walls, slices.Clone(shapes)
	}
	var topology tessellation.PrismTopology[*topo.Face]
	if replay != nil {
		var err error
		topology, err = tessellation.PrismRectangleWallsReplay(ctx, chorded[0], pp.AxialDelta(), replay)
		if err != nil {
			return nil, err
		}
	} else {
		topology = tessellation.PrismWalls(chorded, sheet, pp.AxialDelta())
		if obs != nil {
			obs.indices(ctx, topology.LoopIdx)
		}
	}
	mesh.AreaSlack = topology.AreaSlack
	pts2, sampleBound := topology.Points, topology.Bounds
	faceTrim, faceAxial := topology.FaceTrim, topology.FaceAxial
	walks, perimeterUpper, segmentArea := topology.Walks, topology.PerimeterUpper, topology.SegmentArea

	// The mesh vertices: bottom and top of every boundary sample, placed
	// through the payload — exactly on the analytic boundary.
	if replay != nil {
		// Four station steps and the following eight-entry StoreMax scan.
		if err := replay.SpendWork(ctx, 2*uint64(len(pts2))); err != nil {
			return nil, err
		}
		if err := replay.ReserveRecords(ctx, 2*2*uint64(len(pts2))+4); err != nil {
			return nil, err
		}
		for _, size := range []uint64{uint64(unsafe.Sizeof(r3.Vec{})), uint64(unsafe.Sizeof(float64(0)))} {
			if err := replay.ReserveArray(ctx, 2*uint64(len(pts2)), size); err != nil {
				return nil, err
			}
		}
	}
	mesh.Vertices = make([]r3.Vec, 0, 2*len(pts2))
	// vertexStore is agent-docs/tessellation-reach-design.md §3's deltaStore, one
	// entry per mesh vertex: the sample's own plane-local enclosure gap carried
	// through the frame (proofbound.WalkEndBoundAllow) plus the rounding the frame and
	// placement write commits (prismrecord.Payload.PointRound). Both are zero for a
	// recorded line vertex under an axis-aligned identity payload; neither is
	// ever assumed zero for anything else.
	vertexStore := make([]float64, 0, 2*len(pts2))
	vertexBudget := proofbound.NewWorkBudget(ctx)
	if replay != nil {
		vertexBudget = replay.WorkBudget(ctx)
	}
	insetBound, err := pp.InsetSampleBound(vertexBudget)
	if err != nil {
		return nil, err
	}
	var kept unplaced
	if countFloor != nil && freeformTarget == 0 {
		kept = make(unplaced, 0, 2*len(pts2))
	}
	for j, p := range pts2 {
		if err := vertexBudget.Step(); err != nil {
			return nil, err
		}
		loLocal, hiLocal := pp.Unplaced(p.U, p.V, pp.Z0), pp.Unplaced(p.U, p.V, pp.Z1)
		lo, hi := pp.Xform.Apply(loLocal), pp.Xform.Apply(hiLocal)
		mesh.Vertices = append(mesh.Vertices, lo, hi)
		if kept != nil {
			kept = append(kept, loLocal, hiLocal)
		}
		plane := proofbound.WalkEndBoundAllow(sampleBound[j])
		if insetBound > 0 && j >= len(chorded[0].Samples) {
			plane = proofbound.AbsSumUpper(plane, insetBound)
		}
		loRound, hiRound := pp.PointRound(p.U, p.V, pp.Z0, lo), pp.PointRound(p.U, p.V, pp.Z1, hi)
		vertexStore = append(vertexStore, proofbound.AbsSumUpper(plane, loRound), proofbound.AbsSumUpper(plane, hiRound))
		if obs != nil {
			obs.lift(ctx, j, p, sampleBound[j], lo, hi, vertexStore[2*j], vertexStore[2*j+1])
		}
	}
	if err := refuseMergedPoints(pp, mesh.Vertices, pts2, topology.LoopIdx, vertexBudget); err != nil {
		return nil, err
	}
	storeMax, err := tessellation.StoreMax(vertexStore)
	if err != nil {
		return nil, err
	}
	mesh.CoordBound = storeMax
	triangulate := triangulation.Triangulate
	switch {
	case kept != nil:
		mesh.Kept = kept
	case section != nil:
		mesh.Kept, triangulate = section, section.triangulate
	}
	for li, idx := range topology.LoopIdx {
		for _, j := range idx {
			shapes[li].Slack = math.Max(shapes[li].Slack,
				proofbound.AbsSumUpper(pp.SectionDelta, vertexStore[2*j], vertexStore[2*j+1]))
		}
	}

	// Prove loop clearance before both caps reuse the wall rings' vertices.
	var capErr error
	if replay != nil {
		capErr = rectangleCapsReplay(ctx, &topology, capStart, capEnd, pp.Z0Delta, pp.Z1Delta, replay)
	} else {
		capErr = tessellation.PrismCaps(ctx, &topology, sheet, capStart, capEnd,
			pp.Z0Delta, pp.Z1Delta, tessellation.RequireShapesClear(shapes), triangulate)
	}
	if capErr != nil {
		return nil, capErr
	}
	mesh.Triangles, mesh.Source = topology.Triangles, topology.Sources
	if replay != nil {
		if len(mesh.Triangles) != 12 || len(mesh.Source) != 12 || len(mesh.Vertices) != 8 {
			return nil, fmt.Errorf("%w: bounded rectangle produced unexpected mesh dimensions", decaderr.ErrUnsupported)
		}
		// At most twelve winding flips, 36 directed-edge insertions, 36
		// reverse-edge checks, 36 vertex-bound reads and six face entries.
		nfacet := uint64(len(mesh.Triangles))
		if err := replay.SpendWork(ctx, 10*nfacet+12); err != nil {
			return nil, err
		}
		// Edge map, face-store and composed-bound maps, and mesh face map.
		if err := replay.ReserveRecords(ctx, 1+3*nfacet+3*(1+6)); err != nil {
			return nil, err
		}
	}

	// A reflected placement flips handedness, turning every counter-clockwise
	// winding clockwise; reversing the windings restores outward orientation.
	if pp.Reflected() {
		for i := range mesh.Triangles {
			mesh.Triangles[i][1], mesh.Triangles[i][2] = mesh.Triangles[i][2], mesh.Triangles[i][1]
		}
	}
	if !sheet && replay == nil {
		rot, err := massmoment.PrismRotation(pp.Frame, pp.Xform)
		if err != nil {
			return nil, err
		}
		if err := flipCollapsedCaps(ctx, mesh, topology.Points, vertexStore, rot, capStart, capEnd); err != nil {
			return nil, err
		}
	}
	// Every vertex sits on the RECORDED boundary at one of the recorded sweep
	// levels — within what its own construction rounded (vertexStore) — and a
	// payload holds each level and each section only within its own displacement
	// of what it denotes: the section's in the plane
	// (agent-docs/prism-boolean-design.md §7), each end's along the normal. So a face
	// deviates by its own trim chording plus its own store, section and axial
	// terms, which is exactly what §3's faceBound composes. The chording above
	// already paid for the section displacement out of the reserved budget, so
	// chording plus that term stays within the requested tolerance; the axial
	// displacement carries no reservation of its own and can make the complete
	// bound larger. The section displacement moves AREA too: the section can
	// differ from the one it denotes by a tube about its own boundary, charged
	// once per cap, and the boundary's own length can differ by that tube's
	// length reading, charged over the sweep height — evalPrism's own composition
	// (2·regionArea + perimeter·height), one dimension at a time. Every such term
	// is zero for a payload a caller draws.
	// The walls and, on a solid, its caps close by construction; this proves
	// the assembled mesh is watertight (or, on a sheet, manifold-with-
	// boundary) and refuses a cracked one rather than return it — the same
	// safety net the cup path already carries (core §11, never a wrong mesh).
	if sheet {
		if err := topobuild.RequireSheetMesh(ctx, b, mesh); err != nil {
			return nil, err
		}
	} else if replay != nil {
		if err := topobuild.LiftAuditError(tessellation.RequireClosedMeshReplay(ctx, mesh.Triangles, replay)); err != nil {
			return nil, err
		}
	} else if err := topobuild.RequireClosedMesh(mesh); err != nil {
		return nil, err
	}
	if replay != nil {
		if err := rectangleFaceBoundsReplay(ctx, mesh, topology.ReplayFaceBounds, vertexStore, pp.SectionDelta, replay); err != nil {
			return nil, err
		}
	} else {
		bounds, err := tessellation.FaceBounds(mesh.Triangles, mesh.Source, faceTrim, faceAxial, vertexStore, pp.SectionDelta)
		if err != nil {
			return nil, err
		}
		for face, bound := range bounds {
			topobuild.SetFaceBound(mesh, face, bound)
		}
	}
	if !verifyAll {
		// The area slack accumulated above is only part of its composition —
		// the section-displacement and per-facet terms below are the rest —
		// and the occupied-volume proof has not started. The caller asked for
		// neither, so neither is finished and neither is published
		// (tessellateContext's own withholdProofs is what drops them). Every
		// face bound this mesh states is complete and stands.
		setPlanarFacetBounds(mesh, faceTrim, faceAxial, vertexStore, pp.SectionDelta, replay != nil)
		return mesh, nil
	}
	if pp.SectionDelta > 0 {
		wallMove := proofbound.ProductUpper(proofbound.SectionDisplacementLength(pp.SectionDelta, walks), math.Abs(pp.Z1-pp.Z0))
		if sheet {
			// A sheet carries no cap, so its section-displacement area charge
			// drops both cap terms and keeps the wall's own alone.
			mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack, wallMove)
		} else {
			capMove := proofbound.SectionDisplacementArea(pp.SectionDelta, walks, perimeterUpper)
			mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack, capMove, capMove, wallMove)
		}
	}
	if replay != nil {
		// Area allowance and face-area scans each visit twelve facets. The
		// perturbed-area reduction visits twelve more after its charged lift.
		if err := replay.SpendWork(ctx, 3*uint64(len(mesh.Triangles))+5); err != nil {
			return nil, err
		}
		// Face-area map, five terms, twelve perturbed terms and the two
		// eight-vertex lift arrays, plus their lifter and budget adapter.
		if err := replay.ReserveRecords(ctx, 1+6+5+uint64(len(mesh.Triangles))+2*uint64(len(mesh.Vertices))+5); err != nil {
			return nil, err
		}
	}
	// Every coordinate the build itself computed can move each facet's own area
	// (agent-docs/tessellation-design.md §5's per-triangle allowance), so the slack
	// carries one such term per facet beside the analytic ones above.
	mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack,
		tessellation.StoreAreaAllow(mesh.Vertices, mesh.Triangles, vertexStore))

	if sheet {
		// A sheet encloses no region, so there is no occupied volume to
		// prove: the mesh publishes NO volSymDiff and leaves symDiffOK
		// false (agent-docs/surface-design.md §10). That omission IS the proof's
		// absence, not a placeholder for one still to come — meshbool.OperandSymDiff
		// (boolean.go) is the consumer that reads symDiffOK and refuses a
		// boolean that reaches this operand.
		setPlanarFacetBounds(mesh, faceTrim, faceAxial, vertexStore, pp.SectionDelta, replay != nil)
		return mesh, nil
	}

	// Occupied volume (agent-docs/tessellation-reach-design.md §3). The chorded section
	// differs from the section it denotes by the circular segments it omits or
	// adds, over the sweep height; the recorded section differs from the denoted
	// one by its own displacement tube, again over that height; each end level
	// differs by its own axial displacement over the cap it caps; and every
	// computed coordinate sweeps volume at the rate of the surface it moved.
	// Absolute sums throughout — an occupied-volume bound admits no cancellation.
	height := math.Abs(pp.Z1 - pp.Z0)
	var capArea [2]float64
	if replay != nil {
		capArea, err = rectangleCapAreasReplay(ctx, mesh, vertexStore, capStart, capEnd, replay)
		if err != nil {
			return nil, err
		}
	} else {
		areaUpper := tessellation.FaceAreaUpper(mesh.Vertices, mesh.Triangles, mesh.Source, vertexStore)
		capArea = [2]float64{areaUpper[capStart], areaUpper[capEnd]}
	}
	perturbed := 0.0
	if replay != nil {
		perturbed, err = proofbound.PerturbedAreaUpperReplay(ctx, replay.WorkBudget(ctx), mesh.Vertices, mesh.Triangles, storeMax)
		if err != nil {
			return nil, err
		}
	} else {
		perturbed = proofbound.PerturbedAreaUpper(mesh.Vertices, mesh.Triangles, storeMax)
	}
	terms := []float64{
		proofbound.ProductUpper(height, segmentArea),
		proofbound.ProductUpper(proofbound.SectionDisplacementArea(pp.SectionDelta, walks, perimeterUpper), height),
		proofbound.ProductUpper(pp.Z0Delta, capArea[0]),
		proofbound.ProductUpper(pp.Z1Delta, capArea[1]),
		proofbound.SweptVolumeAllow(storeMax, perturbed),
	}
	total, err := tessellation.SymDiff(terms)
	if err != nil {
		return nil, err
	}
	mesh.VolSymDiff = total
	mesh.SymDiffOK = true
	if replay == nil {
		reach := proofbound.AbsSumUpper(storeMax, pp.SectionDelta, pp.Z0Delta, pp.Z1Delta)
		mesh.SetSlackRuns(wallRuns(walls, topology.LoopIdx))
		mesh.Located, err = locatedError(vertexBudget, mesh, slivers, sagittas, topology.LoopIdx, height, reach, total, proofbound.AbsSumUpper(terms[1:]...))
		if err != nil {
			return nil, err
		}
	}
	setPlanarFacetBounds(mesh, faceTrim, faceAxial, vertexStore, pp.SectionDelta, replay != nil)
	return mesh, nil
}

// setPlanarFacetBounds records the mesh's planar record
// (tessellation.PlanarFacetRecord): away from every chord of an arc, a cap or
// flat wall facet carries its own corners' store and the section and axial
// terms, not its face's trim chording. A bounded replay records none.
func setPlanarFacetBounds(mesh *topo.Mesh, trim, axial map[*topo.Face]float64, store []float64, section float64, replay bool) {
	if replay || len(store) != len(mesh.Vertices) {
		return
	}
	mesh.SetPlanarRecord(tessellation.PlanarFacetRecord(mesh.Vertices, mesh.Triangles, mesh.Source, tessellation.OnPlane, trim, axial, store, section))
}

// flipCollapsedCaps runs meshbool.FlipCollapsed over each cap; every facet keeps its place and source face.
func flipCollapsedCaps(ctx context.Context, mesh *topo.Mesh, points []sectionrecord.Point2, store []float64, rot [3][3]*big.Rat, capStart, capEnd *topo.Face) error {
	chart := func(v int) sectionrecord.Point2 { return points[v/2] } // each point holds a vertex at either end
	undo := map[int][3]int{}
	for _, end := range []*topo.Face{capStart, capEnd} {
		at, tris := []int(nil), [][3]int(nil)
		for i, face := range mesh.Source {
			if face == end {
				at, tris = append(at, i), append(tris, mesh.Triangles[i])
			}
		}
		if err := meshbool.FlipCollapsed(ctx, mesh.Vertices, chart, rot, tris); err != nil {
			return err
		}
		for k, i := range at {
			if tris[k] != mesh.Triangles[i] {
				undo[i], mesh.Triangles[i] = mesh.Triangles[i], tris[k]
			}
		}
	}
	tessellation.UndoCostlySwaps(mesh.Vertices, mesh.Triangles, mesh.Source, store, undo)
	return nil
}

// coarseRound is the placement rounding, in mm, below which refuseMergedPoints
// does not look: only a body placed some 10^12 mm out rounds this coarsely, and
// features as short as a finer rounding are left to the mesh.
const coarseRound = 0x1p-10

// refuseMergedPoints refuses a mesh whose placement rounds coarsely enough to
// merge two neighbouring points of its wall, which leaves facets without area
// (agent-docs/tessellation-design.md §5). verts holds the low and high vertex of
// each point of pts. It walks the points, never the facets.
func refuseMergedPoints(pp prismrecord.Payload, verts []r3.Vec, pts []sectionrecord.Point2, loops [][]int,
	budget *proofbound.WorkBudget) error {
	worst := 0.0
	for j, p := range pts {
		worst = math.Max(worst, pp.PointRound(p.U, p.V, pp.Z0, verts[2*j]))
		worst = math.Max(worst, pp.PointRound(p.U, p.V, pp.Z1, verts[2*j+1]))
	}
	if worst < coarseRound {
		return nil
	}
	// Two points each move by at most worst, and the factor of two more keeps
	// the facet between them clear of its neighbours.
	shortest := math.Abs(pp.Z1 - pp.Z0)
	for _, loop := range loops {
		for i, j := range loop {
			if err := budget.Step(); err != nil {
				return err
			}
			k := loop[(i+1)%len(loop)]
			shortest = math.Min(shortest, math.Hypot(pts[k].U-pts[j].U, pts[k].V-pts[j].V))
		}
	}
	if !(shortest > 4*worst) {
		return fmt.Errorf(`%w: the body is placed so far out that its %g mm mesh rounding can merge points %g mm apart`,
			decaderr.ErrUnsupported, worst, shortest)
	}
	return nil
}
