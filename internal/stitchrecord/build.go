package stitchrecord

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stitchbounds"
	"github.com/lestrrat-3d/decad/internal/stitchweld"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/surfaceplace"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/triangulation"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file is Stitch's evaluator (agent-docs/surface-design.md §6). plan.go owns
// Table J's admission (which free edges join); this file owns the fresh
// topology rebuild over the weld plan, the derived orientation, the closure
// and manifold leg, Table C's outcome, and the measurements a stitched body
// publishes.
//
// Build is the whole evaluator and is shared, unchanged, by the
// initial build and by every later Transform/Copy
// re-evaluation: the payload records the operand faces and the weld plan,
// never a built topology, and Placed() replays this same function under a
// composed transform (agent-docs/surface-design.md's "recorded weld" decision).
// Table J's admission is never re-run on a placed (rounded) coordinate; the
// crossing audit IS re-run, because a rigid motion can make two placed
// triangles meet that the unplaced ones did not.

// Build is Stitch's whole evaluator, shared by the initial build
// and every later placement. It places the shared vertex table exactly once
// (never per operand), rebuilds fresh topology over the weld plan, derives
// one consistent orientation, checks closure and manifoldness, decides
// Table C, and publishes the resulting body's measurements.
//
// The first build of a curved solid is at rest, which every public Stitch is:
// a later placement reads its volume and centroid from that build (restMass).
func Build(ctx context.Context, env topo.Env, srcFaces []*topo.Face, plan *Plan, xform r3.Transform) (*topo.Body, error) {
	return build(ctx, env, srcFaces, plan, xform, nil)
}

// BuildPlanarBoundary builds a closed straight-edged planar boundary whose
// exact corners are already shared in world coordinates. Unlike Stitch of
// faces from other bodies, its box is the hull of its own placed corners.
func BuildPlanarBoundary(ctx context.Context, env topo.Env, faces []*topo.Face) (*topo.Body, error) {
	plan := BuildPlan(faces)
	plan.planarBoundary = true
	body, err := Build(ctx, env, faces, plan, r3.Identity())
	if err != nil {
		return nil, err
	}
	payload := body.ReadPayload().(Payload) //nolint:forcetypeassert // Build returns this package's payload.
	faceIndex := make(map[*topo.Face]int, len(payload.LiveFaces))
	for i, f := range payload.LiveFaces {
		faceIndex[f] = i
	}
	for i, t := range payload.Tris {
		plan.planarFacets = append(plan.planarFacets, planarFacet{faceIndex[payload.TriFaces[i]], t})
	}
	return body, nil
}

func build(ctx context.Context, env topo.Env, srcFaces []*topo.Face, plan *Plan, xform r3.Transform, rest *restMass) (*topo.Body, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}

	// The single held vertex table, placed under the composed motion ONCE —
	// never per operand (agent-docs/surface-design.md's "recorded weld" decision).
	maxInputAbs := 0.0
	for _, p := range plan.Table.Vertices {
		maxInputAbs = max(maxInputAbs, proofbound.VecMaxAbs(p))
	}
	verts := make([]r3.Vec, len(plan.Table.Vertices))
	delta := 0.0
	basis, translation := xform.Basis(), xform.Translation()
	for i, p := range plan.Table.Vertices {
		v := xform.Apply(p)
		if !proofbound.FiniteVec(v) {
			return nil, fmt.Errorf(`%w: a placed stitch vertex is not representable`, decaderr.ErrUnsupported)
		}
		verts[i] = v
		if plan.planarBoundary && xform != r3.Identity() {
			delta = max(delta, proofbound.ExactRigidRound(basis, translation, proofarith.DyVec(p), v))
		}
	}
	if !plan.planarBoundary && xform != r3.Identity() {
		delta = proofbound.RigidRoundAllow(maxInputAbs, proofbound.VecMaxAbs(translation))
	}
	// massDelta is what the mass accumulator charges instead of delta alone:
	// a welded vertex the shared-denotation certificate admitted (J5's
	// bounded-pair lift, agent-docs/surface-design.md §6.2's amendment) is no
	// longer zero-bound, so the triangle set the tetrahedron sum runs over is
	// no longer the body's own true vertices — it is only within
	// maxClassBound of them. proofbound.SweptVolumeAllow already bounds exactly this
	// shape of error (a uniform per-vertex displacement), so folding the
	// widest class bound into the same delta the placement rounding uses is
	// a reuse, not new proof machinery (§6.4's amendment: a bounded weld's
	// volume is never Exact). It stays equal to delta whenever every welded
	// class is zero-bound, which is every case this evaluator admitted
	// before this increment.
	// A placement carries that bound through its held basis, which can stretch
	// it (placedCornerBound).
	maxClassBound := 0.0
	for _, b := range plan.Table.Bounds {
		maxClassBound = max(maxClassBound, b)
	}
	placed, err := readPlacement(xform)
	if err != nil {
		return nil, err
	}
	massDelta := placedCornerBound(placed.charge, delta, maxClassBound)

	newFaces, classOf, welded, marked, err := rebuildTopology(ctx, env.Alloc, plan, xform, placed.charge, verts, delta, srcFaces)
	if err != nil {
		return nil, err
	}
	// vertBound reads back, per vertex CLASS index (the same index tris and
	// verts share), the widened bound rebuildTopology's vertexForClass
	// already stamped onto the live Vertex it built for that class —
	// internal/stitchtess/stitch.go's own per-face bound is the largest of these over
	// the vertices a face's triangles touch, so this is a read of an
	// existing proof, never a second one.
	vertBound := make([]float64, len(verts))
	for v, class := range classOf {
		vertBound[class] = v.Bound.Base()
	}
	if err := topobuild.AttachFaceLoops(ctx, newFaces); err != nil {
		return nil, err
	}
	if err := DeriveOrientation(newFaces); err != nil {
		return nil, err
	}
	if err := CheckClosure(newFaces); err != nil {
		return nil, err
	}
	// Stitch leaves every check that only accepts or refuses the welded set to
	// verification (agent-docs/command-api-design.md §3.1).
	var checks []*topo.HeldCheck
	leave := func(run func(context.Context) error) {
		checks = append(checks, topo.NewHeldCheck(run))
	}
	// The vertex-link audit is left on every build arm below —
	// all-planar or curved, open or closed alike — never the curved-closed
	// arm alone (agent-docs/surface-design.md §6.4's vertex-link paragraph): a
	// pinch at a shared-vertex-table entry with no connecting edge is
	// reachable through the all-planar path exactly as it is through a
	// curved one, and CheckClosure's own directed-edge parity leg does
	// not see it either way.
	leave(func(ctx context.Context) error { return AuditVertexLinks(ctx, newFaces) })

	open, inset := closureFlags(newFaces)
	// A welded closure would publish a volume from flat triangles that stand for curved sides, or that drop the
	// allowance a cap Chamfer of a curved Loft states for its walls and bands. Only the source Loft's own rebuild
	// (FullSet) closes marked faces.
	if !open && marked {
		return nil, fmt.Errorf(`%w: a face from a curved Loft or twisted Sweep, or a wall or band of a cap Chamfer of a curved Loft, does not close by welding; only every unmoved Unstitch piece of one curved Loft closes, stitched in one call, when no corner moves and the weld gives the Loft's own edges and corners`, decaderr.ErrUnsupported)
	}
	allTetra := !inset && AllTetrahedronEligible(newFaces)
	if inset {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		matched := false
		if xform == r3.Identity() && len(srcFaces) == 10 && len(verts) == 16 {
			_, matched, err = matchFullSet(proofbound.NewWorkBudget(ctx), srcFaces, plan, true)
			if err != nil {
				return nil, err
			}
		}
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		if !matched {
			return nil, fmt.Errorf(`%w: an inset wall closes only with the unmoved faces of its source tube`, decaderr.ErrUnsupported)
		}
	}
	// The welded set is triangulated in each face's own plane (TriangulateFaces), which no allowance covers. A chorded
	// cap piece that no weld moved keeps its source Loft's triangles instead.
	var kept map[*topo.Face][][3]*topo.Vertex
	if len(plan.planarFacets) != 0 {
		kept = placedPlanarFacets(plan, classOf, newFaces)
	} else if allTetra || inset {
		kept, err = keptLoftTriangles(ctx, plan, classOf, srcFaces, newFaces)
		if err != nil {
			return nil, err
		}
	}
	for _, f := range newFaces {
		if _, ok := kept[f]; !ok {
			topo.UnprovenOnNewTriangles([]*topo.Face{f})
		}
	}

	// A fully welded multi-lump assembly whose components are not PROVEN
	// mutually separate fails its verification, on both remaining Table C arms
	// below — the all-planar tetrahedron sum and the curved flux integral
	// alike sum one additive mass/flux term over the whole welded face set
	// with no notion of which component a triangle or face belongs to, so a
	// nested or interlocking pair double-counts the same way regardless of
	// which arm Table C reaches. An open assembly earns no such check: it
	// publishes no volume at all (Table C's first row), so there is nothing
	// for a nested or interlocking pair of components to double-count. This
	// evaluator cannot express a cavity at all — FaceShell.void is hardcoded
	// false and topobuild.SheetLumps builds one shell per lump, so admitting a nested
	// pair would need a new recorded fact, a new shell-assembly rule and
	// an orientation that looks into the void —
	// and a refusal needs none of that. Strict axis-aligned bounding-box
	// separation on the held (placed) vertex coordinates, each widened on
	// both sides by that vertex's OWN proven class bound, is the one
	// question asked instead: it is exact and tolerance-free, unlike the
	// clearance kernel's pointInBody ray cast, which settles crossings
	// through a tolerance and a near-parallel guard and so may never serve
	// as the ADMISSION gate for publishing an exact volume (CLAUDE.md's
	// reject-only rule). Two lumps that are genuinely disjoint but whose
	// boxes interlock in all three axes — a holed-profile extrude capped
	// with annular patches, stitched with a plug sitting in its hole — also
	// refuse here: for axis-aligned boxes that shape cannot arise, no
	// fixture in this tree builds it, and a refusal is the sound answer
	// until this evaluator can decide the case on its own terms.
	var pieces [][]*topo.Face
	if !open {
		pieces = topobuild.SplitConnectedFaces(newFaces)
		if len(pieces) > 1 {
			leave(func(context.Context) error {
				if FaceLumpsProvenSeparate(pieces) {
					return nil
				}
				return fmt.Errorf(`%w: the lumps of this stitched assembly are not proven mutually separate (agent-docs/surface-design.md Table R row R20)`, decaderr.ErrUnsupported)
			})
		}
	}

	kind, solid := topo.BodySheet, false
	var audit *topo.HeldCheck
	var tris [][3]int
	var triFaces []*topo.Face
	var sums []*loftmesh.MassAccumulator // each piece's sum over the kept triangles
	var acc *loftmesh.MassAccumulator
	var curvedVolume measurement.Measurement
	var curvedCentroid measurement.VecMeasurement
	haveCurved := false

	switch {
	case allTetra || inset:
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		tris, triFaces, err = TriangulateFaces(ctx, newFaces, classOf, kept)
		if err != nil {
			return nil, err
		}

		// §5's orientation step, re-decided fresh from this placed triangle set every time: the derived combinatorial orientation is
		// consistent within each connected piece either way it lands, and nothing ties one piece's choice to another's. So a piece
		// whose own signed volume is negative is the reversed (inward) choice, fixed by reversing that piece's faces. The set is then
		// triangulated again: a reversed face may take other diagonals, a kept face gets the same triangles. The crossing
		// audit then reads the set the body keeps.
		if !open {
			sums = sumPieces(verts, tris, triFaces, pieces, massDelta)
			turned := false
			for i, sum := range sums {
				if sum.Vol6.Sign() >= 0 {
					continue
				}
				turned = true
				for _, f := range pieces[i] {
					ReverseFaceOrientation(f)
				}
			}
			if turned {
				sums = nil
				tris, triFaces, err = TriangulateFaces(ctx, newFaces, classOf, kept)
				if err != nil {
					return nil, err
				}
			}
		}

		budget := proofbound.NewWorkBudget(ctx)
		// A closed body holds the crossing audit as its payload's own check, so
		// R9/R10 fail that body's verification. An open sheet's audit only
		// decides leg 4 (Payload.ProvesSimple).
		audit = topo.NewHeldCheck(func(ctx context.Context) error {
			return loftmesh.LoftCrossingAudit(proofbound.NewWorkBudget(ctx), verts, tris)
		})

		if !open {
			// Where every directed edge is used as often as its reverse, a sum over the triangles does not depend on its anchor. That is
			// enough, not necessary. CheckClosure proved it of the faces' own walks. A face's triangles follow its polygon as its plane
			// shows it, and a joined corner can turn that polygon round, so the kept triangles are asked too. The answer can only refuse:
			// it compares counts and proves no manifold.
			if inset {
				if err := insetBoundaries(budget, newFaces, tris, triFaces, classOf); err != nil {
					return nil, err
				}
			}
			if !walkedBothWays(tris) {
				return nil, fmt.Errorf(`%w: the triangles of a stitched face do not follow its boundary walk, so the closed boundary encloses no volume they can state (agent-docs/surface-design.md Table R row R48)`, decaderr.ErrUnsupported)
			}
			// Each piece states its own volume over the kept set. On faces whose corners leave their plane the other diagonals can move a
			// piece's volume across zero, and then neither orientation is shown to be the outward one. A piece without a volume is refused
			// as a whole body without one is.
			if sums == nil {
				sums = sumPieces(verts, tris, triFaces, pieces, massDelta)
			}
			for _, sum := range sums {
				switch sign := sum.Vol6.Sign(); {
				case sign < 0:
					return nil, fmt.Errorf(`%w: Stitch cannot tell the inside of a closed boundary whose triangles enclose a negative volume in both orientations (agent-docs/surface-design.md Table R row R47)`, decaderr.ErrUnsupported)
				case sign == 0 && len(sums) > 1:
					_, _, err := sum.Centroid(verts, tris)
					return nil, err
				}
			}
			acc = sums[0]
			if len(sums) > 1 {
				acc = sumTetrahedra(verts, tris, massDelta)
			}
		}
		if !open {
			solid, kind = true, topo.BodySolid
		} else if delta > 0 {
			// This accumulator instance only ever feeds perturbAreaSum below
			// (open means solid stays false, so body.Volume/Centroid never
			// read it): Area needs no massDelta charge of its own — each
			// face's own areaBound already covers a bounded weld
			// (agent-docs/surface-design.md §6.4's amendment) — so this stays the
			// placement's own delta, unwidened.
			acc = sumTetrahedra(verts, tris, delta)
		}

		// The welded edges' own convexity is a genuine dihedral-angle
		// question once two faces from different operands share a seam
		// (topology.go's Edge.IsConvex doc: "a JUNCTION edge... is also the
		// material angle"), computed here — AFTER any sign fix above
		// — from the two adjacent faces' own outward normals rather than
		// carried over from either original operand's now-meaningless walk.
		// An inset proves mass through its corners. Its tag normals still
		// need the bounded turn test in settleConvexity.
		if allTetra {
			fixWeldedEdgeConvexity(welded)
		}

	case !open:
		// Table C's curved-closure arm (agent-docs/surface-design.md §6.4): every
		// edge is welded and at least one face is not tetrahedron-eligible,
		// so the volume needs flux.go's per-surface flux integral
		// rather than the exact triangle sum. Rule S rests on the
		// single source body's own construction proof; manifoldness at every
		// vertex is the check left above, unconditionally, since the reused
		// crossing audit consumes triangles this set has none of.
		leave(func(ctx context.Context) error {
			if RuleSAdmits(ctx, srcFaces) {
				return nil
			}
			return fmt.Errorf(`%w: this evaluator cannot prove the closed stitched boundary simple by construction (agent-docs/surface-design.md Table R row R8)`, decaderr.ErrUnsupported)
		})
		// The flux arms integrate each face's tag, so a revolve face is
		// admitted only where its tag is exactly the surface its record
		// denotes. srcFaces are the unplaced operand faces; this stitch's own
		// placement rounding is delta, charged below.
		if !fluxTagsDenoted(srcFaces) {
			return nil, fmt.Errorf(`%w: Stitch's flux path integrates each face's tag, and a revolve face's tag here is not proven to be the surface its record denotes (agent-docs/surface-design.md Table R row R8)`, decaderr.ErrUnsupported)
		}
		// verts[0] anchors the flux sum exactly as loftmesh.NewMassAccumulator
		// anchors the tetrahedron sum — but a fully boundary-less analytic
		// face (a complete Sphere or Torus, which mints no edge at all) can
		// leave the shared vertex table empty, and every admitted arm this
		// increment lands (Plane, Cylinder) is bounded by at least one full
		// circle and so always has a vertex. An empty table therefore means
		// the flux path is about to refuse on the sealed switch's own
		// default arm regardless of the anchor's value, so a zero anchor is
		// safe rather than a special-cased refusal here.
		anchor := r3.Vec{}
		if len(verts) > 0 {
			anchor = verts[0]
		}
		vol, cen, err := CurvedMass(ctx, newFaces, anchor, delta)
		if err != nil {
			return nil, err
		}
		curvedVolume, curvedCentroid, haveCurved = vol, cen, true
		solid, kind = true, topo.BodySolid

	// open && !allTetra: an open curved (or mixed) sheet earns no volume
	// attempt at all — Table C's first row, a residual free edge, and
	// never an error (agent-docs/surface-design.md §6.3).
	default:
	}

	body := env.Alloc.NewBody()
	body.Solid = solid
	body.Origin = provenance.Ref{Producer: env.Ref, Role: provenance.RoleBody}
	body.Kind = kind
	body.Doc = env.Doc
	for _, f := range newFaces {
		f.Body = body
	}
	settleConvexity(srcFaces, newFaces, welded, xform, allTetra)
	body.Lumps = topobuild.SheetLumps(env.Alloc, newFaces)

	// Area is the sum of the constituent faces' own area/areaBound through
	// proofbound.BoundedAdd (correction 2, agent-docs/surface-design.md §6.4/§8): never a
	// triangle-sum reading, since a general planar triangle's area is a
	// square root of a rational and so is never Exact the way a face's own
	// analytically integrated area already is.
	areaAcc := proofbound.BoundedScalar{}
	for _, f := range newFaces {
		areaAcc = proofbound.BoundedAdd(areaAcc, proofbound.MeasuredScalar(f.Area, f.AreaBound))
	}
	if acc != nil && delta > 0 {
		areaAcc.Bound = proofbound.AbsSumUpper(areaAcc.Bound, acc.PerturbAreaSum)
	}
	body.Area = measurement.Measurement{
		Value:     units.SquareMillimeters(areaAcc.Value),
		Exactness: measurement.ExactnessOf(areaAcc.Bound),
		Bound:     units.SquareMillimeters(areaAcc.Bound),
	}
	// Every area and length above is that of the faces at rest, while the body
	// denotes their image under the held basis, so each takes the basis' stretch.
	// The flux integral has read the uncharged ones: restMass covers it.
	prismrecord.ChargeBodyAreas(body, placed.charge)

	if plan.planarBoundary {
		if !allTetra || acc == nil || len(pieces) != 1 {
			return nil, fmt.Errorf("%w: the planar boundary does not enclose one solid", decaderr.ErrUnsupported)
		}
		lo, hi, bound, ok := acc.Bounds()
		if !ok {
			return nil, fmt.Errorf("%w: the planar boundary has no box", decaderr.ErrUnsupported)
		}
		body.Bounds = measurement.Box{Min: lo, Max: hi, Bound: units.Millimeters(bound), Exactness: measurement.ExactnessOf(bound)}
	} else {
		box, err := bounds(srcFaces, xform, delta, plan.MaxMerged())
		if err != nil {
			return nil, err
		}
		body.Bounds = box
	}

	if solid {
		switch {
		case acc != nil:
			value, bound := acc.Volume(verts, tris)
			if inset && !(value > bound) {
				return nil, fmt.Errorf(`%w: the stitched tube's volume bound reaches zero`, decaderr.ErrUnsupported)
			}
			body.Volume = measurement.Measurement{
				Value: units.CubicMillimeters(value), Exactness: measurement.ExactnessOf(bound),
				Bound: units.CubicMillimeters(bound),
			}
			cen, cenBound, err := acc.Centroid(verts, tris)
			if err != nil {
				return nil, err
			}
			body.Centroid = measurement.VecMeasurement{
				Value: cen, Exactness: measurement.ExactnessOf(cenBound), Bound: units.Millimeters(cenBound),
			}
		case haveCurved:
			body.Volume = curvedVolume
			body.Centroid = curvedCentroid
			// Before the rest record, so every later placement reads the covered bound.
			if err := coverPrismCentroid(body, srcFaces, xform); err != nil {
				return nil, err
			}
			if xform == r3.Identity() {
				rest = &restMass{volume: curvedVolume, centroid: body.Centroid}
			} else if err := placed.chargeCurvedMass(body, rest); err != nil {
				return nil, err
			}
		}
	}

	if err := topobuild.ValidateAnalyticMeasurements(body); err != nil {
		return nil, err
	}

	// internal/stitchtess/stitch.go's exact restatement is scoped to the all-planar
	// case, CLOSED or OPEN (agent-docs/surface-design.md §14 Table D row 5): the
	// curved-closure arm's own faces have no triangle set to restate, but an
	// OPEN all-planar sheet's own triangle set is exactly the one this arm
	// already built (and audited via its own perturbed area sum) above, so
	// it is recorded rather than discarded.
	payloadTris, payloadTriFaces, payloadVertBound := tris, triFaces, vertBound
	if !allTetra && !inset {
		payloadTris, payloadTriFaces, payloadVertBound = nil, nil, nil
	}
	body.Payload = Payload{
		DenotationMayDiffer: marked,
		Xform:               xform,
		Delta:               delta,
		Faces:               srcFaces,
		Plan:                plan,
		LiveFaces:           newFaces,
		Verts:               verts,
		CornerBound:         massDelta,
		BoxBound:            body.Bounds.Bound.Base(),
		VertBound:           payloadVertBound,
		Tris:                payloadTris,
		TriFaces:            payloadTriFaces,
		Audit:               audit,
		closed:              solid,
		rest:                rest,
	}
	body.HeldChecks = checks
	return body, nil
}

// sumTetrahedra sums the triangle set's signed volume and moments about its first vertex, with charge as the distance each held vertex may
// be off.
func sumTetrahedra(verts []r3.Vec, tris [][3]int, charge float64) *loftmesh.MassAccumulator {
	acc := loftmesh.NewMassAccumulator(verts[0], charge, 0, 0)
	for _, t := range tris {
		acc.Add(verts[t[0]], verts[t[1]], verts[t[2]], false)
	}
	return acc
}

// sumPieces sums each connected piece's triangles on their own. Every piece is closed, so its signed volume does not depend on the common
// anchor. One piece is the whole set, and its sum is sumTetrahedra's.
func sumPieces(verts []r3.Vec, tris [][3]int, triFaces []*topo.Face, pieces [][]*topo.Face, charge float64) []*loftmesh.MassAccumulator {
	if len(pieces) == 1 {
		return []*loftmesh.MassAccumulator{sumTetrahedra(verts, tris, charge)}
	}
	sums := make([]*loftmesh.MassAccumulator, len(pieces))
	pieceOf := map[*topo.Face]int{}
	for i, piece := range pieces {
		sums[i] = loftmesh.NewMassAccumulator(verts[0], charge, 0, 0)
		for _, f := range piece {
			pieceOf[f] = i
		}
	}
	for k, t := range tris {
		sums[pieceOf[triFaces[k]]].Add(verts[t[0]], verts[t[1]], verts[t[2]], false)
	}
	return sums
}

// walkedBothWays reports whether every directed edge of the triangles is met by its reverse, the same number of times.
func walkedBothWays(tris [][3]int) bool {
	open := make(map[[2]int]int, 3*len(tris)/2) // walks from the lower corner to the higher one, less the walks back
	for _, t := range tris {
		for i := range 3 {
			a, b := t[i], t[(i+1)%3]
			if a < b {
				open[[2]int{a, b}]++
			} else {
				open[[2]int{b, a}]--
			}
		}
	}
	for _, n := range open {
		if n != 0 {
			return false
		}
	}
	return true
}

// rebuildTopology deep-copies every operand face's surface, origins,
// area, area bound and flags into a fresh Face, over fresh vertices and
// edges built from the weld plan: a welded pair of free edges (plan.Group)
// shares ONE new edge across both faces, and every other edge gets its own,
// shared across whichever coedges of the SAME operand already pointed at
// it. Reusing an operand face outright would corrupt the retired operand
// through its body back-pointer and populated edge list (agent-docs/surface-design.md
// §6, correction 1's construction note), so nothing here aliases an operand's
// own Face, Loop, CoEdge, Edge or Vertex.
//
// AxialDelta, hasAxialDelta and normalBound copy the same way
// unstitch.go's copyFaceUnder does, and for the same reason: the copy
// carries the operand's identical surface and identical tag, so both
// readings stay exactly as true of the copy as they were of the operand.
// hasAxialDelta and normalBound copy verbatim; AxialDelta additionally
// widens by delta under a non-identity placement. A placed copy of an
// operand face whose normalBound is nonzero refuses with [decaderr.ErrUnsupported]
// rather than invent the dimensionless term a sound composition would need
// (unstitch.go's copyFaceUnder doc comment). A revolve face's denoted
// surface (topo.Face.Denoted) carries over as its exact image under xform.
//
// The loops of a mirrored sheet's faces are run back (topo.RunsAgainst), so a face of
// another operand that DeriveOrientation fits to them points the mirrored way too.
// The first face of a connected set is the one the others are fitted to, so this says
// nothing about a set whose first face points the other way.
func rebuildTopology(ctx context.Context, alloc topo.Alloc, plan *Plan, xform r3.Transform, charge massmoment.MapCharge, verts []r3.Vec, delta float64, srcFaces []*topo.Face) ([]*topo.Face, map[*topo.Vertex]int, map[*topo.Edge]struct{}, bool, error) {
	if xform != r3.Identity() {
		for _, f := range srcFaces {
			if f.NormalBound != 0 {
				return nil, nil, nil, false, fmt.Errorf(`%w: a placed copy of a face whose normalBound is nonzero has no dimensionless term to bound the placement's own rotation of the tag frame off the true rotation, so this evaluator refuses rather than guess one`, decaderr.ErrUnsupported)
			}
		}
	}
	newVertByClass := map[int]*topo.Vertex{}
	classOf := map[*topo.Vertex]int{}
	// vertexForClass restates the class's own curve token (denotByClass,
	// plan.go — the zero value for a class no member carries one for)
	// under xform, composing rather than overwriting so a token nested
	// through more than one placement still states the true accumulated
	// motion (internal/denotation's CurveToken.Compose).
	vertexForClass := func(class int) *topo.Vertex {
		if nv, ok := newVertByClass[class]; ok {
			return nv
		}
		bound := stretchedBound(plan.Table.Bounds[class], charge)
		if delta > 0 {
			bound = proofbound.AbsSumUpper(bound, delta)
		}
		nv := topobuild.NewVertex(alloc, topo.Vertex{Position: verts[class], Bound: units.Millimeters(bound), Denot: plan.Table.Tokens[class].Compose(xform).Ref()})
		newVertByClass[class] = nv
		classOf[nv] = class
		return nv
	}

	type edgeBuild struct {
		edge                 *topo.Edge
		startClass, endClass int
	}
	buildByOld := map[*topo.Edge]*edgeBuild{}
	buildByGroup := map[int]*edgeBuild{}
	welded := map[*topo.Edge]struct{}{}

	edgeFor := func(old *topo.Edge) (*edgeBuild, error) {
		if eb, ok := buildByOld[old]; ok {
			return eb, nil
		}
		startClass := plan.Table.classOf(old.Start)
		endClass := plan.Table.classOf(old.End)
		gid, isWelded := plan.Group[old]
		if isWelded {
			if eb, ok := buildByGroup[gid]; ok {
				buildByOld[old] = eb
				return eb, nil
			}
		}
		curve, err := surfaceplace.TransformCurve(old.Curve, xform)
		if err != nil {
			return nil, err
		}
		lengthBound := old.LengthBound
		if delta > 0 {
			lengthBound = proofbound.AbsSumUpper(lengthBound, delta)
		}
		// A tolerance merge moves an endpoint of this edge off where the
		// operand held it, which changes the edge's length by that much.
		moved := math.Max(plan.Merged[startClass], plan.Merged[endClass])
		if moved > 0 {
			lengthBound = proofbound.AbsSumUpper(lengthBound, plan.Merged[startClass], plan.Merged[endClass])
		}
		ne := topobuild.NewEdge(alloc, topo.Edge{
			Convex:             old.Convex,
			ConvexityUndecided: old.ConvexityUndecided,
			Tangent:            old.Tangent,
			Length:             old.Length,
			LengthBound:        lengthBound,
			LengthUnbounded:    old.LengthUnbounded,
			// A welded pair's two edges are already proven to denote the same
			// curve (Table J), so the FIRST one reached here — the only one
			// that ever builds a new Edge for the group, per buildByGroup
			// above — is a sound representative for the other's identity too.
			Denot: old.CurveToken().Compose(xform).Ref(),
			Curve: curve,
			Start: vertexForClass(startClass),
			End:   vertexForClass(endClass),
		})
		ne.CurveBound, ne.CurveBounded = surfaceplace.PlacedCurveBound(
			old.Curve, old.CurveBound, old.CurveBounded, curve, xform)
		ne.CurveDirected = ne.CurveBounded && old.CurveDirected && !(moved > 0)
		if moved > 0 {
			ne.CurveBound = proofbound.AbsSumUpper(ne.CurveBound, stretchedBound(moved, charge))
			ne.CurveBounded = true
		}
		eb := &edgeBuild{edge: ne, startClass: startClass, endClass: endClass}
		buildByOld[old] = eb
		if isWelded {
			buildByGroup[gid] = eb
			welded[ne] = struct{}{}
		}
		return eb, nil
	}

	mirrored, walks := xform.IsReflection(), topo.SheetWalks{}
	newFaces := make([]*topo.Face, len(srcFaces))
	marked := false
	for i, f := range srcFaces {
		if err := ctx.Err(); err != nil {
			return nil, nil, nil, false, err
		}
		marked = marked || f.DenotationMayDiffer
		transformed, normalBound, err := surfaceplace.CopySurface(f, xform)
		if err != nil {
			return nil, nil, nil, false, err
		}
		axialDelta := f.AxialDelta
		if delta > 0 {
			axialDelta = proofbound.AbsSumUpper(axialDelta, delta)
		}
		nf := topobuild.NewFace(alloc, topo.Face{
			Area:                f.Area,
			AreaBound:           mergedAreaBound(plan, f),
			Reversed:            f.Reversed,
			HeldPlanar:          f.HeldPlanar,
			DenotationMayDiffer: f.DenotationMayDiffer,
			InsetPlane:          f.InsetPlane,
			ChordAllow:          topo.ChordAllowUnder(f.ChordAllow, xform),
			AxialDelta:          axialDelta,
			HasAxialDelta:       f.HasAxialDelta,
			NormalBound:         normalBound,
			NormalRecord:        f.NormalRecord,
			Denoted:             f.DenotedUnder(xform),
			Surface:             transformed,
			CapRecord:           f.CapRecord.Under(xform),
			TruePlane:           f.TruePlane.Untagged(),
			Origins:             append([]provenance.Ref(nil), f.Origins...),
			Upstream:            slices.Clone(f.Upstream),
		})
		against := walks.Against(f.Body)
		for _, l := range f.Loops {
			coedges := make([]topo.CoEdge, len(l.CoEdges))
			for j, ce := range l.CoEdges {
				eb, err := edgeFor(ce.Edge)
				if err != nil {
					return nil, nil, nil, false, err
				}
				// The old edge's own (start, end) may run either the same
				// way as the canonical build's or opposite to it — a weld
				// pairs two free edges whose two operands typically walked
				// their shared rim in opposite senses — so the coedge's
				// forward flag is restated against the CANONICAL edge's own
				// direction rather than copied verbatim.
				oldStartClass := plan.Table.classOf(ce.Edge.Start)
				forward := ce.Forward
				if oldStartClass != eb.startClass {
					forward = !forward
				}
				at, forward := surfaceplace.MirrorUse(j, len(coedges), forward, eb.edge.Curve, mirrored)
				if against {
					at, forward = surfaceplace.BackUse(at, len(coedges), forward)
				}
				coedges[at] = topo.CoEdge{Edge: eb.edge, Forward: forward}
			}
			nf.Loops = append(nf.Loops, topobuild.NewLoop(alloc, topo.Loop{Outer: l.Outer, CoEdges: coedges}))
		}
		surfaceplace.MirrorSide(nf, xform)
		newFaces[i] = nf
	}
	return newFaces, classOf, welded, marked, nil
}

// mergedAreaBound is f's area bound widened by what a tolerance merge does to
// its polygon: moving each of its n vertices by at most d changes the area by at
// most d·P + n·d², P being the polygon's perimeter. A face no merge touched keeps
// its own bound.
func mergedAreaBound(plan *Plan, f *topo.Face) float64 {
	d, perimeter, n := 0.0, 0.0, 0
	for _, l := range f.Loops {
		for _, ce := range l.CoEdges {
			d = math.Max(d, plan.Merged[plan.Table.classOf(ce.Edge.Start)])
			d = math.Max(d, plan.Merged[plan.Table.classOf(ce.Edge.End)])
			perimeter = proofbound.AbsSumUpper(perimeter, ce.Edge.Length, ce.Edge.LengthBound)
			n++
		}
	}
	if d == 0 {
		return f.AreaBound
	}
	return proofbound.AbsSumUpper(f.AreaBound, proofbound.ProductUpper(d, perimeter),
		proofbound.ProductUpper(proofbound.ProductUpper(d, d), float64(n)))
}

// ReverseFaceOrientation reverses f's whole boundary walk in place: every
// loop's coedges are reordered back to front with their forward flag
// negated, and f.Reversed toggles with it — the outward side flips together
// with the walk that names it.
func ReverseFaceOrientation(f *topo.Face) {
	for _, l := range f.Loops {
		n := len(l.CoEdges)
		rev := make([]topo.CoEdge, n)
		for i, ce := range l.CoEdges {
			rev[n-1-i] = topo.CoEdge{Edge: ce.Edge, Forward: !ce.Forward}
		}
		l.CoEdges = rev
	}
	f.Reversed = !f.Reversed
}

func topology(faces []*topo.Face) stitchweld.Topology[*topo.Face, *topo.Edge] {
	btopo := stitchweld.Topology[*topo.Face, *topo.Edge]{
		Faces: faces, Uses: map[*topo.Face][]stitchweld.Use[*topo.Edge]{}, Adjacent: map[*topo.Edge][]*topo.Face{},
	}
	queue := append([]*topo.Face(nil), faces...)
	seen := map[*topo.Face]struct{}{}
	for len(queue) > 0 {
		f := queue[0]
		queue = queue[1:]
		if _, ok := seen[f]; ok {
			continue
		}
		seen[f] = struct{}{}
		var uses []stitchweld.Use[*topo.Edge]
		for _, l := range f.Loops {
			for _, ce := range l.CoEdges {
				uses = append(uses, stitchweld.Use[*topo.Edge]{Edge: ce.Edge, Forward: ce.Forward})
				adjacent := ce.Edge.Faces
				btopo.Adjacent[ce.Edge] = adjacent
				queue = append(queue, adjacent...)
			}
		}
		btopo.Uses[f] = uses
	}
	return btopo
}

// DeriveOrientation derives one consistent orientation across the
// welded set by walking every two-face edge and requiring the two adjacent
// faces to traverse it in opposite senses, flipping a whole face (never a
// single coedge) whenever its component's arbitrary root choice disagrees
// with it. A face reached twice with contradicting flips proves the
// component non-orientable — [decaderr.ErrDegenerate] (Table R row R7); the
// three-triangle Möbius fixture in apitest/stitch_test.go exercises exactly this
// path directly, on a hand-built face set, because Stitch's own public
// gates admit no way to reach a non-orientable assembly through the seam.
func DeriveOrientation(faces []*topo.Face) error {
	flip, ok := topology(faces).Orientation()
	if !ok {
		return fmt.Errorf(`%w: Stitch's welded set cannot be consistently oriented (agent-docs/surface-design.md Table R row R7)`, decaderr.ErrDegenerate)
	}
	for f, fl := range flip {
		if fl {
			ReverseFaceOrientation(f)
		}
	}
	return nil
}

// CheckClosure is agent-docs/surface-design.md §6.4's closure and manifold
// leg, the explicit directed-edge parity leg the reused loftmesh.LoftCrossingAudit
// alone does not run (correction 1): every edge must be adjacent to one or
// two faces, and a two-face edge must be traversed by exactly one forward
// and one backward coedge, with a coedge-use count that disagrees with the
// edge's own adjacent-face count also a violation. One face is an open
// boundary — Table C's first row, and never an error here. Three or more,
// or a disagreeing use count, is [decaderr.ErrDegenerate] (Table R row R7): three
// triangles sharing one edge would pass every pairwise contact test the
// crossing audit alone runs, which is exactly the gap this leg closes.
func CheckClosure(faces []*topo.Face) error {
	switch topology(faces).CheckClosure() {
	case stitchweld.ClosureOneFaceUses:
		return fmt.Errorf(`%w: a stitched edge's coedge-use count disagrees with its one adjacent face (agent-docs/surface-design.md Table R row R7)`, decaderr.ErrDegenerate)
	case stitchweld.ClosureTwoFaceParity:
		return fmt.Errorf(`%w: a stitched edge is not traversed by exactly one forward and one backward coedge (agent-docs/surface-design.md Table R row R7)`, decaderr.ErrDegenerate)
	case stitchweld.ClosureTooManyFaces:
		return fmt.Errorf(`%w: a stitched edge is adjacent to more than two faces (agent-docs/surface-design.md Table R row R7)`, decaderr.ErrDegenerate)
	}
	return nil
}

// Only closed assemblies need the complete inset proof.
func closureFlags(faces []*topo.Face) (open, inset bool) {
	for _, f := range faces {
		inset = inset || f.InsetPlane
		for _, l := range f.Loops {
			for _, ce := range l.CoEdges {
				if len(ce.Edge.Faces) == 1 {
					return true, false
				}
			}
		}
	}
	return false, inset
}

// FaceLumpsProvenSeparate compares connected-face components using each
// distinct vertex's held position and proven bound. A touching or nested pair
// cannot prove separation (agent-docs/surface-design.md Table C/R20).
func FaceLumpsProvenSeparate(components [][]*topo.Face) bool {
	return stitchbounds.LumpsProvenSeparate(components,
		func(f *topo.Face, visit func(*topo.Vertex)) {
			for _, l := range f.Loops {
				for _, ce := range l.CoEdges {
					visit(ce.Edge.Start)
					visit(ce.Edge.End)
				}
			}
		},
		func(v *topo.Vertex) (r3.Vec, float64, bool) {
			if v == nil {
				return r3.Vec{}, 0, false
			}
			return v.Position, v.Bound.Base(), true
		})
}

// placedPlanarFacets names the rest-pose triangles using the placed
// vertices. TriangulateFaces reads the winding of each rebuilt face.
func placedPlanarFacets(plan *Plan, classOf map[*topo.Vertex]int, faces []*topo.Face) map[*topo.Face][][3]*topo.Vertex {
	verts := make([]*topo.Vertex, len(plan.Table.Vertices))
	for vertex, class := range classOf {
		verts[class] = vertex
	}
	kept := make(map[*topo.Face][][3]*topo.Vertex, len(faces))
	for _, t := range plan.planarFacets {
		a, b, c := t.corners[0], t.corners[1], t.corners[2]
		f := faces[t.face]
		kept[f] = append(kept[f], [3]*topo.Vertex{verts[a], verts[b], verts[c]})
	}
	return kept
}

// TriangulateFaces triangulates each planar face in its own plane
// frame through triangulate.go's existing cap triangulator and maps every
// resulting index back through the shared vertex table (agent-docs/surface-design.md
// §6.4): ear clipping mints no new point, so no coordinate enters that the
// body does not already hold, and the plane-local projection may round the
// CHOICE of triangulation but the crossing audit that follows runs on the
// exact 3D coordinates the table already carries — never on a
// re-approximated one.
//
// It returns the LIVE face each returned triangle belongs to, parallel to
// the triangle set, so a caller that must attribute a triangle to its face
// (internal/stitchtess/stitch.go) reads it back directly rather than reconstructing
// the mapping afterward — Payload.Faces holds only the retired
// operand faces, and a stitched body's faces carry no per-body-unique role
// to recover it from either (agent-docs/tessellation-design.md §4).
//
// A face in kept takes those triangles, wound along its walk, and is not clipped. kept may be nil.
func TriangulateFaces(ctx context.Context, faces []*topo.Face, classOf map[*topo.Vertex]int,
	kept map[*topo.Face][][3]*topo.Vertex) ([][3]int, []*topo.Face, error) {
	var tris [][3]int
	var triFaces []*topo.Face
	budget := proofbound.NewWorkBudget(ctx)
	for _, f := range faces {
		if err := ctx.Err(); err != nil {
			return nil, nil, err
		}
		if own, ok := kept[f]; ok {
			turned, err := againstWalk(budget, own, f)
			if err != nil {
				return nil, nil, err
			}
			for _, t := range own {
				if err := budget.Step(); err != nil {
					return nil, nil, err
				}
				a, b, c := classOf[t[0]], classOf[t[1]], classOf[t[2]]
				if turned {
					b, c = c, b
				}
				tris = append(tris, [3]int{a, b, c})
				triFaces = append(triFaces, f)
			}
			continue
		}
		pl, ok := f.Surface.(surfacegeom.Plane)
		if !ok {
			return nil, nil, fmt.Errorf(`%w: Stitch cannot triangulate a non-planar face`, decaderr.ErrUnsupported)
		}
		frame := pl.Frame
		var pts []sectionrecord.Point2
		var verts []*topo.Vertex
		loopIdx := make([][]int, len(f.Loops))
		for li, l := range f.Loops {
			idxs := make([]int, len(l.CoEdges))
			for i, ce := range l.CoEdges {
				v := topobuild.CoEdgeStart(ce)
				local := frame.ToLocal(v.Position)
				idxs[i] = len(pts)
				pts = append(pts, sectionrecord.Point2{U: local.X, V: local.Y})
				verts = append(verts, v)
			}
			loopIdx[li] = idxs
		}
		for li, l := range f.Loops {
			wantCCW := l.Outer
			isCCW := shoelace(pts, loopIdx[li]) > 0
			if wantCCW != isCCW {
				reverseIntSlice(loopIdx[li])
			}
		}
		tris2D, err := triangulation.Triangulate(ctx, slices.Clone(pts), loopIdx)
		if err != nil {
			return nil, nil, err
		}
		for _, t := range tris2D {
			a, b, c := classOf[verts[t[0]]], classOf[verts[t[1]]], classOf[verts[t[2]]]
			if f.Reversed {
				b, c = c, b
			}
			tris = append(tris, [3]int{a, b, c})
			triFaces = append(triFaces, f)
		}
	}
	return tris, triFaces, nil
}

// shoelace returns twice the signed area of the polygon idx walks over pts —
// its sign alone is what TriangulateFaces reads, to decide whether a
// loop's stored walk is counter-clockwise in the face's own local frame.
func shoelace(pts []sectionrecord.Point2, idx []int) float64 {
	n := len(idx)
	sum := 0.0
	for i := range n {
		a := pts[idx[i]]
		b := pts[idx[(i+1)%n]]
		sum += a.U*b.V - b.U*a.V
	}
	return sum
}

func reverseIntSlice(s []int) {
	for i, j := 0, len(s)-1; i < j; i, j = i+1, j-1 {
		s[i], s[j] = s[j], s[i]
	}
}

// fixWeldedEdgeConvexity computes IsConvex for every newly welded edge from
// its two adjacent faces' own outward normals, rather than carrying over
// either original operand's now-meaningless walk-based flag: a welded edge
// is a genuine interior junction between two independently built faces, and
// topology.go's own doc comment on Edge.IsConvex states that a junction
// edge's convexity IS the material dihedral angle. The dihedral is computed
// only where both adjacent faces are Plane; a welded circular edge, or any
// edge with a non-Plane face, keeps the flag it had. It
// must run AFTER any global orientation-sign fix, since that fix can invert
// which side either face calls outward.
func fixWeldedEdgeConvexity(welded map[*topo.Edge]struct{}) {
	for e := range welded {
		if len(e.Faces) != 2 {
			continue
		}
		var fwd, bwd *topo.Face
		for _, f := range e.Faces {
			dir, ok := f.CoEdgeDirection(e)
			if !ok {
				continue
			}
			if dir {
				fwd = f
			} else {
				bwd = f
			}
		}
		if fwd == nil || bwd == nil {
			continue
		}
		pa, okA := fwd.Surface.(surfacegeom.Plane)
		pb, okB := bwd.Surface.(surfacegeom.Plane)
		if !okA || !okB {
			continue
		}
		na := pa.Frame.N()
		if fwd.Reversed {
			na = na.Scale(-1)
		}
		nb := pb.Frame.N()
		if bwd.Reversed {
			nb = nb.Scale(-1)
		}
		d := e.End.Position.Sub(e.Start.Position)
		e.Convex, e.Tangent = survey2d.LeftTurn(na.Cross(nb).Dot(d), na.Dot(nb), na.Len()*nb.Len()*d.Len())
	}
}

// bounds publishes the assembled body's box as the union of every operand's own
// already-proven box, carried through xform by its 8 corners — a valid
// enclosing box under any rigid motion, since the image of a box's convex hull
// under an affine map is the convex hull of the transformed corners. This is
// sound for a curved operand exactly as it is for a planar one, because it
// reuses each operand's OWN extent proof rather than re-deriving one from
// vertices alone, which would understate a curved wall's true box. The ends stay
// the operands' own. The published Bound is the placement's own rounding, of the
// vertices (delta) or of the box's corners, plus what can part an end from the
// true one before the placement — the widest operand bound and the weld's
// largest move — carried through xform.
func bounds(srcFaces []*topo.Face, xform r3.Transform, delta, merged float64) (measurement.Box, error) {
	bodies := topobuild.OperandBodies(srcFaces)
	if len(bodies) == 0 {
		return measurement.Box{}, fmt.Errorf(`%w: Stitch has no operand geometry to bound`, decaderr.ErrDegenerate)
	}
	boxes := make([]measurement.Box, len(bodies))
	for i, b := range bodies {
		boxes[i] = topo.HeldBox(b)
	}
	box, ok := stitchbounds.PlacedBox(xform, boxes, merged, delta)
	if !ok {
		return measurement.Box{}, fmt.Errorf(`%w: a placed stitch bound is not representable`, decaderr.ErrUnsupported)
	}
	return box, nil
}

// insetBoundaries compares each face's signed triangle boundary to its own
// walk, including the caps' holes. The matched corners move together, so
// every interior edge still cancels at the exact corners. There each wall
// and cap is planar and the signed sum depends only on that boundary.
// The accumulator charges the motion of every triangle by massDelta.
func insetBoundaries(budget *proofbound.WorkBudget, faces []*topo.Face, tris [][3]int, owners []*topo.Face, classes map[*topo.Vertex]int) error {
	if err := budget.Err(); err != nil {
		return err
	}
	// Three sides per triangle, 48 coedges in ten tube faces. Charge
	// each insertion and both directed entries the final scan can read.
	if err := budget.SpendWork(3 * (3*uint64(len(tris)) + 48)); err != nil {
		return err
	}
	type side struct {
		face *topo.Face
		a, b int
	}
	net := map[side]int{}
	add := func(f *topo.Face, a, b int) {
		net[side{f, a, b}]++
		net[side{f, b, a}]--
	}
	for i, t := range tris {
		for j := range t {
			add(owners[i], t[j], t[(j+1)%3])
		}
	}
	for _, f := range faces {
		for _, l := range f.Loops {
			for _, use := range l.CoEdges {
				add(f, classes[topobuild.CoEdgeEnd(use)], classes[topobuild.CoEdgeStart(use)])
			}
		}
	}
	for _, n := range net {
		if n != 0 {
			if err := budget.Err(); err != nil {
				return err
			}
			return fmt.Errorf(`%w: the triangles do not follow the inset tube's face boundaries`, decaderr.ErrUnsupported)
		}
	}
	return budget.Err()
}
