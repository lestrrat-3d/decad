package planarpose

import (
	"context"
	"errors"
	"math"
	"sync/atomic"

	vocab "github.com/lestrrat-3d/decad/report"

	"github.com/lestrrat-3d/decad/internal/coilshell"
	"github.com/lestrrat-3d/decad/internal/contactround"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/pair/planar"
	"github.com/lestrrat-3d/decad/internal/planarband"
	"github.com/lestrrat-3d/decad/internal/planarsnapshot"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/selectorquery"
	"github.com/lestrrat-3d/decad/internal/stitchrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/verifiedmesh"
	"github.com/lestrrat-3d/r3"
)

// This file admits exact planar solids to the general pair relation of
// agent-docs/multibody-dynamics-design.md §9.1 and caches each body's §9.2
// convexity certificate. internal/pair decides the relation over the exact
// snapshots built here, and internal/planarband publishes the contact report
// from it; this file owns admission, the snapshots and the certificate cache.
// A body whose held mesh is exact but stands for a true boundary up to a
// positive displacement δ is admitted too; internal/planarband applies
// §10.4's band rule to the held relation.

// heldMeshChord is the chord tolerance an all-planar held-mesh body is
// tessellated at. Nothing on an all-planar body is chorded, so the value only
// keys the body's tessellation cache.
const heldMeshChord = 1.0

// ClassifyExactPair decides the pair through the exact planar kernel
// when both bodies are admitted. It reports false, leaving report untouched,
// when either body is not, or when the planar relation passes its work limit
// (planar.ErrWorkLimit), a pair too fine for the exact kernel to decide.
func ClassifyExactPair(ctx context.Context, mesher verifiedmesh.Mesher, report *contactReport) (bool, error) {
	return classifyPair(ctx, mesher, report, SolidAtPose)
}

// ClassifyHeldPair is ClassifyExactPair over HeldSolidAtPose, for a pair
// every exact path left undecided. It reports false when neither body needs
// HeldSolidAtPose's added admissions, since ClassifyExactPair then already gave this
// pair's answer.
func ClassifyHeldPair(ctx context.Context, mesher verifiedmesh.Mesher, report *contactReport) (bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	chord := report.Request.HeldChord.Base()
	needA, err := needsHeld(ctx, budget, mesher, report.A, chord)
	if err != nil {
		return false, err
	}
	needB, err := needsHeld(ctx, budget, mesher, report.B, chord)
	if err != nil || (!needA && !needB) {
		return false, err
	}
	return classifyPair(ctx, mesher, report, HeldSolidAtPose)
}

// solidReader is SolidAtPose's signature, which HeldSolidAtPose shares.
type solidReader func(context.Context, *proofbound.WorkBudget, verifiedmesh.Mesher, *topo.Body, r3.Transform,
	float64) (planar.PlanarSolid, proofarith.Dyadic, bool, error)

func classifyPair(ctx context.Context, mesher verifiedmesh.Mesher, report *contactReport, solidAt solidReader) (bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	if err := budget.Err(); err != nil {
		return false, err
	}
	chord := report.Request.HeldChord.Base()
	a, deltaA, okA, err := solidAt(ctx, budget, mesher, report.A, report.PoseA, chord)
	if err != nil || !okA {
		return false, err
	}
	b, deltaB, okB, err := solidAt(ctx, budget, mesher, report.B, report.PoseB, chord)
	if err != nil || !okB {
		return false, err
	}
	hint := hintOf(report.A, report.B)
	result, err := planar.ClassifyPlanarHinted(&a, &b, hint, budget.Step)
	if errors.Is(err, planar.ErrWorkLimit) {
		return false, nil
	}
	if err != nil {
		return false, err
	}
	if result.Nearest != (planar.PlanarHint{}) && result.Nearest != hint {
		report.A.PlanarHints.Store(report.B, result.Nearest)
	}
	read := &planarband.Reading{}
	locals := [2]planarband.Local{localSide(report.A, report.PoseA), localSide(report.B, report.PoseB)}
	if err := planarband.Publish(ctx, budget, report, result, &a, &b, deltaA, deltaB, locals,
		Convexity{Chord: chord, Mesher: mesher}, read); err != nil {
		return false, err
	}
	if err := readSurfaces(ctx, budget, mesher, report, result, [2]*planar.PlanarSolid{&a, &b},
		[2]proofarith.Dyadic{deltaA, deltaB}, locals, read); err != nil {
		return false, err
	}
	return true, budget.Err()
}

// readSurfaces publishes a static query's band or undecided answer again with each faceted body's δ read as the distance
// between its surfaces (facetedrecord.SurfaceDelta), where that is less than the δ of its facets
// (agent-docs/multibody-dynamics-design.md §10.4, "Surface distance"). That distance may be to another face, so an
// answer with a manifold stays, and the new one replaces the old only where it has no manifold either, is Separated or
// Band, and states no wider a gap bound. The patch figures of locals hold beside it: a body's near figure is the
// smaller of that distance and the one its near patches give.
func readSurfaces(ctx context.Context, budget *proofbound.WorkBudget, mesher verifiedmesh.Mesher, report *contactReport,
	result planar.PlanarResult, solids [2]*planar.PlanarSolid, deltas [2]proofarith.Dyadic,
	locals [2]planarband.Local, read *planarband.Reading) error {
	if !planarband.Static(ctx) || report.Manifold != nil ||
		report.Relation != vocab.ContactBand && report.Relation != vocab.ContactUndecided {
		return nil
	}
	near, less := deltas, false
	for k, body := range [2]*topo.Body{report.A, report.B} {
		if _, ok := body.Payload.(facetedrecord.Payload); !ok || body.Wide != nil || deltas[k].Sign() <= 0 {
			continue
		}
		settled, _, err := facetedrecord.Settled(ctx, body)
		if err != nil {
			return err
		}
		bound, ok, err := facetedrecord.SurfaceDelta(ctx, body, settled.MeshBound)
		if err != nil {
			return err
		}
		if ok {
			pose := [2]r3.Transform{report.PoseA, report.PoseB}[k]
			near[k], less = proofarith.DyMul(proofarith.MustDyOf(bound), planarsnapshot.PoseScale(pose)), true
		}
	}
	if !less {
		return nil
	}
	again := *report
	if err := planarband.Publish(ctx, budget, &again, result, solids[0], solids[1], near[0], near[1], locals,
		Convexity{Chord: report.Request.HeldChord.Base(), Mesher: mesher}, read); err != nil {
		return err
	}
	if again.Manifold != nil || again.Relation != vocab.ContactSeparated && again.Relation != vocab.ContactBand ||
		report.Gap != nil && again.Gap.Bound.Base() > report.Gap.Bound.Base() {
		return nil
	}
	*report = again
	return nil
}

// hintOf returns the nearest candidate pair the last exact planar
// relation of a, as the first solid, against b found, or the zero hint. A
// hint never changes a relation (planar.ClassifyPlanarHinted), so one left by a
// pose far from this one, or by a snapshot at another chord, only costs time.
func hintOf(a, b *topo.Body) planar.PlanarHint {
	stored, _ := a.PlanarHints.Load(b)
	hint, _ := stored.(planar.PlanarHint)
	return hint
}

// Convexity reads §9.2 certificates for internal/planarband: Chord is the chord,
// in millimetres, a held mesh with a curved face is read at, and Mesher
// supplies the held mesh.
type Convexity struct {
	Chord  float64
	Mesher verifiedmesh.Mesher
}

// Convex returns the body's cached §9.2 certificate, computing it at the
// identity pose on first use. A canceled computation caches nothing. A
// positive-displacement body's certificate is its held mesh's, read at the
// chord when that mesh has a curved face. It stays in the root package
// because its snapshot (snapshotOf) dispatches on the root payload
// types and tessellates the body.
func (c Convexity) Convex(ctx context.Context, budget *proofbound.WorkBudget, b *topo.Body) (bool, error) {
	bits := math.Float64bits(c.Chord)
	if entry := b.PlanarConvexity.Load(); entry != nil && (entry.ChordFree || entry.ChordBits == bits) {
		return entry.Convex, nil
	}
	snapshot, err := snapshotOf(ctx, budget, c.Mesher, b, c.Chord)
	if err != nil || !snapshot.OK {
		return false, err
	}
	solid, ok, err := planarsnapshot.Place(budget, snapshot, r3.Identity())
	if err != nil || !ok {
		return false, err
	}
	convex, err := planar.PlanarConvex(&solid, budget.Step)
	if err != nil {
		return false, err
	}
	b.PlanarConvexity.Store(&planarsnapshot.ConvexityEntry{ChordBits: bits, ChordFree: snapshot.ChordFree, Convex: convex})
	return convex, nil
}

// SolidAtPose builds the exact held boundary of an admitted planar
// solid under a query pose (§9): a prism whose section is all whole LineSeg
// edges with zero deltas, a zero-bound faceted Boolean, either directly or
// through its saved exact mesh and a translation-only placement, or a closed
// all-planar stitched solid welded at the identity with every vertex bound
// zero. Every vertex is the exact dyadic image of recorded coordinates under
// the recorded placement and the pose; nothing is read from a rounded
// transient body.
//
// §10.4 admits held meshes whose true boundary lies within a positive
// two-sided displacement δ of them: a positive-bound faceted Boolean, read
// off its payload with δ its mesh bound, a placed or certificate-welded
// stitched solid, read off its triangle set with δ its largest vertex bound,
// and every other solid payload without an exact contact family of its own,
// read off its VerifyAll tessellation with δ that mesh's Bound
// (heldMeshSolid), a body with a curved face at chord. The
// returned displacement is δ at the query pose: the body-frame figure times
// an upper bound on the pose's stretch (planarsnapshot.PoseScale). It is zero for an
// exact body.
//
// The snapshot at the identity pose is built once per body and chord and
// cached on the body with its triangles' combinatorial audit
// (snapshotOf); each call maps its vertices through the pose and audits
// the coordinate half (placeSnapshot), except that a call at the identity
// pose reuses a held placement at the same charge, so the cache changes no
// outcome.
func SolidAtPose(ctx context.Context, budget *proofbound.WorkBudget, mesher verifiedmesh.Mesher, b *topo.Body,
	pose r3.Transform, chord float64) (planar.PlanarSolid, proofarith.Dyadic, bool, error) {
	none := proofarith.DyZero()
	if b == nil || !b.Solid || b.Kind != topo.BodySolid || !planarsnapshot.PositiveAffine(pose) {
		return planar.PlanarSolid{}, none, false, nil
	}
	snapshot, err := snapshotOf(ctx, budget, mesher, b, chord)
	if err != nil || !snapshot.OK {
		return planar.PlanarSolid{}, none, false, err
	}
	return placeSnapshot(budget, snapshot, pose)
}

// HeldSolidAtPose is SolidAtPose with two more admissions, for a pair every
// exact path left undecided: a solid prism SolidAtPose refuses (a section with
// an arc or a spline edge, a source cylinder included, or a displaced
// section) and a source ball are read off their VerifyAll tessellation at
// chord, with that mesh's Bound as δ, as heldMeshSolid reads every payload
// without an exact family. That snapshot is cached apart (topo.Body.HeldSnapshot), so SolidAtPose and
// the exact paths that run first keep their admission and their Exact rows.
func HeldSolidAtPose(ctx context.Context, budget *proofbound.WorkBudget, mesher verifiedmesh.Mesher, b *topo.Body,
	pose r3.Transform, chord float64) (planar.PlanarSolid, proofarith.Dyadic, bool, error) {
	solid, delta, ok, err := SolidAtPose(ctx, budget, mesher, b, pose, chord)
	if err != nil || ok {
		return solid, delta, ok, err
	}
	need, err := needsHeld(ctx, budget, mesher, b, chord)
	if err != nil || !need || !planarsnapshot.PositiveAffine(pose) {
		return planar.PlanarSolid{}, proofarith.DyZero(), false, err
	}
	snapshot, err := cachedSnapshot(budget, &b.HeldSnapshot, chord, func(entry *planarsnapshot.SnapshotEntry) error {
		var err error
		entry.Solid, entry.Delta, entry.OK, entry.ChordFree, err = meshSolid(ctx, budget, mesher, b, chord)
		return err
	})
	if err != nil || !snapshot.OK {
		return planar.PlanarSolid{}, proofarith.DyZero(), false, err
	}
	return placeSnapshot(budget, snapshot, pose)
}

// BallSolidAtPose is SolidAtPose that also reads a source ball off its mesh,
// for a caller with no exact path for a ball left to try: the exact sphere arms
// of contact and sweep have answered or not applied before it runs.
func BallSolidAtPose(ctx context.Context, budget *proofbound.WorkBudget, mesher verifiedmesh.Mesher, b *topo.Body,
	pose r3.Transform, chord float64) (planar.PlanarSolid, proofarith.Dyadic, bool, error) {
	if _, ball := contactround.SphereRecord(b); ball {
		return HeldSolidAtPose(ctx, budget, mesher, b, pose, chord)
	}
	return SolidAtPose(ctx, budget, mesher, b, pose, chord)
}

// needsHeld reports whether b is a body HeldSolidAtPose adds: a source ball, or
// a solid prism SolidAtPose refuses at chord.
func needsHeld(ctx context.Context, budget *proofbound.WorkBudget, mesher verifiedmesh.Mesher, b *topo.Body,
	chord float64) (bool, error) {
	if !b.Solid || b.Kind != topo.BodySolid {
		return false, nil
	}
	if _, ball := contactround.SphereRecord(b); ball {
		return true, nil
	}
	if _, prism := b.Payload.(prismrecord.Payload); !prism {
		return false, nil
	}
	snapshot, err := snapshotOf(ctx, budget, mesher, b, chord)
	if err != nil {
		return false, err
	}
	return !snapshot.OK, nil
}

// HasCurvedFace reports whether b carries a face a zero chord cannot read:
// a non-planar face not held planar.
func HasCurvedFace(b *topo.Body) bool {
	for _, face := range topobuild.Faces(b) {
		if face.Surface.Kind() != surfacegeom.KindPlane && !face.HeldPlanar {
			return true
		}
	}
	return false
}

// placeSnapshot maps an admitted snapshot through pose, scaling its
// displacement by the pose's stretch. At the identity pose callers share the
// copy an earlier one still holds (planarsnapshot.PlaceIdentity), so a solid
// read here must not be written.
func placeSnapshot(budget *proofbound.WorkBudget, snapshot *planarsnapshot.SnapshotEntry,
	pose r3.Transform) (planar.PlanarSolid, proofarith.Dyadic, bool, error) {
	var solid planar.PlanarSolid
	var ok bool
	var err error
	if pose == r3.Identity() {
		solid, ok, err = planarsnapshot.PlaceIdentity(budget, snapshot)
	} else {
		solid, ok, err = planarsnapshot.Place(budget, snapshot, pose)
	}
	if err != nil || !ok {
		return planar.PlanarSolid{}, proofarith.DyZero(), false, err
	}
	delta := snapshot.Delta
	if delta.Sign() > 0 {
		delta = proofarith.DyMul(delta, planarsnapshot.PoseScale(pose))
	}
	return solid, delta, true, nil
}

// snapshotOf returns the body's exact snapshot at the identity query
// pose for chord, building and caching it on a miss. An error (cancellation,
// an exhausted budget) caches nothing; a refusal is cached like a snapshot,
// since it reads nothing but the body and the chord.
func snapshotOf(ctx context.Context, budget *proofbound.WorkBudget, mesher verifiedmesh.Mesher, b *topo.Body, chord float64) (*planarsnapshot.SnapshotEntry, error) {
	return cachedSnapshot(budget, &b.PlanarSnapshot, chord, func(entry *planarsnapshot.SnapshotEntry) error {
		return buildSnapshot(ctx, budget, mesher, b, chord, entry)
	})
}

// cachedSnapshot returns slot's entry for chord, building it with build and
// auditing its topology on a miss, as snapshotOf documents.
func cachedSnapshot(budget *proofbound.WorkBudget, slot *atomic.Pointer[planarsnapshot.SnapshotEntry], chord float64,
	build func(*planarsnapshot.SnapshotEntry) error) (*planarsnapshot.SnapshotEntry, error) {
	bits := math.Float64bits(chord)
	if entry := slot.Load(); entry != nil && entry.ServesChord(bits) {
		return entry, nil
	}
	entry := &planarsnapshot.SnapshotEntry{ChordBits: bits, ChordFree: true, Delta: proofarith.DyZero()}
	err := build(entry)
	if err != nil {
		return nil, err
	}
	if entry.OK {
		entry.Topology, entry.OK, err = planar.NewPlanarTopology(len(entry.Solid.Verts), entry.Solid.Tris, budget.Step)
		if err != nil {
			return nil, err
		}
	}
	if !entry.OK {
		entry.Solid, entry.Delta = planar.PlanarSolid{}, proofarith.DyZero()
	}
	slot.Store(entry)
	return entry, nil
}

// buildSnapshot fills entry with b's snapshot by payload class.
func buildSnapshot(ctx context.Context, budget *proofbound.WorkBudget, mesher verifiedmesh.Mesher, b *topo.Body,
	chord float64, entry *planarsnapshot.SnapshotEntry) error {
	var err error
	switch payload := b.Payload.(type) {
	case prismrecord.Payload:
		entry.Solid, entry.OK, err = planarband.PrismSolid(ctx, budget, payload, prismFaceIndex(b))
	case facetedrecord.Payload:
		base := payload.MeshBound
		if payload, _, err = facetedrecord.Settled(ctx, b); err != nil {
			return err
		}
		entry.Solid, entry.Delta, entry.OK, err = planarband.FacetedSolid(budget, payload)
		if err == nil && entry.OK && entry.Delta.Sign() > 0 && payload.MeshBound > base {
			entry.Local = localBounds(ctx, b, base)
		}
	case stitchrecord.Payload:
		entry.Solid, entry.Delta, entry.OK, err = stitchSolid(budget, b, payload)
	case coilshell.Payload:
		entry.Solid, entry.Delta, entry.OK, err = coilSolid(ctx, budget, b, payload)
	default:
		entry.Solid, entry.Delta, entry.OK, entry.ChordFree, err = heldMeshSolid(ctx, budget, mesher, b, chord)
	}
	return err
}

// localBounds lists where b's patches wider than base, its facets' own bound, lie. It is nil where a patch is missing from
// the list or has no finite bound, so that only the whole-body figure holds. facetedrecord.Settled has read the patches.
func localBounds(ctx context.Context, b *topo.Body, base float64) *planarsnapshot.LocalBounds {
	if b.Wide != nil || topo.PartialSurface(b.SurfaceChecks()) || !measurement.FiniteValues(base) || base < 0 {
		return nil
	}
	patches, ok := topo.StatedPatches(ctx, b.SurfaceChecks())
	if !ok {
		return nil
	}
	local := &planarsnapshot.LocalBounds{Base: proofarith.MustDyOf(base)}
	for _, p := range patches {
		if !measurement.FiniteValues(p.Radius, p.Bound) || !proofbound.FiniteVec(p.A) || !proofbound.FiniteVec(p.B) {
			return nil
		}
		if p.Bound > base {
			local.Patches = append(local.Patches, planarsnapshot.LocalPatch{A: proofarith.DyVec(p.A), B: proofarith.DyVec(p.B),
				Reach: proofarith.MustDyOf(p.Radius), Bound: proofarith.MustDyOf(p.Bound)})
		}
	}
	return local
}

// localSide is b's side of §10.4's local reading at pose, zero where b has one displacement everywhere.
func localSide(b *topo.Body, pose r3.Transform) planarband.Local {
	entry := b.PlanarSnapshot.Load()
	if entry == nil || entry.Local == nil {
		return planarband.Local{}
	}
	return planarband.Local{Bounds: entry.Local, Pose: pose}
}

// prismFaceIndex maps a prism face's provenance role to its index in the
// body's Faces order, the roles evalPrism gives its caps and side walls.
func prismFaceIndex(b *topo.Body) map[string]int {
	faces := topobuild.Faces(b)
	faceRoles := make([][]string, len(faces))
	for i, face := range faces {
		for _, origin := range face.Origins {
			faceRoles[i] = append(faceRoles[i], origin.Role)
		}
	}
	return selectorquery.RoleIndex(faceRoles)
}

// stitchSolid reads a closed all-planar stitched solid off its own
// audited triangle set (§9). Stitch records Tris, TriFaces and VertBound only
// for an all-planar weld, so a curved or mixed stitch (nil Tris) is not
// admitted. The caller has settled the body's checks, the crossing audit among
// them (topo.SettleHeldChecks). SolidAtPose has already refused an open sheet, which is
// not a solid. The vertices are the welded table's floats at the stitch's
// placement, TriFaces names each triangle's live face, and a face missing
// from topobuild.Faces(b) leaves the snapshot's face map unset.
//
// The displacement is the largest per-vertex weld bound, and at least the
// placement rounding Delta. Each VertBound entry is the bound vertexForClass
// stamps on its live Vertex, the weld class bound with Delta already added,
// and every held triangle point is a convex combination of its corners, so
// no true boundary point lies farther than that bound from the held mesh. It
// is zero for a weld built at the identity whose every class is zero-bound,
// which is then an exact §9 body.
func stitchSolid(budget *proofbound.WorkBudget, b *topo.Body, sp stitchrecord.Payload) (planar.PlanarSolid, proofarith.Dyadic, bool, error) {
	none := proofarith.DyZero()
	if sp.Audit == nil || len(sp.Tris) == 0 || len(sp.TriFaces) != len(sp.Tris) ||
		len(sp.VertBound) != len(sp.Verts) || !measurement.FiniteValues(sp.Delta) || sp.Delta < 0 {
		return planar.PlanarSolid{}, none, false, nil
	}
	displacement := sp.Delta
	for _, bound := range sp.VertBound {
		if !measurement.FiniteValues(bound) || bound < 0 {
			return planar.PlanarSolid{}, none, false, nil
		}
		displacement = max(displacement, bound)
	}
	faces := topobuild.Faces(b)
	faceAt := make(map[*topo.Face]int, len(faces))
	for i, face := range faces {
		faceAt[face] = i
	}
	faceOf := make([]int, len(sp.Tris))
	for t, face := range sp.TriFaces {
		at, ok := faceAt[face]
		if !ok {
			faceOf = nil
			break
		}
		faceOf[t] = at
	}
	solid, ok, err := planarsnapshot.HeldSolid(budget, sp.Verts, sp.Tris, faceOf)
	if err != nil || !ok {
		return planar.PlanarSolid{}, none, false, err
	}
	return solid, proofarith.MustDyOf(displacement), true, nil
}

// coilSolid reads a coil off its held shell (agent-docs/helix-design.md Table
// CD row CD5). The shell is a closed all-triangle restatement of the body
// whose every vertex lies within its own β of the true boundary, so its
// displacement is the payload's delta, the same bound its mesh publishes. The
// restatement does not depend on a chord, so coilshell.Tessellate is asked at delta
// itself, the finest tolerance it serves, and the snapshot serves every
// chord. The wall's Faceted face is not planar, which is why this path does
// not go through heldMeshSolid: that arm refuses a curved body at the
// zero chord the planar arm reads.
func coilSolid(ctx context.Context, budget *proofbound.WorkBudget, b *topo.Body,
	cp coilshell.Payload) (planar.PlanarSolid, proofarith.Dyadic, bool, error) {
	none := proofarith.DyZero()
	if !measurement.FiniteValues(cp.Delta) || cp.Delta < 0 {
		return planar.PlanarSolid{}, none, false, nil
	}
	mesh, err := coilshell.Tessellate(ctx, b, cp, cp.Delta, false)
	if err == nil {
		err = topo.SettleHeldChecks(ctx, b)
	}
	if err != nil {
		if ctxErr := ctx.Err(); ctxErr != nil {
			return planar.PlanarSolid{}, none, false, ctxErr
		}
		return planar.PlanarSolid{}, none, false, nil
	}
	faces := topobuild.Faces(b)
	faceAt := make(map[*topo.Face]int, len(faces))
	for i, face := range faces {
		faceAt[face] = i
	}
	faceOf := make([]int, len(mesh.Triangles))
	for t, face := range mesh.Source {
		at, ok := faceAt[face]
		if !ok {
			return planar.PlanarSolid{}, none, false, nil
		}
		faceOf[t] = at
	}
	solid, ok, err := planarsnapshot.HeldSolid(budget, mesh.Vertices, mesh.Triangles, faceOf)
	if err != nil || !ok {
		return planar.PlanarSolid{}, none, false, err
	}
	return solid, proofarith.MustDyOf(cp.Delta), true, nil
}

// heldMeshSolid reads a solid payload without an exact contact family
// of its own (a cap-loop chamfer, a cup, a loft, a sweep, a general revolve)
// off its VerifyAll tessellation, the body's own held mesh at its placement,
// and returns that mesh's Bound as its displacement δ, the two-sided
// displacement between the mesh and the true boundary
// (agent-docs/multibody-dynamics-design.md §10.4). A body whose every face is
// planar is read at heldMeshChord, which chords nothing, and its snapshot
// serves every chord (chordFree); a body with a curved face is read at chord,
// and a zero chord admits none. A source sphere or cylinder keeps its exact
// path and is not admitted here (HeldSolidAtPose reads one after those paths), nor is a body the tessellator refuses or
// whose mesh names a face the body does not carry.
func heldMeshSolid(ctx context.Context, budget *proofbound.WorkBudget, mesher verifiedmesh.Mesher, b *topo.Body,
	chord float64) (planar.PlanarSolid, proofarith.Dyadic, bool, bool, error) {
	none := proofarith.DyZero()
	if _, ok := contactround.SphereRecord(b); ok {
		return planar.PlanarSolid{}, none, false, true, nil
	}
	if _, ok := contactround.CylinderAtPose(b, r3.Identity()); ok {
		return planar.PlanarSolid{}, none, false, true, nil
	}
	return meshSolid(ctx, budget, mesher, b, chord)
}

// meshSolid reads b off its VerifyAll tessellation as heldMeshSolid
// documents, without the source sphere and cylinder exclusion.
func meshSolid(ctx context.Context, budget *proofbound.WorkBudget, mesher verifiedmesh.Mesher, b *topo.Body,
	chord float64) (planar.PlanarSolid, proofarith.Dyadic, bool, bool, error) {
	none := proofarith.DyZero()
	faces := topobuild.Faces(b)
	faceAt := make(map[*topo.Face]int, len(faces))
	tolerance, chordFree := heldMeshChord, true
	for i, face := range faces {
		if face.Surface.Kind() != surfacegeom.KindPlane && !face.HeldPlanar {
			tolerance, chordFree = chord, false
		}
		faceAt[face] = i
	}
	if !chordFree && tolerance <= 0 {
		return planar.PlanarSolid{}, none, false, false, nil
	}
	mesh, err := mesher.VerifyAll(ctx, b, tolerance)
	if err != nil {
		if ctxErr := ctx.Err(); ctxErr != nil {
			return planar.PlanarSolid{}, none, false, chordFree, ctxErr
		}
		if errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) {
			return planar.PlanarSolid{}, none, false, chordFree, err
		}
		return planar.PlanarSolid{}, none, false, chordFree, nil
	}
	surface, err := mesh.SurfaceBound(ctx)
	if err != nil {
		return planar.PlanarSolid{}, none, false, chordFree, err
	}
	if !mesh.BoundaryOK || !measurement.FiniteValues(surface) || surface < 0 ||
		len(mesh.Source) != len(mesh.Triangles) {
		return planar.PlanarSolid{}, none, false, chordFree, nil
	}
	faceOf := make([]int, len(mesh.Triangles))
	for t, face := range mesh.Source {
		at, ok := faceAt[face]
		if !ok {
			return planar.PlanarSolid{}, none, false, chordFree, nil
		}
		faceOf[t] = at
	}
	solid, ok, err := planarsnapshot.HeldSolid(budget, mesh.Vertices, mesh.Triangles, faceOf)
	if err != nil || !ok {
		return planar.PlanarSolid{}, none, false, chordFree, err
	}
	return solid, proofarith.MustDyOf(surface), true, chordFree, nil
}
