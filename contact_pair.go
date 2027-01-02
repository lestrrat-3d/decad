package decad

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/report"

	"github.com/lestrrat-3d/decad/internal/cavityrecord"
	"github.com/lestrrat-3d/decad/internal/contactpair"
	"github.com/lestrrat-3d/decad/internal/cutshape"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/planarband"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// ContactRequest states the maximum position and normal error a manifold may publish.
// SupportBand and HeldChord are nonnegative lengths; zero disables their
// respective approximate contact paths.
type ContactRequest = report.ContactRequest

// validateSupportBand admits the zero Value or a finite nonnegative Length.
func validateSupportBand(v units.Value) error {
	return validateNonnegativeLength(v, "support band")
}

// validateHeldChord admits the zero Value or a finite nonnegative Length.
func validateHeldChord(v units.Value) error {
	return validateNonnegativeLength(v, "held chord")
}

// validateNonnegativeLength admits the zero Value or a finite nonnegative
// Length, naming the field in its error.
func validateNonnegativeLength(v units.Value, name string) error {
	if v == (units.Value{}) {
		return nil
	}
	if v.Kind() != units.Length {
		return fmt.Errorf("%w: %s must be a Length", ErrUnitKind, name)
	}
	if !measurement.FiniteValues(v.Base()) {
		return fmt.Errorf("%w: %s is non-finite", ErrNotFinite, name)
	}
	if v.Base() < 0 {
		return fmt.Errorf("%w: %s must be nonnegative", ErrDegenerate, name)
	}
	return nil
}

// ContactRelation is the proven relation of the two complete occupied sets.
type ContactRelation = report.ContactRelation

const (
	ContactUndecided   = report.ContactUndecided
	ContactSeparated   = report.ContactSeparated
	ContactTouching    = report.ContactTouching
	ContactOverlapping = report.ContactOverlapping
	ContactBand        = report.ContactBand
)

const (
	ContactNoReason           = report.ContactNoReason
	ContactPayloadUnsupported = report.ContactPayloadUnsupported
	ContactNoGapProof         = report.ContactNoGapProof
	ContactNoNormalProof      = report.ContactNoNormalProof
	ContactAmbiguousFeature   = report.ContactAmbiguousFeature
	ContactPointTooCoarse     = report.ContactPointTooCoarse
	ContactNonConvex          = report.ContactNonConvex
)

// ContactReason explains an undecided relation or an absent manifold.
type ContactReason = report.ContactReason

type (
	// ContactFeature names an original topological feature.
	ContactFeature = report.ContactFeatureOf[*Face, *Edge, *Vertex]
	// ContactPoint bounds two boundary witnesses and their A-to-B normal.
	ContactPoint = report.ContactPointOf[*Face, *Edge, *Vertex]
	// ContactManifold is a deterministic reduction of the complete certified contact patch.
	ContactManifold = report.ContactManifoldOf[*Face, *Edge, *Vertex]
	// ContactReport is a read-only pair result at the two caller-supplied poses.
	ContactReport = report.ContactReportOf[*Body, *Face, *Edge, *Vertex]
)

// ContactPair proves the relation of two live solids at poses applied after
// their recorded placements. Bodies and the document are not changed.
// Source rectangular prisms have face manifolds at signed-axis poses and
// co-oriented oblique face touches. Opposed axis-normal oriented faces can
// publish a common interior witness. Other valid poses have relation proofs.
// Source semicircle spheres against boxes or each other also have relation
// and point-manifold proofs at signed-axis poses, or at proper rotating poses
// when the sphere center is the query origin. Sphere-pair center lines
// may be off-axis when their normal and witnesses meet the requested bounds.
// A full source cylinder, extruded or revolved, can prove an axial gap and
// disk-face contact against a containing box face. A vertical full circular
// source prism can also prove a horizontal sidewall gap and line contact.
// A faceted solid with an exact lower support certificate can prove lower
// support face contact or an axial gap
// against a source-box floor that strictly contains its support footprint.
// An exact source box's lower face survives a positive-bound Union when the
// other operand's certified lower bound is strictly above it. Other
// positive-bound faceted solids can prove a strict axial gap with their
// boundary displacement charged, but publish no contact manifold.
// An exactly orthogonal rotated source box can give a sphere a bounded point
// on one interior face.
// Two exact planar solids — prisms over whole LineSeg sections and
// zero-bound faceted Booleans — receive an exact relation proof at any pose
// with a positive determinant. When one is convex, a touch publishes its
// clipped face patches, edges and vertices inside a face, and edge
// crossings, and two convex bodies that overlap slightly publish the patch
// at depth. When neither body is convex, a touch whose every contact lies
// on one flat face of one body, the other body wholly on or in front of its
// plane, publishes the other body's corners strictly inside that face with
// its normal; any other touching or overlapping pair names
// ContactNonConvex. A positive-bound faceted Boolean, a displaced
// stitched solid, and every other solid without an exact contact family of
// its own (a cap-loop chamfer, a cup, a loft, a sweep, a general revolve) are
// admitted through their held meshes with the mesh's boundary displacement δ
// charged: an all-planar body is read at a chord that chords nothing, and a
// body with a curved face at the request's HeldChord, which must be positive.
// A held touch, or a held gap or depth within the summed δ, is ContactBand
// with Gap [−2δ, 2δ]. A held touch is narrower when one body stands clear of
// the other along a coordinate axis near the touch: with s < δ the other's
// rise past that body's lowest point, the width is the smaller of δ + s and
// twice the larger body's own displacement. [Document.SweepPair] keeps 2δ.
// A held gap within the summed δ is still Separated where each body's δ comes
// partly from surface patches far from the other body: the gap must exceed both
// bodies' own δ and the sum of what reaches from each to the other, which is
// then the charge. Sweeps and [Document.ProvePairSeparated] keep δ.
// Under a positive
// SupportBand an exact planar touch or shallow face overlap also publishes the
// support set: every vertex of the resting body within the band above a face
// plane of the other, its foot strictly inside that face, at its exact
// height; and an exact planar pair apart by at most the band is ContactBand
// with Gap [0 ± g], g its gap's upper end, publishing that set
// (agent-docs/multibody-dynamics-design.md §10.5).
// At identity query poses, the analytic clearance kernel can prove relations
// for other solids. Only its ruling touches publish a manifold: the two ends
// of a full source cylinder's ruling on a planar face or another cylinder.
// At other poses a full source cylinder lying along a signed-axis face of an
// exact planar body proves a touch or gap at a signed-axis pose, and at any
// other pose a gap, or a ContactBand whose width charges the pose basis's
// rounding, each with the two lowest rim points as its manifold.
// ContactPair runs no check left to [Document.Verify]. While either body carries
// one that Verify has not run, it proves no relation and returns ErrUnsupported.
// Once Verify has found one failing, it returns that check's own error unchanged.
// Both bodies must be non-nil, distinct, live members of d.
func (d *Document) ContactPair(ctx context.Context, a, b *Body, poseA, poseB r3.Transform,
	req ContactRequest) (*ContactReport, error) {
	ctx, release := d.queryContext(ctx)
	if release != nil {
		defer release()
	}
	found, err := d.contactNodes(ctx, a, b, poseA, poseB, req, true)
	if err != nil {
		return nil, err
	}
	return handleLift.Report(found), nil
}

// ProvePairSeparated reports whether an exact planar proof certifies a
// strictly positive gap between two posed solids. False means that the caller
// must use ContactPair or another complete relation check. It is also the
// answer while a body carries a check that no [Document.Verify] call has
// answered. Both bodies must be
// non-nil, distinct, live members of d.
func (d *Document) ProvePairSeparated(ctx context.Context, a, b *Body, poseA, poseB r3.Transform,
	req ContactRequest) (bool, error) {
	ctx, release := d.queryContext(ctx)
	if release != nil {
		defer release()
	}
	if a == b && a != nil {
		return false, fmt.Errorf("%w: contact requires distinct bodies", ErrDegenerate)
	}
	if err := d.requireMemberIn(ctx, a); err != nil {
		return false, err
	}
	if err := d.requireMemberIn(ctx, b); err != nil {
		return false, err
	}
	if !a.n.Solid || a.n.Kind != topo.BodySolid || !b.n.Solid || b.n.Kind != topo.BodySolid {
		return false, ErrNotSolid
	}
	if !poseA.IsValid() || !poseB.IsValid() {
		return false, fmt.Errorf("%w: contact pose is invalid", ErrDegenerate)
	}
	if req.PointResolution.Kind() != units.Length || req.NormalResolution.Kind() != units.Angle {
		return false, fmt.Errorf("%w: contact resolutions must be Length and Angle", ErrUnitKind)
	}
	if !measurement.FiniteValues(req.PointResolution.Base(), req.NormalResolution.Base()) {
		return false, fmt.Errorf("%w: contact resolutions are non-finite", ErrNotFinite)
	}
	if req.PointResolution.Base() <= 0 || req.NormalResolution.Base() <= 0 {
		return false, fmt.Errorf("%w: contact resolutions must be positive", ErrDegenerate)
	}
	if err := validateSupportBand(req.SupportBand); err != nil {
		return false, err
	}
	if err := validateHeldChord(req.HeldChord); err != nil {
		return false, err
	}
	if err := ctx.Err(); err != nil {
		return false, err
	}
	// The proof reads each held mesh as the solid's own boundary, which an
	// unanswered check has not established.
	nodeA, nodeB := provenNode(ctx, a), provenNode(ctx, b)
	passedA, err := topo.HeldChecksPassed(ctx, nodeA)
	if err != nil {
		return false, err
	}
	passedB, err := topo.HeldChecksPassed(ctx, nodeB)
	if err != nil || !passedA || !passedB {
		return false, err
	}
	proven := false
	if req.SupportBand != (units.Value{}) || !a.turned() && !b.turned() { // a turned record goes under no pose
		proven, err = contactpair.ProveSeparated(ctx, verifyAllMesher{}, nodeA, nodeB, poseA, poseB, req)
	}
	// A SupportBand is refused before any geometry is read, so no cavity mesh is built for it.
	if err != nil || proven || req.SupportBand != (units.Value{}) {
		return proven, err
	}
	meshA, meshB, ok, err := meshPair(ctx, a, b, req.HeldChord)
	if err != nil || !ok {
		return false, err
	}
	return contactpair.ProveSeparated(ctx, verifyAllMesher{}, meshA, meshB, poseA, poseB, req)
}

// meshPair returns a and b with each cavity record that meshReadCavity names replaced by its mesh Boolean, whose checks
// it runs: Verify of a cavity record reads the record and leaves them. The faceted floor proof reads that mesh and no
// record. ok is false where neither body is such a record with a mesh whose checks pass.
// A turned body is read as its mesh too. A prism cavity in a revolve whose sweep was stated as one turn keeps the record's answer, since building its mesh costs far more than the query.
// A record of several bent bars without a mesh at chord is replaced too (chordNode).
func meshPair(ctx context.Context, a, b *Body, chord units.Value) (*topo.Body, *topo.Body, bool, error) {
	var nodes [2]*topo.Body
	found := false
	for i, body := range [2]*Body{a, b} {
		o := body.proven(ctx)
		mesh, cavity := o, false
		if o.spare != nil && o.exactRunChamfer() {
			var err error
			if mesh, err = o.recipeMesh(ctx); err != nil {
				return nil, nil, false, err
			}
			cavity = mesh != o
		}
		if o.turned() {
			var err error
			if mesh, err = o.turnedMesh(ctx); err != nil {
				return nil, nil, false, err
			}
			cavity = mesh != o
		} else if meshReadCavity(o) {
			var err error
			if mesh, cavity, err = o.meshShape(ctx); err != nil {
				return nil, nil, false, err
			}
		}
		if cavity {
			if err := topo.SettleHeldChecks(topo.WithVerifying(ctx), ownNode(mesh)); err != nil {
				return nil, nil, false, ctx.Err() // a failed check leaves the record's answer
			}
			o, found = mesh, true
		}
		nodes[i] = ownNode(o)
		if o == body && body.severalPipes() {
			var err error
			if nodes[i], err = chordNode(ctx, body, chord); err != nil {
				return nil, nil, false, err
			}
			found = found || nodes[i] != ownNode(body)
		}
	}
	return nodes[0], nodes[1], found, nil
}

// readsMeshAlone reports that a contact or sweep query on a and b takes the answer of their meshes (meshPair) where there
// are any: one is a torus cavity, or is turned, and a turned record goes under no pose (Body.turned).
func readsMeshAlone(a, b *Body) bool {
	return torusCavity(a) || torusCavity(b) || a.turned() || b.turned()
}

// meshAnswer asks a contact or sweep query on the record of a cavity and on its mesh Boolean (meshPair). For a torus
// cavity (always) the mesh's answer is the one: a contact at a full rim names the rim's one vertex, which the record can
// put at another place than the mesh. For any other the mesh is asked where the record leaves the query undecided.
// onMesh gives nil where there is no mesh to ask, and the record then answers.
func meshAnswer[R any](always bool, onMesh, onRecord func() (*R, error), undecided func(*R) bool) (*R, error) {
	if always {
		if found, err := onMesh(); err != nil || found != nil {
			return found, err
		}
	}
	found, err := onRecord()
	if err != nil || always || !undecided(found) {
		return found, err
	}
	again, err := onMesh()
	if err != nil {
		return nil, err
	}
	if again == nil || undecided(again) {
		return found, nil
	}
	return again, nil
}

// contactNodes is ContactPair's answer in node form: the sweeps read it
// directly, and ContactPair lifts it to the public handles. It keeps the
// recent reports a is the first operand of, and returns a copy of each. static
// marks ContactPair's own query, whose held touch may publish a narrower band
// (planarband.WithStaticTouch); a sweep passes false.
func (d *Document) contactNodes(ctx context.Context, a, b *Body, poseA, poseB r3.Transform,
	req ContactRequest, static bool) (*nodeContactReport, error) {
	if a == b && a != nil {
		return nil, fmt.Errorf("%w: contact requires distinct bodies", ErrDegenerate)
	}
	if err := d.requireMemberIn(ctx, a); err != nil {
		return nil, err
	}
	if err := d.requireMemberIn(ctx, b); err != nil {
		return nil, err
	}
	if !a.n.Solid || a.n.Kind != topo.BodySolid || !b.n.Solid || b.n.Kind != topo.BodySolid {
		return nil, ErrNotSolid
	}
	if !poseA.IsValid() || !poseB.IsValid() {
		return nil, fmt.Errorf("%w: contact pose is invalid", ErrDegenerate)
	}
	if req.PointResolution.Kind() != units.Length || req.NormalResolution.Kind() != units.Angle {
		return nil, fmt.Errorf("%w: contact resolutions must be Length and Angle", ErrUnitKind)
	}
	if !measurement.FiniteValues(req.PointResolution.Base(), req.NormalResolution.Base()) {
		return nil, fmt.Errorf("%w: contact resolution is non-finite", ErrNotFinite)
	}
	if req.PointResolution.Base() <= 0 || req.NormalResolution.Base() <= 0 {
		return nil, fmt.Errorf("%w: contact resolutions must be positive", ErrDegenerate)
	}
	if err := validateSupportBand(req.SupportBand); err != nil {
		return nil, err
	}
	if err := validateHeldChord(req.HeldChord); err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	nodeA, nodeB := provenNode(ctx, a), provenNode(ctx, b)
	// The classifiers read each held mesh with its patches' bounds, loose ones too, so those refuse nothing here.
	if err := topo.RequireHeldChecksStated(ctx, nodeA, nodeB); err != nil {
		return nil, err
	}
	key := newPairReportKey(b, poseA, poseB, req)
	key.static = static
	if static {
		ctx = planarband.WithStaticTouch(ctx)
	}
	if report, ok := a.pairReports.Load(key); ok {
		return cloneNodeContactReport(report), nil
	}
	onMesh := func() (*nodeContactReport, error) {
		meshA, meshB, ok, err := meshPair(ctx, a, b, req.HeldChord)
		if err != nil || !ok {
			return nil, err
		}
		again, err := contactpair.Classify(ctx, verifyAllMesher{}, meshA, meshB, poseA, poseB, req)
		if err != nil {
			return nil, err
		}
		// A manifold read on a bar record's mesh names that mesh's faces. Where the body's cannot be named, the record answers.
		if again.Manifold != nil && !ownPipeFaces(again.Manifold, [2]*Body{a, b}, [2]*topo.Body{meshA, meshB}) {
			return nil, nil //nolint:nilnil // meshAnswer reads a nil report as no mesh answer, and asks the record
		}
		return cutshape.NewNames([2]*topo.Body{meshA, nodeA}, [2]*topo.Body{meshB, nodeB}).Lift().Report(again), nil
	}
	found, err := meshAnswer(readsMeshAlone(a, b), onMesh, func() (*nodeContactReport, error) {
		return contactpair.Classify(ctx, verifyAllMesher{}, nodeA, nodeB, poseA, poseB, req)
	}, func(r *nodeContactReport) bool { return r.Relation == ContactUndecided })
	if err != nil {
		return nil, err
	}
	a.pairReports.Store(key, found, pairReportMemoCap)
	return cloneNodeContactReport(found), nil
}

// ownPipeFaces puts the faces of bodies in place of the faces that m, a manifold read on nodes, names, on each side that
// is a record of several bent bars; cutshape.Names names every other side. It reports false where it cannot: the
// record's faces must match its mesh's, and a mesh's edge or vertex has no counterpart. It is in root because it maps a body's node to the private shape read for it.
func ownPipeFaces(m *nodeContactManifold, bodies [2]*Body, nodes [2]*topo.Body) bool {
	for side, b := range bodies {
		if nodes[side] == ownNode(b) || !b.severalPipes() {
			continue
		}
		own, ok := cutshape.Pair(nodes[side], ownNode(b))
		if !ok {
			return false
		}
		for i := range m.Points {
			face, feature := &m.Points[i].FaceA, &m.Points[i].FeatureA
			if side == 1 {
				face, feature = &m.Points[i].FaceB, &m.Points[i].FeatureB
			}
			if feature.Edge != nil || feature.Vertex != nil {
				return false
			}
			*face = own[*face]
			if feature.Face != nil {
				feature.Face = own[feature.Face]
			}
		}
	}
	return true
}

// The contact vocabulary with topology nodes as the face, edge, vertex and
// body references, as the internal kernels produce it.
type (
	nodeContactManifold = report.ContactManifoldOf[*topo.Face, *topo.Edge, *topo.Vertex]
	nodeContactReport   = report.ContactReportOf[*topo.Body, *topo.Face, *topo.Edge, *topo.Vertex]
)

// handleLift maps topology nodes to their root handles; a nil node stays a
// nil handle.
var handleLift = report.Lift[*topo.Body, *topo.Face, *topo.Edge, *topo.Vertex, *Body, *Face, *Edge, *Vertex]{
	Body: bodyHandle, Face: faceHandle, Edge: edgeHandle, Vertex: vertexHandle,
}

// pairReportMemoCap bounds one body's completed contact reports.
const pairReportMemoCap = 1024

// pairReportKey preserves pose bits, including the sign of zero.
type pairReportKey struct {
	b      *Body
	poses  [24]uint64
	req    ContactRequest
	static bool
}

func newPairReportKey(b *Body, poseA, poseB r3.Transform, req ContactRequest) pairReportKey {
	key := pairReportKey{b: b, req: req}
	i := 0
	for _, pose := range [2]r3.Transform{poseA, poseB} {
		basis := pose.Basis()
		for _, v := range [4]r3.Vec{basis.EX, basis.EY, basis.EZ, pose.Translation()} {
			key.poses[i] = math.Float64bits(v.X)
			key.poses[i+1] = math.Float64bits(v.Y)
			key.poses[i+2] = math.Float64bits(v.Z)
			i += 3
		}
	}
	return key
}

func cloneNodeContactReport(r *nodeContactReport) *nodeContactReport {
	out := *r
	if r.Gap != nil {
		gap := *r.Gap
		out.Gap = &gap
	}
	if r.Overlap != nil {
		overlap := *r.Overlap
		out.Overlap = &overlap
	}
	if r.Manifold != nil {
		out.Manifold = &nodeContactManifold{Points: slices.Clone(r.Manifold.Points)}
	}
	return &out
}

// meshReadCavity reports whether b is a cavity record whose queries read its mesh Boolean too: a solid holding a ring
// torus, whose record states no facet bounds, or one cut from a revolve whose stated sweep was recorded as one turn.
func meshReadCavity(b *Body) bool {
	record, ok := ownNode(b).ReadPayload().(cavityrecord.Payload)
	if !ok {
		return false
	}
	outer, turned := record.Outer.Record.(revolveplan.Payload)
	return turned && outer.Den.Snapped || torusCavity(b)
}

// torusCavity reports whether b is the record of a solid that holds a ring torus.
func torusCavity(b *Body) bool {
	record, ok := ownNode(b).ReadPayload().(cavityrecord.Payload)
	if !ok {
		return false
	}
	_, torus := record.Void.Record.(revolveplan.Payload)
	return torus
}
