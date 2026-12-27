// Package stitchrecord holds the Stitch and Unstitch payloads and their
// builders over internal/topo nodes (agent-docs/surface-design.md §6). Root
// stitchPayload and unstitchPayload alias them.
package stitchrecord

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Payload is Stitch's own record. It carries the operand faces
// (readable even after the operands retire — a Body is never mutated or
// freed on retirement, core §6) and the weld plan BuildPlan
// derived from them, never a previously built topology: Placed() replays
// Build from these same two values under the composed
// transform, so the admission Table J proved is REPLAYED, never re-derived,
// while the crossing audit and the global orientation sign are re-decided
// fresh from the placed triangle set every time, exactly as a rigid motion
// can change which pairs of placed triangles meet.
type Payload struct {
	Xform r3.Transform
	// Delta is the proven displacement proofbound.RigidRoundAllow charges against the
	// placed shared vertex table — zero exactly when Xform is the identity
	// transform, an exact struct comparison (agent-docs/loft-design.md §5's
	// identical fast path).
	Delta float64
	// DenotationMayDiffer says one of Faces stands for a surface that may differ from the one it holds, so the
	// triangle set proves no exact volume.
	DenotationMayDiffer bool
	Faces               []*topo.Face
	Plan                *Plan
	// LiveFaces parallels Faces after the orientation and global sign passes.
	// A curved source mesh uses this pairing without looking up copied roles.
	LiveFaces []*topo.Face
	// Verts is the shared vertex table actually built for THIS body, in
	// world coordinates — the gate diameter's stitch arm reads it back,
	// modelled on loftPayload's identical field.
	Verts []r3.Vec
	// CornerBound bounds how far any of Verts lies from a corner it stands for (millimetres): the placement's Delta and the
	// widest class bound of the weld plan, a gap tolerance's merges included, as the placement's held basis can stretch
	// it. Unlike VertBound every build records it.
	CornerBound float64
	// BoxBound is the bound of the body's box as it was built (topo.BoxBoundHolder).
	BoxBound float64
	// VertBound is Verts' own per-vertex proven bound (millimetres), the
	// same widened class bound rebuildTopology's vertexForClass
	// stamps onto the live Vertex it builds for that class — read back here
	// so internal/stitchtess/stitch.go can publish a per-face bound without
	// recomputing it. Populated only alongside Tris/TriFaces below.
	VertBound []float64
	// Tris is the final wound triangle set (indices into Verts) an
	// all-planar (AllTetrahedronEligible) build assembled and
	// audited, CLOSED or OPEN — the exact set internal/stitchtess/stitch.go restates
	// with no chording. Nil for a curved or mixed stitched body: it has no
	// triangle set to restate.
	Tris [][3]int
	// TriFaces is Tris' own per-triangle LIVE rebuilt face, parallel to
	// Tris. It is never Payload.Faces (the retired operand faces) and
	// never attributed by role, since rebuildTopology copies a welded
	// operand's origins verbatim and two welded operands can share one role
	// string.
	TriFaces []*topo.Face
	// Audit is the crossing audit of Tris, which Stitch leaves unrun. It is
	// nil for a non-planar body, which has no triangle set to audit. A solid's
	// is its own held check (HeldMeshCheck), so a proven contact disproves it.
	// A sheet's is not, because a refused audit leaves only validity leg 4
	// undecided there (agent-docs/surface-design.md §9.1).
	Audit *topo.HeldCheck
	// closed records that the stitched body is a solid.
	closed bool
	// rest is the volume and centroid of a curved solid at rest, nil for every other body.
	rest *restMass
}

func (sp Payload) Transform() r3.Transform { return sp.Xform }

// HasOperandFaces reports whether placement reads faces with public handles.
func (sp Payload) HasOperandFaces() bool { return !sp.Plan.planarBoundary }

// HeldMeshCheck implements topo.HeldChecker. It is nil for a sheet and for a
// curved solid.
func (sp Payload) HeldMeshCheck() *topo.HeldCheck {
	if !sp.closed {
		return nil
	}
	return sp.Audit
}

// ProvesSimple implements topo.SimpleProver through the crossing audit of the
// triangle set (agent-docs/surface-design.md §6.3's open-case decision). A clean
// audit admits leg 4 the same as a proven-simple prism or loft does, so a clean
// stitched sheet can read ValidityValid. A modeling operation assumes the
// audit, and its result inherits the check. Every other caller runs it.
func (sp Payload) ProvesSimple(ctx context.Context) bool {
	return sp.Audit != nil && topo.SettleMeshChecks(ctx, []*topo.HeldCheck{sp.Audit}) == nil
}

func (sp Payload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	return build(ctx, env, sp.Faces, sp.Plan, composed, sp.rest)
}

// SurveyClass names the payload class a staged survey diagnostic reports
// (agent-docs/evaluator-design.md §8): the root type this payload replaced.
func (Payload) SurveyClass() string { return "stitchPayload" }

// HeldBoxBound is the bound of the body's box as it was built.
func (sp Payload) HeldBoxBound() float64 { return sp.BoxBound }

// UnstitchPayload is Unstitch's own record: one face read straight off the
// retired receiver's own B-rep (never a previously built topology of its
// own), the rigid placement accumulated so far, and the receiver's own
// already-proven Bounds — the same "record, never rebuild" contract
// Payload keeps for a whole welded set (build.go), restricted here to
// one face. Placed() replays BuildUnstitchFace from these same values
// under the composed transform, exactly as Payload.Placed replays
// Build.
type UnstitchPayload struct {
	Xform r3.Transform
	// Delta is the proven displacement proofbound.RigidRoundAllow charges against this
	// face's placed geometry — zero exactly when Xform is the identity
	// transform, an exact struct comparison.
	Delta float64
	// Face is the ORIGINAL (now retired) receiver's own Face: read-only, and
	// never mutated or aliased into a live body's topology (BuildUnstitchFace
	// always mints a fresh copy from it).
	Face *topo.Face
	// Bounds is the retired receiver's own proven, UNPLACED box as a builder
	// reads it (topo.HeldBox), read by
	// unstitchBounds (faceBounds's fallback) for every face that is not
	// straight-edged and planar — reused rather than re-derived into a
	// tighter per-face box, which would understate a curved face's true
	// extent exactly as bounds's own doc comment states for a curved
	// Stitch operand (build.go). A single face's true box is always a
	// subset of the whole receiver's, so this stays sound even though it is
	// not the tightest box this one face could in principle earn. A
	// straight-edged planar face never reads this field: faceBounds computes
	// its own tight box off the placed face's held vertices instead.
	Bounds measurement.Box
	// BoxBound is the bound of the placed body's own box as it was built (topo.BoxBoundHolder).
	BoxBound float64
	// Against names the loops of Face that the Unstitch call proved to run
	// against its normal. A replay runs them back without a proof.
	Against []int
}

func (up UnstitchPayload) Transform() r3.Transform { return up.Xform }

// AxialDelta reports the held face's own proven axial displacement
// (stops.go's axialDisplacement interface), so an unstitched sheet's
// payload-wide fallback (payloadAxialDelta) reads the figure the face holds
// (topo.Face.HasAxialDelta) — zero, honestly, for a face that does not.
func (up UnstitchPayload) AxialDelta() float64 { return up.Face.AxialDelta }

func (up UnstitchPayload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	return BuildUnstitchFace(ctx, env, up.Face, up.Bounds, composed, up.Against)
}

// SurveyClass names the payload class a staged survey diagnostic reports
// (agent-docs/evaluator-design.md §8): the root type this payload replaced.
func (UnstitchPayload) SurveyClass() string { return "unstitchPayload" }

// HeldBoxBound is the bound of the body's box as it was built.
func (up UnstitchPayload) HeldBoxBound() float64 { return up.BoxBound }
