// Package booleandispatch routes one Boolean to the first route that admits
// the operand pair, over topology nodes (agent-docs/evaluator-design.md §9). Root
// supplies what only root can: the operand mesher, the typed-error mapping and
// the routes that read public handles.
package booleandispatch

import (
	"context"
	"errors"
	"fmt"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/axialsection"
	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/boxball"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/cavityrecord"
	"github.com/lestrrat-3d/decad/internal/chamferarea"
	"github.com/lestrrat-3d/decad/internal/classbgeom"
	"github.com/lestrrat-3d/decad/internal/crossbore"
	"github.com/lestrrat-3d/decad/internal/crossprism"
	"github.com/lestrrat-3d/decad/internal/cupwall"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/draftrecord"
	"github.com/lestrrat-3d/decad/internal/facemerge"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/joinedwall"
	"github.com/lestrrat-3d/decad/internal/loftcylinder"
	"github.com/lestrrat-3d/decad/internal/loftfacestrim"
	"github.com/lestrrat-3d/decad/internal/loftfill"
	"github.com/lestrrat-3d/decad/internal/loftmirror"
	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/lyingpair"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/obliqueboss"
	"github.com/lestrrat-3d/decad/internal/pipejoin"
	"github.com/lestrrat-3d/decad/internal/prismboolean"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveboretess"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolveseat"
	"github.com/lestrrat-3d/decad/internal/revolveshell"
	"github.com/lestrrat-3d/decad/internal/revolvetess"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/tiltedcut"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/turnedoutline"
	"github.com/lestrrat-3d/decad/internal/verifiedmesh"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Hooks are the root-owned parts of the dispatch.
type Hooks struct {
	// Mesher meshes each operand at the pair's chord tolerance.
	Mesher booleaneval.OperandMesher
	// Verified gives builders a body's mesh at VerifyAll.
	Verified verifiedmesh.Mesher
	// AsBooleanError maps an evaluator error to the public typed BooleanError.
	AsBooleanError func(meshbool.OperationKind, error) error
	// ConfirmEmpty, unless it is nil, replaces an empty result of the mesh pipeline by a refusal where the solids are not
	// proven to give one (verifyrun.ConfirmEmpty).
	ConfirmEmpty func(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, err error) error
	// DirectShellUnion is the LoftFaces direct-shell Union route.
	DirectShellUnion func(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error)
	// LowerSupport certifies a faceted Union result's lower support plane.
	LowerSupport func(ctx context.Context, result, a, b *topo.Body) error
	// MatchingFaces is the MatchingFaces method of decad.Cut and decad.Intersect: the caller intends the
	// operands' faces to meet exactly where they meet within rounding.
	MatchingFaces bool
	// Inset admits the records of a prism with turned holes and bosses and of a turned part with straight holes
	// (internal/revolveinset), and of a prism with a joined pipe (internal/pipejoin). The caller keeps the mesh route's body
	// beside it for the operations that follow.
	Inset bool
	// Ordinary leaves out the routes that set Partial.
	Ordinary bool
	// NoMesh makes Body return ErrNoRoute in place of a mesh, for a caller with an exact route of its own after Body's.
	NoMesh bool
	// StoredMeshes, unless it is nil, gives the shapes that the mesh pipeline reads of the operands. changed is false where
	// they are the operands themselves. OfStored is set where the result was made of such shapes, and is nil only with it.
	StoredMeshes func(ctx context.Context, a, b *topo.Body) (ma, mb *topo.Body, changed bool, err error)
	OfStored     *bool
	// Partial is set, unless it is nil, where the result is a record that not every operation reads and Ordinary would
	// give another result. FinerMesh, not nil with it, is set too unless the record is a drilled rounded plate: its own mesh
	// at a later pair's chord is as fine as the one Ordinary gives, and costs less.
	Partial, FinerMesh *bool
	// MeetOnMesh is set, unless it is nil, where the result is a record that a later Cut or Union meshes itself while a
	// later Intersect reads the mesh Ordinary gives.
	MeetOnMesh *bool
	// Turned is set where a Cut is answered only by reading a tool turned about its sweep.
	Turned *bool
	// fused is set by the route that joins two bored prisms into one, whose walls take both operands' names.
	fused *bool
	// MitreOnMesh is set, unless it is nil, where the result is a plain side notch (sideNotchLast): a cap-loop chamfer of
	// it that would end in a band no Boolean reads is taken on the mesh.
	MitreOnMesh *bool
	// BlendOnMesh prefers the retained mesh for a blend with the same selected edges.
	BlendOnMesh *bool
	// BlendFirst, not nil, is set for a result whose every blend runs on the retained mesh first.
	BlendFirst *bool
	// SplitPiece marks the private Cut that Split by a plane builds a piece with.
	SplitPiece bool
	// crossing is what splitCrossing proved of that Cut's operands, for the tilted evaluator.
	crossing crossingPlane
}

// crossingPlane is a tilted evaluator's admitted plane and the pair it was read from.
type crossingPlane struct {
	target, tool *topo.Body
	plane        *tiltedcut.Plane
	// straddles says that the plane provably takes part of the target and leaves part of it.
	straddles bool
}

// of is the plane where a and b are the pair it was read from, and nil otherwise.
func (c crossingPlane) of(a, b *topo.Body) *tiltedcut.Plane {
	if c.target != a || c.tool != b {
		return nil
	}
	return c.plane
}

// splitCrossing reads the tilted evaluator's plane of a Split piece's Cut, and whether it provably takes part of the
// target and leaves part of it (agent-docs/prism-boolean-design.md Part T §1). lyingpair has no answer for such a pair.
// It reads nothing under a carried work budget.
func splitCrossing(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, hooks Hooks) crossingPlane {
	if !hooks.SplitPiece || op != meshbool.OpCut || proofbound.CarriedWork(ctx) != nil {
		return crossingPlane{}
	}
	plane, ok := booleaneval.AdmitTiltedCut(a, b)
	if !ok {
		return crossingPlane{}
	}
	return crossingPlane{target: a, tool: b, plane: &plane, straddles: plane.Straddles(a)}
}

type meshOnlyKey struct{}

// MeshOnly reports whether ctx is under WithMeshOnly.
func MeshOnly(ctx context.Context) bool {
	_, mesh := ctx.Value(meshOnlyKey{}).(struct{})
	return mesh
}

// ErrNoRoute says that no exact route of Body takes the pair (Hooks.NoMesh).
var ErrNoRoute = errors.New("booleandispatch: no exact route takes the pair")

// WithMeshOnly returns a context under which Analytic and sideNotchLast take no exact route, so Body hands the pair to
// the mesh path where neither rebuildWide nor roundOutlines reads it. It
// is for tests that need a mesh result from operands an exact route would take; production code never sets it.
func WithMeshOnly(ctx context.Context) context.Context {
	return context.WithValue(ctx, meshOnlyKey{}, struct{}{})
}

type turnedHeldKey struct{}

// WithTurnedHeld returns a context under which no Cut reads a tool turned about its sweep. missed is the target and tool
// of a Cut that Analytic is known to miss without such a map, which it then answers at once, or two nil bodies.
func WithTurnedHeld(ctx context.Context, missed [2]*topo.Body) context.Context {
	return context.WithValue(ctx, turnedHeldKey{}, missed)
}

// turnedHeld reports that ctx holds turned maps back, and that the Cut of a by b is the one known to miss.
func turnedHeld(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body) (held, missed bool) {
	pair, held := ctx.Value(turnedHeldKey{}).([2]*topo.Body)
	return held, held && op == meshbool.OpCut && pair[0] == a && pair[1] == b
}

// Analytic runs every route Body tries before the mesh pipeline, in Body's order.
// ok=false with a nil error is a miss. A non-nil error is the route's refusal, already
// mapped through hooks.AsBooleanError where Body maps it. It writes nothing to the
// document. a and b must belong to one document. A hit's faces inherit
// the operand roles boolupstream.Attach proves they lie inside
// (agent-docs/prism-boolean-design.md §11).
func Analytic(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks) (*topo.Body, bool, error) {
	// A map that turns a tool about its sweep is read only for a Cut that no route takes without one
	// (agent-docs/prism-boolean-design.md §3.1 "A tool turned about its sweep").
	// It is read only for a target placed exactly: a record's mesher proves no bound for the image of one that is not.
	// Ordinary never reads one: its result is the mesh that stands beside such a record.
	held, missed := turnedHeld(ctx, op, a, b)
	if missed {
		return nil, false, ctx.Err()
	}
	plain, pass := prismboolean.WithoutTurned(ctx)
	body, ok, err := analytic(plain, op, env, a, b, hooks)
	if err != nil || ok || op != meshbool.OpCut || hooks.Ordinary || held || !pass.Declined() || !PlacedExactly(a) {
		return body, ok, err
	}
	body, ok, err = analytic(prismboolean.WithTurned(ctx), op, env, a, b, hooks)
	if ok && hooks.Turned != nil {
		*hooks.Turned = true
	}
	return body, ok, err
}

// PlacedExactly reports whether n's record frame and its placement are each exactly orthonormal, so that its lengths,
// areas and volumes are its image's, and stay so under any exact placement. It is false for a record of another kind.
func PlacedExactly(n *topo.Body) bool {
	var frame r3.Frame
	var xform r3.Transform
	switch p := n.Payload.(type) {
	case prismrecord.Payload:
		frame, xform = p.Frame, p.Xform
	case breprecord.Payload:
		frame, xform = p.Faces[0].Frame, p.Xform
	case stackedrecord.Payload:
		frame, xform = p.Frame, p.Xform
	default:
		return false
	}
	matrix, err := massmoment.PrismRotation(frame, r3.Identity())
	return err == nil && isometry(matrix) && MovedExactly(xform)
}

// MovedExactly reports whether xform is exactly orthonormal, so that a record of an exactly placed target stays so
// under it.
func MovedExactly(xform r3.Transform) bool {
	matrix, err := massmoment.PlacementRotation(xform)
	return err == nil && isometry(matrix)
}

func isometry(matrix [3][3]*big.Rat) bool {
	charge, err := massmoment.MapChargeOf(matrix)
	return err == nil && charge == massmoment.MapCharge{}
}

// analytic is one attempt of Analytic.
func analytic(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks) (*topo.Body, bool, error) {
	if MeshOnly(ctx) {
		return nil, false, nil
	}
	// An exact record of a Boolean on a body that holds a chord would mesh at any requested chord, looser than the
	// mesh Boolean of the pair, so such a solid pair takes the mesh path.
	if (holdsChord(a) || holdsChord(b)) && a.Solid && b.Solid {
		return nil, false, ctx.Err()
	}
	left, right := a, b
	var fused bool
	hooks.fused = &fused
	body, ok, err := analyticRoutes(ctx, op, env, a, b, hooks)
	if err == nil && !ok && hooks.Inset && op == meshbool.OpUnion {
		body, ok, err = revolveinset.Union(ctx, env, a, b) // agent-docs/coplanar-contact-design.md §29.6
		if !hooks.Ordinary && err == nil && !ok {
			body, ok, err = boxball.Union(ctx, env, a, b)
		}
		if !hooks.Ordinary && err == nil && !ok {
			body, ok, err = loftfill.Union(ctx, env, a, b) // agent-docs/loft-design.md §22
		}
	}
	if err == nil && !ok && hooks.Inset && !hooks.Ordinary && op == meshbool.OpCut {
		body, ok, err = boxball.Cut(ctx, env, a, b)
	}
	if err == nil && !ok && hooks.Inset && !hooks.Ordinary && op == meshbool.OpIntersect {
		body, ok, err = boxball.Intersect(ctx, env, a, b)
	}
	if err == nil && !ok {
		if body, a, b, err = straightSweepRoutes(ctx, op, env, a, b, hooks); err == nil && body == nil {
			body, a, b, err = movedRevolveRoutes(ctx, op, env, a, b, hooks)
		}
		ok = err == nil && body != nil
	}
	if err == nil && !ok && hooks.Inset && !hooks.Ordinary && !needsInsetMesh(left, right) {
		body, ok, err = axialClip(ctx, op, env, left, right, hooks)
		if ok {
			a, b = left, right
		}
	}
	if err == nil && !ok && op == meshbool.OpCut {
		// Before rebuildWide, which reads a joined target's sources at a higher cost and has no closed cavity.
		a, b = left, right
		body, ok, err = cavityCut(ctx, env, a, b, hooks)
	}
	if err == nil && !ok {
		a, b = left, right
		body, ok, err = rebuildWide(ctx, op, env, a, b, hooks)
	}
	if err == nil && !ok {
		body, ok, err = roundOutlines(ctx, op, env, a, b, hooks)
	}
	if err == nil && !ok && op == meshbool.OpCut && !hooks.Ordinary && !hooks.MatchingFaces && hooks.Partial != nil {
		if turned, round := roundPrismOperands(ctx, left, right); round {
			var out *topo.Body
			var hit bool
			var readErr error
			if _, prism := right.Payload.(prismrecord.Payload); prism {
				out, hit, readErr = prismboolean.RebuildWide(ctx, op, env, turned, right, true)
				if hit && readErr == nil && hooks.BlendOnMesh != nil {
					*hooks.BlendOnMesh, *hooks.FinerMesh = true, true
				}
			} else {
				out, hit, readErr = Analytic(ctx, op, env, turned, right, hooks)
			}
			if ctxErr := ctx.Err(); ctxErr != nil {
				return nil, false, ctxErr
			}
			if readErr == nil && hit && out != nil {
				*hooks.Partial = true // keep the ordinary mesh for consumers that refuse the record
				if err := boolupstream.Attach(ctx, op, out, left, right); err != nil {
					return nil, false, err
				}
				return out, true, prismboolean.RememberSources(ctx, op, out, []*topo.Body{left, right})
			}
		}
	}
	if err == nil && !ok && op == meshbool.OpUnion {
		a, b = left, right
		body, ok, err = boredBoss(ctx, env, a, b, hooks)
	}
	if err == nil && !ok && op == meshbool.OpUnion {
		a, b = left, right
		body, ok, err = holedUnion(ctx, env, a, b, hooks)
	}
	if err == nil && !ok && op == meshbool.OpUnion {
		a, b = left, right
		body, ok, err = enclosingUnion(ctx, env, a, b, hooks)
	}
	if err == nil && !ok && op == meshbool.OpCut {
		a, b = left, right
		body, ok, err = cupStackCut(ctx, env, a.Payload, b.Payload, hooks)
	}
	if err == nil && !ok && op == meshbool.OpCut {
		a, b = left, right
		body, ok, err = chamferedCut(ctx, env, a, b, hooks)
	}
	if err != nil || !ok || body == nil {
		return body, ok, err
	}
	if err := boolupstream.Attach(ctx, op, body, a, b); err != nil {
		return nil, false, err
	}
	if fused {
		boolupstream.AttachFused(body, a, b)
	}
	if err := prismboolean.RememberSources(ctx, op, body, []*topo.Body{a, b}); err != nil {
		return nil, false, err
	}
	return body, true, nil
}

// cupStackCut is class B for a one-cap shell read as the stack it is built of (prismboolean.CupStack), as for a hole
// through its side wall (agent-docs/prism-boolean-design.md Part G §3 "A one-cap shell as its stack"). It runs after every
// other route and keeps the mesh Boolean's result for the operations that cannot read the record. Whatever it does not
// build, a refusal included, takes the mesh path; only cancellation is an error.
func cupStackCut(ctx context.Context, env topo.Env, a, b topo.Payload, hooks Hooks) (*topo.Body, bool, error) {
	if _, cup := a.(cupwall.Payload); !cup || hooks.Ordinary || hooks.MatchingFaces || hooks.Partial == nil {
		return nil, false, nil
	}
	stack, ok := prismboolean.CupStack(a).(stackedrecord.Payload)
	if !ok {
		return nil, false, nil
	}
	payload, _, ok, err := classB(ctx, meshbool.OpCut, stack, b, hooks)
	if err != nil || !ok {
		return nil, false, ctx.Err()
	}
	if record, brep := payload.(breprecord.Payload); !brep || record.SectionDelta() != 0 {
		return nil, false, nil
	}
	body, err := prismboolean.AnalyticBody(ctx, env, payload)
	if err != nil {
		return nil, false, ctx.Err()
	}
	*hooks.Partial, *hooks.FinerMesh = true, true
	return body, true, nil
}

// chamferedCut removes a full Revolve from a cap-chamfered round prism on its axis
// (agent-docs/coplanar-contact-design.md §29.16). It runs after every other route and keeps the mesh Boolean's result for
// the operations that cannot read the record. A later mesh Boolean tessellates the record itself, so FinerMesh stays
// false. Whatever it does not build, a refusal included, takes the mesh path; only cancellation is an error.
func chamferedCut(ctx context.Context, env topo.Env, a, b *topo.Body, hooks Hooks) (*topo.Body, bool, error) {
	if hooks.Ordinary || hooks.MatchingFaces || hooks.Partial == nil {
		return nil, false, nil
	}
	record, ok, err := revolveseat.ChamferedCut(ctx, a, b)
	if err != nil || !ok {
		return nil, false, ctx.Err()
	}
	body, err := revolveplan.Build(ctx, env, record, freeform.NewFreeformWork())
	if ctxErr := ctx.Err(); ctxErr != nil {
		return nil, false, ctxErr
	}
	if err != nil {
		return nil, false, nil //nolint:nilerr // a refused build is a miss: the mesh route answers or refuses
	}
	*hooks.Partial = true
	return body, true, nil
}

// holedUnion joins two prisms of one sweep interval where a hole's wall crosses
// the other operand's outline (prism-boolean-design Part K §5.3). It runs after
// every other route, and keeps the mesh Boolean's result for the operations that
// cannot read the record, so Ordinary leaves the pair to the mesh path.
func holedUnion(ctx context.Context, env topo.Env, a, b *topo.Body, hooks Hooks) (*topo.Body, bool, error) {
	if hooks.Ordinary || hooks.MatchingFaces || hooks.Partial == nil {
		return nil, false, nil
	}
	body, ok, err := prismboolean.UnionHoledPair(ctx, env, a, b)
	if err != nil || !ok {
		return nil, false, err
	}
	*hooks.Partial = true
	return body, true, nil
}

// enclosingUnion joins a trimmed section to a disc that strictly holds it (prism-boolean-design Part G §3 "Section
// strictly inside a disc"). It runs after every other route, and keeps the mesh Boolean's result, which every later mesh
// Boolean and every operation that cannot read the record takes, so Ordinary leaves the pair to the mesh path.
func enclosingUnion(ctx context.Context, env topo.Env, a, b *topo.Body, hooks Hooks) (*topo.Body, bool, error) {
	if hooks.Ordinary || hooks.MatchingFaces || hooks.Partial == nil {
		return nil, false, nil
	}
	payload, ok, err := prismboolean.TryEnclosingUnion(ctx, a.Payload, b.Payload)
	if err != nil || !ok {
		if errors.Is(err, decaderr.ErrUnsupported) {
			err = nil // the mesh route answers or refuses
		}
		return nil, false, err
	}
	body, err := prismboolean.AnalyticBody(ctx, env, payload)
	if ctxErr := ctx.Err(); ctxErr != nil {
		return nil, false, ctxErr
	}
	if err != nil {
		return nil, false, nil //nolint:nilerr // a refused build is a miss: the mesh route answers or refuses
	}
	*hooks.Partial, *hooks.FinerMesh = true, true
	return body, true, nil
}

// cavityUnion joins a clear prism to a stack that encloses a cavity (prism-boolean-design Part G "Closed cavity"). The
// record holds the finer chord of the pair's two mesh operands, and keeps the mesh Boolean's result for the operations
// that cannot read it, so Ordinary leaves the pair to the mesh path. A refusal of the chord or the build is a miss.
func cavityUnion(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks) (*topo.Body, bool, error) {
	if op != meshbool.OpUnion || hooks.Ordinary || hooks.Partial == nil {
		return nil, false, nil
	}
	payload, ok, err := prismboolean.TryCavityUnion(ctx, a.Payload, b.Payload)
	if err != nil || !ok {
		return nil, false, err
	}
	sp, ok := payload.(stackedrecord.Payload)
	if !ok {
		return nil, false, nil
	}
	for _, ofB := range []bool{false, true} {
		chord, err := booleaneval.OperandChordOf(ctx, op, a, b, ofB)
		if err != nil {
			return nil, false, ctx.Err() // the mesh route states any refusal
		}
		// Half of it: the record stations a circle apart from the mesh Boolean's split triangles.
		if sp.MeshChord == 0 || chord/2 < sp.MeshChord {
			sp.MeshChord = chord / 2
		}
	}
	body, err := prismboolean.AnalyticBody(ctx, env, sp)
	if ctxErr := ctx.Err(); ctxErr != nil {
		return nil, false, ctxErr
	}
	if err != nil {
		return nil, false, nil //nolint:nilerr // a refused build is a miss: the mesh route answers or refuses
	}
	*hooks.Partial, *hooks.FinerMesh = true, true
	return body, true, nil
}

// holdsChord reports a stacked record that holds a mesh chord.
func holdsChord(b *topo.Body) bool {
	sp, ok := b.Payload.(stackedrecord.Payload)
	return ok && sp.MeshChord > 0
}

// isDraft reports that b holds a draft record.
func isDraft(b *topo.Body) bool {
	_, ok := b.Payload.(draftrecord.Payload)
	return ok
}

// cavityCut runs the closed-cavity routes (cavityrecord.Cut, prismboolean.TryCavityCut). The mesh
// that Ordinary gives stays beside the record for the operations that refuse
// it, so a result sets Partial.
func cavityCut(ctx context.Context, env topo.Env, a, b *topo.Body, hooks Hooks) (*topo.Body, bool, error) {
	if hooks.Ordinary || hooks.Partial == nil || needsInsetMesh(a, b) {
		return nil, false, nil
	}
	if body, ok, err := cavityrecord.Cut(ctx, env, a, b, func(ofB bool) (float64, error) {
		return booleaneval.OperandChordOf(ctx, meshbool.OpCut, a, b, ofB)
	}); err != nil || ok {
		if ok {
			*hooks.Partial, *hooks.FinerMesh = true, true
		}
		return body, ok, err
	}
	sp, ok, err := prismboolean.TryCavityCut(ctx, a.Payload, b.Payload)
	if err != nil || !ok {
		return nil, false, err
	}
	body, err := stackedrecord.Build(ctx, env, sp, stackedrecord.OwnPlan{})
	if errors.Is(err, decaderr.ErrUnsupported) && ctx.Err() == nil {
		return nil, false, nil
	}
	if err != nil {
		return nil, false, err
	}
	*hooks.Partial, *hooks.FinerMesh = true, true
	return body, true, ctx.Err()
}

// blindPocket cuts a straight-sided pocket over a coaxial hole into a turned part (agent-docs/coplanar-contact-design.md
// §29.15). The record refuses some operations that the ordinary result takes, so a hit sets hooks.Partial.
func blindPocket(ctx context.Context, env topo.Env, a, b *topo.Body, hooks Hooks) (*topo.Body, bool, error) {
	if hooks.Ordinary || hooks.MatchingFaces || hooks.Partial == nil {
		return nil, false, nil
	}
	candidate, ok, err := revolvebore.PreparePocket(ctx, a, b)
	if err != nil || !ok {
		return nil, false, err
	}
	body, err := revolvebore.Build(ctx, env, revolvebore.Payload{Candidate: candidate})
	if err != nil {
		if errors.Is(err, decaderr.ErrUnsupported) { // the mesh path takes what the record cannot build
			return nil, false, ctx.Err()
		}
		return nil, false, err
	}
	*hooks.Partial = true
	return body, true, ctx.Err()
}

// boredBoss stands a round post on a bored Revolve (agent-docs/coplanar-contact-design.md §29.11). The record refuses
// some operations that the ordinary result takes, so a hit sets hooks.Partial and hooks.FinerMesh. A refusal of the
// build is a miss, which leaves the pair to the mesh path.
func boredBoss(ctx context.Context, env topo.Env, a, b *topo.Body, hooks Hooks) (*topo.Body, bool, error) {
	if !hooks.Inset || hooks.Ordinary || hooks.MatchingFaces || hooks.Partial == nil {
		return nil, false, nil
	}
	if _, ok := a.Payload.(revolvebore.Payload); !ok {
		a, b = b, a
	}
	payload, ok, err := revolvebore.PrepareBoss(ctx, a, b)
	if err != nil || !ok {
		return nil, false, ctx.Err()
	}
	// The post's readings and meshes are at least as fine as those of the mesh Boolean of the pair.
	payload.MeshChord, err = booleaneval.OperandChordOf(ctx, meshbool.OpUnion, a, b, false)
	if err != nil {
		return nil, false, ctx.Err()
	}
	body, err := revolvebore.Build(ctx, env, payload)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	if err != nil {
		return nil, false, err
	}
	*hooks.Partial, *hooks.FinerMesh = true, true
	return body, true, nil
}

func curvedMeridian(rp revolveplan.Payload) bool {
	for _, loop := range append([]sectionrecord.LoopRecord{rp.Profile.Outer}, rp.Profile.Holes...) {
		for _, segment := range loop.Segments {
			if _, line := segment.(sectionrecord.LineSeg); !line {
				return true
			}
		}
	}
	return false
}

// throughBore bores a partial Revolve, or a Sweep along one arc, parallel to its axis through two flat faces
// (agent-docs/coplanar-contact-design.md §29.12). The record refuses some operations that the ordinary result takes, so a
// hit sets hooks.Partial. A refusal of the build is a miss, which leaves the pair to the mesh path.
func throughBore(ctx context.Context, env topo.Env, a, b *topo.Body, hooks Hooks) (*topo.Body, bool, error) {
	if hooks.Ordinary || hooks.MatchingFaces || hooks.Partial == nil {
		return nil, false, nil
	}
	// The kept mesh of a moved pair holds another placement than the record, which a later Copy refuses.
	if a.Payload.Transform() != r3.Identity() || b.Payload.Transform() != r3.Identity() {
		return nil, false, nil
	}
	rp, reversed, sweep := sweeprecord.ArcReduction(a.Payload)
	if !sweep {
		var ok bool
		// A Revolve whose meridian is all lines keeps the result it has without this record.
		if rp, ok = a.Payload.(revolveplan.Payload); !ok || !curvedMeridian(rp) {
			return nil, false, nil
		}
	}
	candidate, ok, err := revolvebore.PrepareThrough(ctx, rp, a, b)
	if err != nil || !ok {
		return nil, false, ctx.Err()
	}
	if reversed {
		revolvebore.SwapCaps(candidate.TargetOrigins)
	}
	body, err := revolvebore.Build(ctx, env, revolvebore.Payload{Candidate: candidate})
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	if err != nil {
		return nil, false, err
	}
	*hooks.Partial = true // the kept mesh is the one of the mesh Boolean alone, so every later operation reads that
	return body, true, nil
}

// overrunBore bores a Revolve along its axis with a tool that runs past both flat ends (agent-docs/coplanar-contact-design.md
// §29.18). It takes only a pair that every other route misses. The record refuses some operations that the ordinary result
// takes, so a hit sets hooks.Partial. A record that does not build is a miss, which leaves the pair to the mesh path.
func overrunBore(ctx context.Context, env topo.Env, a, b *topo.Body, hooks Hooks) (*topo.Body, bool, error) {
	if hooks.Ordinary || hooks.MatchingFaces || hooks.Partial == nil || MeshOnly(ctx) || needsInsetMesh(a, b) ||
		holdsChord(a) || holdsChord(b) {
		return nil, false, nil
	}
	// The kept mesh of a moved pair holds another placement than the record, which a later Copy refuses.
	if a.Payload.Transform() != r3.Identity() || b.Payload.Transform() != r3.Identity() {
		return nil, false, nil
	}
	candidate, ok, err := revolvebore.PrepareOverrun(ctx, a, b)
	if err != nil || !ok {
		return nil, false, ctx.Err()
	}
	payload := revolvebore.Payload{Candidate: candidate}
	// Two fifths of the finer chord the mesh Boolean of the pair asks: the Cut that reads the record
	// (revolvebore.ReadsRecord) then states bounds no wider than on that Boolean.
	for _, ofB := range []bool{false, true} {
		chord, err := booleaneval.OperandChordOf(ctx, meshbool.OpCut, a, b, ofB)
		if err != nil {
			return nil, false, ctx.Err() // the mesh route states any refusal
		}
		if finer := chord * 2 / 5; payload.MeshChord == 0 || finer < payload.MeshChord {
			payload.MeshChord = finer
		}
	}
	body, err := revolvebore.Build(ctx, env, payload)
	if err != nil {
		return nil, false, ctx.Err()
	}
	*hooks.Partial = true
	return body, true, ctx.Err()
}

// roundPrismOperands reads a concentric tube for a turned tool or for a
// prism tool whose two caps both lie strictly between the tube's caps.
func roundPrismOperands(ctx context.Context, target, tool *topo.Body) (*topo.Body, bool) {
	pp, ok := target.Payload.(prismrecord.Payload)
	if !ok || len(pp.Profile.Holes) != 1 || needsInsetMesh(target, tool) {
		return nil, false
	}
	switch tool.Payload.(type) {
	case revolveplan.Payload, prismrecord.Payload:
	default:
		return nil, false
	}
	turned, ok := revolveseat.TurnedRound(ctx, target)
	if !ok {
		return nil, false
	}
	if cut, prism := tool.Payload.(prismrecord.Payload); prism {
		rp, _ := turned.Payload.(revolveplan.Payload)
		span, ok := revolvebore.SpanOf(rp, pp.Z0, pp.Z1, cut)
		if !ok || !revolveseat.ExactPrism(cut) || span.Low.Cmp(pp.DenotedZ0()) <= 0 || span.High.Cmp(pp.DenotedZ1()) >= 0 {
			return nil, false
		}
	}
	return turned, true
}

// rebuildWide builds a joined body again from the prisms it came from where they stand on different planes, have holes or
// are displaced (agent-docs/prism-boolean-design.md Part G §3 "A1 from remembered sources"). It is the last exact route, so
// every pair another one takes keeps its result. That holds for A9 too, which BodyScaled tries after Analytic: a Cut that
// A9 builds gets A9's record here. The mesh that Ordinary gives stays beside the record for the operations that refuse it,
// so a result sets Partial.
func rebuildWide(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body, hooks Hooks) (*topo.Body, bool, error) {
	if hooks.Ordinary || needsInsetMesh(a, b) {
		return nil, false, nil
	}
	body, ok, err := prismboolean.RebuildWide(ctx, op, env, a, b, false)
	if err != nil || !ok {
		return nil, false, err
	}
	if op == meshbool.OpCut {
		notched, ok, err := sideNotchBody(ctx, env, a, b, false)
		if ctxErr := ctx.Err(); ctxErr != nil {
			return nil, false, ctxErr
		}
		if err == nil && ok {
			body = notched
		}
	}
	if hooks.Partial != nil {
		*hooks.Partial = true
	}
	return body, true, nil
}

// straightSweepRoutes reads each one-line Sweep operand as the prism it was built through
// (sweeprecord.StraightPrismReduction) and runs the routes that take the operands' records alone. It returns the result
// with the operands as they were read, for the attribution of the result's faces. A nil body is a miss. So is a
// refusal: the mesh path takes the pair, as it does where no route matches. A result sets hooks.Partial: a mesh result has
// answers that its record does not give, such as Refine.
func straightSweepRoutes(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks) (*topo.Body, *topo.Body, *topo.Body, error) {
	pa, okA := sweeprecord.StraightPrismReduction(a.Payload)
	pb, okB := sweeprecord.StraightPrismReduction(b.Payload)
	if !okA && !okB || hooks.Ordinary || needsInsetMesh(a, b) {
		return nil, a, b, nil
	}
	if okA {
		a = prismReading(a, pa)
	}
	if okB {
		b = prismReading(b, pb)
	}
	for _, route := range [...]func() (*topo.Body, bool, error){
		func() (*topo.Body, bool, error) {
			return prismPair(ctx, op, env, prismrecord.OwnedPayload(a), prismrecord.OwnedPayload(b), hooks)
		},
		func() (*topo.Body, bool, error) { return recordRoutes(ctx, op, env, a.Payload, b.Payload, hooks) },
		func() (*topo.Body, bool, error) { return classBRoute(ctx, op, env, a.Payload, b.Payload, hooks) },
		func() (*topo.Body, bool, error) { return ownPlaneRoute(ctx, op, env, a.Payload, b.Payload, hooks) },
		func() (*topo.Body, bool, error) { return insideRoundWalls(ctx, op, env, a.Payload, b.Payload, hooks) },
	} {
		body, ok, err := route()
		if ctxErr := ctx.Err(); ctxErr != nil {
			return nil, a, b, ctxErr
		}
		if err != nil || ok {
			if err != nil {
				body = nil
			} else if hooks.Partial != nil {
				*hooks.Partial, *hooks.FinerMesh = true, true
			}
			return body, a, b, nil
		}
	}
	return nil, a, b, nil
}

// movedRevolveRoutes runs the routes of a Revolve beside a prism on a pair that is placed differently, with one operand
// written under the other's placement (agent-docs/coplanar-contact-design.md §29.9). Its answers are
// straightSweepRoutes'. A Revolve about the prism's axis sets hooks.Partial; the other results keep the ordinary Boolean
// by themselves.
func movedRevolveRoutes(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks) (*topo.Body, *topo.Body, *topo.Body, error) {
	if !hooks.Inset || hooks.Ordinary || needsInsetMesh(a, b) {
		return nil, a, b, nil
	}
	ra, rb, ok := revolveseat.OnePlacement(ctx, a, b)
	var body *topo.Body
	var err error
	// A plane origin held as two floats belongs in a prism's turned parts alone, and so does a placement of its own.
	inPart := !ok || besideFloats(ra) || besideFloats(rb) || ra.Payload.Transform() != rb.Payload.Transform()
	if ok = false; !inPart {
		body, ok, err = commonAxisRevolve(ctx, op, env, ra, rb, hooks)
	}
	switch {
	case err == nil && ok:
		if hooks.Partial != nil {
			*hooks.Partial, *hooks.FinerMesh = true, true
		}
	case err == nil && op == meshbool.OpIntersect:
		if !inPart {
			body, ok, err = revolveinset.Common(ctx, env, ra, rb)
		}
	case err == nil && op == meshbool.OpCut:
		body, ok, err = revolveinset.Cut(ctx, env, ra, rb)
	case err == nil && op == meshbool.OpUnion:
		body, ok, err = revolveinset.Union(ctx, env, ra, rb)
	}
	if err == nil && !ok {
		return throughSide(ctx, op, env, ra, rb, hooks)
	}
	if err != nil {
		return nil, a, b, ctx.Err()
	}
	return body, ra, rb, nil
}

// axialClip is the Cut or Intersect of a box and a partial Revolve through one face square to its axis, or the Cut of
// half a torus by a box (agent-docs/coplanar-contact-design.md §29.10, §29.14). A result sets hooks.Partial, as in
// movedRevolveRoutes.
func axialClip(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body, hooks Hooks) (*topo.Body, bool, error) {
	part, ok, err := revolveseat.AxialClip(ctx, op, a, b)
	half := err == nil && !ok && !hooks.SplitPiece && hooks.Partial != nil
	if half {
		part, ok, err = revolveseat.AxialHalf(ctx, op, a, b)
	}
	if err != nil || !ok {
		return nil, false, ctx.Err()
	}
	// The result is meshed as finely as the mesh Boolean meshes the Revolve. In a Cut the Revolve is a.
	_, boxFirst := a.Payload.(prismrecord.Payload)
	chord, err := booleaneval.OperandChordOf(ctx, op, a, b, boxFirst)
	if err != nil {
		return nil, false, ctx.Err()
	}
	if half { // the Boolean coarsens a torus whose whole mesh passes the facet ceiling, and so does the record
		full, _ := a.Payload.(revolveplan.Payload)
		chord, ok, err = revolvetess.FitChord(ctx, a, full, chord, booloperand.MaxOperandCoarsenings)
		if err != nil || !ok {
			return nil, false, ctx.Err()
		}
	}
	if part.MeshChord == 0 || chord < part.MeshChord { // a clip of a clip keeps the finer chord of the two
		part.MeshChord = chord
	}
	body, err := revolveplan.Build(ctx, env, part, freeform.NewFreeformWork())
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	if err == nil && hooks.Partial != nil {
		*hooks.Partial, *hooks.FinerMesh = true, true
	}
	return body, err == nil, err
}

// throughSide is the last of movedRevolveRoutes: a box and a Revolve through one of its side walls
// (agent-docs/coplanar-contact-design.md §29.6). Any refusal is a miss, which leaves the pair to the mesh path. A result
// that is a Revolve sets hooks.Partial, as in movedRevolveRoutes.
func throughSide(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body, hooks Hooks) (*topo.Body, *topo.Body, *topo.Body, error) {
	body, ok, err := revolveinset.Across(ctx, op, env, a, b)
	if err != nil || !ok {
		return nil, a, b, ctx.Err()
	}
	if _, turned := body.Payload.(revolveplan.Payload); turned && hooks.Partial != nil {
		*hooks.Partial, *hooks.FinerMesh = true, true
	}
	return body, a, b, nil
}

// besideFloats says that body is a Revolve whose plane origin takes two floats per coordinate.
func besideFloats(body *topo.Body) bool {
	rp, ok := body.Payload.(revolveplan.Payload)
	return ok && rp.OriginRest != (r3.Vec{})
}

// prismReading is sweep's node with pp as its record: what the attribution of a result's faces reads. It has no handle,
// so no route that meshes or publishes an operand may take it.
func prismReading(sweep *topo.Body, pp prismrecord.Payload) *topo.Body {
	return &topo.Body{Solid: sweep.Solid, Origin: sweep.Origin, Kind: sweep.Kind, Doc: sweep.Doc, Lumps: sweep.Lumps, Payload: pp}
}

// analyticRoutes is Analytic's dispatch over the routes, before attribution.
func analyticRoutes(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks) (*topo.Body, bool, error) {
	if n, ok, err := loftmirror.Union(ctx, op, env, hooks.Verified,
		a, b); err != nil {
		return nil, false, err
	} else if ok {
		return n, true, nil
	}
	if n, ok, err := loftmirror.ThroughBoreCut(ctx, op, env, hooks.Verified,
		a, b); err != nil {
		return nil, false, err
	} else if ok {
		return n, true, nil
	}
	if n, ok, err := loftcylinder.MirrorUnion(ctx, op, env, hooks.Verified,
		a, b); err != nil {
		return nil, false, err
	} else if ok {
		return n, true, nil
	}
	if n, ok, err := loftcylinder.JoinUnion(ctx, op, env, hooks.Verified,
		a, b); err != nil {
		return nil, false, err
	} else if ok {
		return n, true, nil
	}
	if n, ok, err := revolveshell.SectorCylinderCut(ctx, op, env,
		a, b); err != nil {
		return nil, false, err
	} else if ok {
		return n, true, nil
	}
	if n, ok, err := revolveshell.SectorTrimCut(ctx, op, env, a, b); err != nil {
		return nil, false, err
	} else if ok {
		return n, true, nil
	}
	if n, ok, err := loftcylinder.MirrorBoreCut(ctx, op, env, hooks.Verified,
		a, b); err != nil {
		return nil, false, err
	} else if ok {
		return n, true, nil
	}
	if n, ok, err := loftcylinder.JoinBoreCut(ctx, op, env, hooks.Verified,
		a, b); err != nil {
		return nil, false, err
	} else if ok {
		return n, true, nil
	}
	if n, ok, err := revolveshell.NextSectorUnion(ctx, op, env, a, b); err != nil {
		return nil, false, err
	} else if ok {
		return n, true, nil
	}
	if n, ok, err := revolveshell.SectorUnion(ctx, op, env, a, b); err != nil {
		return nil, false, err
	} else if ok {
		return n, true, nil
	}
	if n, ok, err := revolveplan.PointConeBoolean(ctx, op, env, a, b, hooks.MatchingFaces); err != nil {
		if _, ok := errors.AsType[*meshbool.BooleanExpectedError](err); ok {
			err = hooks.AsBooleanError(op, err)
		}
		return nil, false, err
	} else if ok {
		return n, true, nil
	}
	if n, ok, err := loftfacestrim.ConeHeelBoolean(ctx, op, env, hooks.Mesher,
		a, b); err != nil {
		return nil, false, hooks.AsBooleanError(op, err)
	} else if ok {
		return n, true, nil
	}
	// Table X (agent-docs/surface-design.md §11): a sheet operand in either position
	// is a plain decaderr.ErrUnsupported, never a BooleanError — without this a sheet
	// falls through to prismboolean.Try below, which type-asserts prismPayload
	// and a sheet still carries one, producing a confidently-wrong solid.
	if err := refuseSheetOperand(a, op.String()); err != nil {
		return nil, false, err
	}
	if err := refuseSheetOperand(b, op.String()); err != nil {
		return nil, false, err
	}
	// A rebuild from the held loops would drop the cavity displacement.
	// Keep the sheet refusals above and use the bounded mesh for solid pairs.
	if needsInsetMesh(a, b) {
		return nil, false, ctx.Err()
	}
	// A tapered body clipped by a half-space along its sweep stays a draft, with
	// the new flat wall kept vertical (agent-docs/modify-design.md Part D §10.3a).
	if op == meshbool.OpIntersect && !hooks.Ordinary && hooks.Partial != nil {
		dp, ok, err := prismboolean.TryDraftClip(ctx, a.Payload, b.Payload)
		if err != nil {
			return nil, false, err
		}
		if ok {
			chord, err := booleaneval.OperandChordOf(ctx, op, a, b, !isDraft(a))
			if err != nil {
				return nil, false, ctx.Err()
			}
			// Half the mesh Boolean's chord: its late bound reads a little under the chord it was built at.
			dp.MeshChord = chord / 2
			node, err := draftrecord.Build(ctx, env, dp)
			if err == nil {
				if built, held := node.Payload.(draftrecord.Payload); held {
					refusal, err := capblend.OccupiedVolumeAdmission(proofbound.NewWorkBudget(ctx), built.Band())
					if err != nil {
						return nil, false, err
					}
					if refusal == nil {
						*hooks.Partial, *hooks.FinerMesh = true, true
						return node, true, ctx.Err()
					}
				}
			}
			if ctxErr := ctx.Err(); ctxErr != nil {
				return nil, false, ctxErr
			}
		}
	}
	// A tapered body cut through along its sweep stays a draft, with the new
	// hole's walls kept vertical (agent-docs/modify-design.md Part D §10.3).
	if op == meshbool.OpCut && !hooks.Ordinary {
		dp, ok, err := prismboolean.TryDraftThroughCut(ctx, a.Payload, b.Payload)
		if err != nil {
			return nil, false, err
		}
		if ok {
			node, err := draftrecord.Build(ctx, env, dp)
			if err == nil {
				if hooks.Partial != nil {
					*hooks.Partial = true
				}
				return node, true, ctx.Err()
			}
			if ctxErr := ctx.Err(); ctxErr != nil {
				return nil, false, ctxErr
			}
		}
	}
	// agent-docs/prism-boolean-design.md Part A: a Union of axial extrusions
	// between the same two planes is the extrusion of the 2D union of their
	// sections, when some section holds a free-form segment the analytic prism
	// routes below do not read. ok=false is a miss, never an error.
	if op == meshbool.OpUnion {
		if n, ok, err := axialsection.UnionMany(ctx, env, []*topo.Body{a, b}); err != nil {
			return nil, false, err
		} else if ok {
			return n, true, nil
		}
	}
	if pp, ok, err := prismboolean.TryAxialLoftUnion(ctx, op, a.Payload, b.Payload); err != nil {
		if errors.Is(err, decaderr.ErrUnsupported) {
			return nil, false, hooks.AsBooleanError(op, meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err))
		}
		return nil, false, err
	} else if ok {
		return found(prismboolean.AnalyticBody(ctx, env, pp))
	}
	// agent-docs/prism-boolean-design.md: a reject-only analytic reduction for a
	// co-directional coplanar prism pair, dispatched ahead of the mesh path
	// for Union's select-all/merge/chain path (§4.2) and Cut/Intersect's
	// clean-nesting structural match (§4.2). ok=false is never an error —
	// the pair falls back to the unchanged mesh path below exactly as it did
	// before this design existed. A non-nil err here is a genuine, typed
	// analytic-resolution refusal (§3.4) and must propagate rather than
	// reroute to the mesh path: an decaderr.ErrUnsupported refusal becomes the public
	// BooleanUnsupportedContact below, preserving errors.Is(err,
	// decaderr.ErrUnsupported); ErrDegenerate and ErrUnrecordableProfile pass through
	// unwrapped, keeping their own documented sentinels.
	if n, ok, err := prismPair(ctx, op, env, prismrecord.OwnedPayload(a), prismrecord.OwnedPayload(b), hooks); ok || err != nil {
		return n, ok, err
	}
	if n, ok, err := fillHoles(ctx, op, env, a, b, hooks); ok || err != nil {
		return n, ok, err
	}
	// A Cut reads a cup as the stacked record it stores, as a Union does, where the tool stays clear of its outline.
	target := a.Payload
	if op == meshbool.OpCut {
		var err error
		if target, err = prismboolean.CupCutTarget(ctx, a.Payload, b.Payload); err != nil {
			return nil, false, err
		}
	}
	if n, ok, err := cavityUnion(ctx, op, env, a, b, hooks); ok || err != nil {
		return n, ok, err
	}
	if n, ok, err := fusedBoreUnion(ctx, op, env, a.Payload, b.Payload, hooks); ok || err != nil {
		return n, ok, err
	}
	if n, ok, err := recordRoutes(ctx, op, env, target, b.Payload, hooks); ok || err != nil {
		return n, ok, err
	}
	if op == meshbool.OpCut {
		// agent-docs/sweep-design.md §19: a full revolution about one straight
		// span's line cuts that span of a round composite Sweep exactly.
		if n, ok, err := sweeprecord.AxialCut(ctx, env, a, b); err != nil {
			return nil, false, err
		} else if ok {
			return n, true, nil
		}
		candidate, ok, err := revolvebore.Prepare(ctx, a, b)
		if err != nil {
			return nil, false, err
		}
		if ok {
			return found(revolvebore.Build(ctx, env, revolvebore.Payload{Candidate: candidate}))
		}
	}
	// agent-docs/prism-boolean-design.md Part G §3 class B: a perpendicular pair with a
	// prism, stacked or brep operand builds a brep body (or, for Intersect, a
	// prism). Same contract as above.
	if body, ok, err := classBRoute(ctx, op, env, target, b.Payload, hooks); ok || err != nil {
		return body, ok, err
	}
	if body, ok, err := commonAxisRevolve(ctx, op, env, a, b, hooks); err != nil {
		if errors.Is(err, decaderr.ErrUnsupported) {
			return nil, false, hooks.AsBooleanError(op, meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err))
		}
		return nil, false, err
	} else if ok {
		return body, true, nil
	}
	// agent-docs/coplanar-contact-design.md §29.8: a turned part between two caps of a prism whose holes run through it.
	if hooks.Inset && op == meshbool.OpIntersect {
		if body, ok, err := revolveinset.Common(ctx, env, a, b); err != nil || ok {
			return body, ok, err
		}
	}
	// agent-docs/coplanar-contact-design.md §29.6, §29.7: a prism or a turned body less a turned part along its axis, and a
	// bent bar less a bore along it.
	if hooks.Inset && op == meshbool.OpCut {
		if body, ok, err := revolveinset.Cut(ctx, env, a, b); err != nil || ok {
			return body, ok, err
		}
		// §29.17: a turned body with a flat floor less a prism whose arc lies on that floor's rim.
		if body, ok, err := revolveinset.Floor(ctx, env, a, b); err != nil || ok {
			return body, ok, err
		}
		if body, ok, err := pipejoin.Bore(ctx, env, a, b); err != nil || ok {
			return body, ok, err
		}
	}
	// agent-docs/coplanar-contact-design.md §29.7: a prism and a bent bar that stands on it.
	if hooks.Inset && op == meshbool.OpUnion {
		if body, ok, err := pipejoin.Join(ctx, env, a, b); err != nil || ok {
			return body, ok, err
		}
	}
	if body, ok, err := hooks.DirectShellUnion(ctx, op, env, a, b); err != nil {
		return nil, false, err
	} else if ok {
		return body, true, nil
	}
	// agent-docs/prism-boolean-design.md Part G §3 "A1 from remembered sources":
	// a joined body whose own section no route above takes is built again from
	// the prisms it came from.
	if body, ok, err := prismboolean.RebuildStacked(ctx, op, env, a, b); ok || err != nil {
		return body, ok, err
	}
	if body, ok, err := ownPlaneRoute(ctx, op, env, target, b.Payload, hooks); ok || err != nil {
		return body, ok, err
	}
	if body, ok, err := insideRoundWalls(ctx, op, env, a.Payload, b.Payload, hooks); ok || err != nil {
		return body, ok, err
	}
	return planarChamferCut(ctx, op, env, a, b, hooks)
}

// insideRoundWalls is class B for a tool beside or inside round walls along its sweep (agent-docs/prism-boolean-design.md
// Part G §3 "Tool inside a round wall"). It is the last exact route, so every pair another one takes keeps its result,
// and whatever it does not build takes the mesh path. Only cancellation is an error. Any operation but a Cut or a Union
// is a miss. Every record it builds has another result with Ordinary, so it sets Partial.
func insideRoundWalls(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b topo.Payload,
	hooks Hooks) (*topo.Body, bool, error) {
	if hooks.Ordinary || a == nil || b == nil || op != meshbool.OpCut && op != meshbool.OpUnion {
		return nil, false, nil
	}
	payload, ok, err := classbgeom.InsideRoundWalls(ctx, op, a, b, a.Transform())
	corner := false
	if err == nil && !ok && op == meshbool.OpUnion && hooks.Partial != nil {
		// "Corner union": two prisms that overlap at a corner.
		payload, ok, err = classbgeom.CornerUnion(ctx, a, b, a.Transform())
		corner = ok
	}
	if err != nil || !ok {
		return nil, false, ctx.Err()
	}
	body, err := prismboolean.AnalyticBody(ctx, env, payload)
	if err != nil {
		return nil, false, ctx.Err()
	}
	if hooks.Partial != nil {
		*hooks.Partial, *hooks.FinerMesh = true, true
	}
	// A displaced body with blended loops is meshed once more by each later pair that reads the Ordinary mesh, which runs
	// the cut again. Its record meshes as fine, so only an Intersect, which states a wider bound from it, reads that mesh.
	if op == meshbool.OpCut && hooks.MeetOnMesh != nil && hasBands(payload) && displacedSection(payload) {
		*hooks.MeetOnMesh = true
		if hooks.Partial != nil {
			*hooks.FinerMesh = false
		}
	}
	if corner && hooks.BlendFirst != nil {
		*hooks.BlendFirst = true
	}
	return body, true, nil
}

// classBRoute builds classB's record. A record that does not build is a miss when the mesh path took its pair before
// class B did (classbgeom.OfPayloadsOrMesh), and when the build cannot place its cavity in a lump.
func classBRoute(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b topo.Payload,
	hooks Hooks) (*topo.Body, bool, error) {
	payload, orMesh, ok, err := classB(ctx, op, a, b, hooks)
	if err != nil {
		if errors.Is(err, decaderr.ErrUnsupported) {
			err = hooks.AsBooleanError(op, meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err))
		}
		return nil, false, err
	}
	if !ok || orMesh && hooks.Ordinary {
		return nil, false, nil
	}
	if hooks.Ordinary && hasBands(payload) { // an operand of another record type can bring the bands
		return nil, false, nil
	}
	body, err := prismboolean.AnalyticBody(ctx, env, payload)
	if orMesh && errors.Is(err, decaderr.ErrUnsupported) || errors.Is(err, breprecord.ErrCavityOwner) {
		return nil, false, nil
	}
	if err == nil && hooks.Partial != nil && (orMesh || hasBands(payload)) {
		*hooks.Partial = true
		*hooks.FinerMesh = op != meshbool.OpCut || !hasBands(a)
	}
	return found(body, err)
}

// ownPlaneRoute is a Boolean with an operand on its own plane (agent-docs/prism-boolean-design.md §3.1 "Tool on its
// own plane"). Any other operation is a miss.
// ownPlaneRoute runs the routes of a tool drawn on a plane of its own. A joined record with a displaced section
// refuses some operations that the mesh of the pair takes, so it sets Partial and FinerMesh, and a caller that keeps no
// mesh takes the mesh path instead.
func ownPlaneRoute(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b topo.Payload,
	hooks Hooks) (*topo.Body, bool, error) {
	ownPlane := prismboolean.OwnPlaneCut
	switch op {
	case meshbool.OpCut:
	case meshbool.OpUnion:
		ownPlane = prismboolean.OwnPlaneUnion
	case meshbool.OpIntersect:
		ownPlane = prismboolean.OwnPlaneIntersect
	default:
		return nil, false, nil
	}
	payload, ok, err := ownPlane(ctx, a, b)
	if err != nil || !ok {
		return nil, false, err
	}
	displaced := displacedSection(payload)
	if displaced && (hooks.Ordinary || hooks.Partial == nil) {
		return nil, false, nil
	}
	body, err := prismboolean.AnalyticBody(ctx, env, payload)
	if op != meshbool.OpCut && prismcells.TrialDeclined(err) {
		// A record the build does not take keeps the mesh path, as a miss does.
		return nil, false, ctx.Err()
	}
	if displaced && err == nil {
		*hooks.Partial, *hooks.FinerMesh = true, true
	}
	return found(body, err)
}

// displacedSection reports whether a stacked prism or a BRep carries a section displacement.
func displacedSection(payload topo.Payload) bool {
	switch p := payload.(type) {
	case stackedrecord.Payload:
		return p.SectionDelta != 0
	case breprecord.Payload:
		return p.SectionDelta() != 0
	}
	return false
}

// prismPair is the co-directional prism pair (agent-docs/prism-boolean-design.md §4).
func prismPair(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b topo.Payload,
	hooks Hooks) (*topo.Body, bool, error) {
	if pp, ok, err := prismboolean.Try(ctx, op, a, b); err != nil {
		if errors.Is(err, decaderr.ErrUnsupported) {
			return nil, false, hooks.AsBooleanError(op, meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err))
		}
		return nil, false, err
	} else if ok {
		body, err := prismboolean.AnalyticBody(ctx, env, pp)
		if err != nil {
			if ctx.Err() == nil && prismcells.LevelsNeedSharedMotion(ctx, op, a, b) {
				// The mesh path takes this pair where the build does not.
				return nil, false, nil
			}
			return nil, false, err
		}
		if err := ctx.Err(); err != nil {
			return nil, false, err
		}
		return body, true, nil
	}
	return nil, false, nil
}

// fillClearance is how many pair chord tolerances a plug must clear every wall by. The chords of two walls stay apart
// beyond two.
const fillClearance = 4

// fillHoles is the Union that fills holes (agent-docs/prism-boolean-design.md §4.2). Ordinary reads the mesh, and a
// result keeps that mesh beside the record for the operations that refuse it.
func fillHoles(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks) (*topo.Body, bool, error) {
	if op != meshbool.OpUnion || hooks.Ordinary || hooks.Partial == nil {
		return nil, false, nil
	}
	chord, _, err := booloperand.PairChord(ctx, a, b)
	if err != nil {
		return nil, false, ctx.Err() // the mesh route states any refusal
	}
	pp, ok, err := prismcells.FillHoles(ctx, prismrecord.OwnedPayload(a), prismrecord.OwnedPayload(b), fillClearance*chord)
	if err != nil || !ok {
		return nil, false, err
	}
	body, err := prismboolean.AnalyticBody(ctx, env, pp)
	if err != nil {
		return nil, false, ctx.Err() // a record the build does not take keeps the later routes
	}
	*hooks.Partial = true
	return body, true, ctx.Err()
}

// fusedBoreUnion joins two prisms of one holed section into one prism (agent-docs/prism-boolean-design.md Part G
// "One holed section"). Only Analytic's own pair takes it, which names the joined walls (boolupstream.AttachFused).
func fusedBoreUnion(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b topo.Payload,
	hooks Hooks) (*topo.Body, bool, error) {
	if op != meshbool.OpUnion || hooks.fused == nil {
		return nil, false, nil
	}
	payload, ok, err := prismboolean.TryFusedBoreUnion(ctx, a, b)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, hooks.AsBooleanError(op, meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err))
	}
	if err != nil || !ok {
		return nil, false, err
	}
	body, err := prismboolean.AnalyticBody(ctx, env, payload)
	if err != nil {
		return nil, false, err
	}
	*hooks.fused = true
	return body, true, ctx.Err()
}

// recordRoutes runs the prism, stacked and loft bore routes that read nothing but the operands' records.
func recordRoutes(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b topo.Payload,
	hooks Hooks) (*topo.Body, bool, error) {
	if op == meshbool.OpUnion {
		if payload, ok, err := prismboolean.TryFacePatchUnion(ctx, a, b); err != nil {
			if errors.Is(err, decaderr.ErrUnsupported) {
				return nil, false, hooks.AsBooleanError(op, meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err))
			}
			return nil, false, err
		} else if ok {
			return found(prismboolean.AnalyticBody(ctx, env, payload))
		}
		// agent-docs/prism-boolean-design.md Part G §3 A1: unequal sweep intervals that
		// overlap or touch build a stacked prism, or a brep where an
		// interface is flush or crossing. Same contract as above.
		if payload, ok, err := prismboolean.TryStackedUnion(ctx, a, b); err != nil {
			if errors.Is(err, decaderr.ErrUnsupported) {
				return nil, false, hooks.AsBooleanError(op, meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err))
			}
			return nil, false, err
		} else if ok {
			body, err := prismboolean.AnalyticBody(ctx, env, payload)
			if err != nil {
				return nil, false, err
			}
			if err := ctx.Err(); err != nil {
				return nil, false, err
			}
			return body, true, nil
		}
		// agent-docs/prism-boolean-design.md Part G §3 A5: a prism-group operand, or
		// survivors that close into several disjoint loops.
		if payload, ok, err := prismboolean.TryGroupUnion(ctx, a, b); err != nil {
			if errors.Is(err, decaderr.ErrUnsupported) {
				return nil, false, hooks.AsBooleanError(op, meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err))
			}
			return nil, false, err
		} else if ok {
			return found(prismboolean.AnalyticBody(ctx, env, payload))
		}
	}
	if op == meshbool.OpCut {
		if node, ok, err := loftrecord.ThroughBoreCut(ctx, env, a, b); err != nil {
			return nil, false, err
		} else if ok {
			return node, true, nil
		}
		if sp, ok, err := prismboolean.TryStackedThroughCut(ctx, a, b); err != nil {
			if errors.Is(err, decaderr.ErrUnsupported) {
				return nil, false, hooks.AsBooleanError(op, meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err))
			}
			return nil, false, err
		} else if ok {
			body, err := stackedrecord.Build(ctx, env, sp, stackedrecord.OwnPlan{})
			if err != nil {
				return nil, false, err
			}
			if err := ctx.Err(); err != nil {
				return nil, false, err
			}
			return body, true, nil
		}
		if sp, ok, err := prismboolean.TryStackedBlindCut(ctx, a, b); err != nil {
			if errors.Is(err, decaderr.ErrUnsupported) {
				return nil, false, hooks.AsBooleanError(op, meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err))
			}
			return nil, false, err
		} else if ok {
			body, err := stackedrecord.Build(ctx, env, sp, stackedrecord.OwnPlan{})
			if err != nil {
				return nil, false, err
			}
			if err := ctx.Err(); err != nil {
				return nil, false, err
			}
			return body, true, nil
		}
		// agent-docs/prism-boolean-design.md Part G §3 A8: opposed pockets that
		// overlap in plan at the interface the tool ends at.
		if bp, ok, err := prismboolean.TryOpposedBlindCut(ctx, a, b); err != nil {
			return nil, false, err
		} else if ok {
			return found(prismboolean.AnalyticBody(ctx, env, bp))
		}
		if bp, ok, err := prismboolean.TryCrossingBlindCut(ctx, a, b); err != nil {
			return nil, false, err
		} else if ok {
			return found(prismboolean.AnalyticBody(ctx, env, bp))
		}
		if sp, ok, err := prismboolean.TryBlindStackedCut(ctx, a, b); err != nil {
			if errors.Is(err, decaderr.ErrUnsupported) {
				return nil, false, hooks.AsBooleanError(op, meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err))
			}
			return nil, false, err
		} else if ok {
			body, err := stackedrecord.Build(ctx, env, sp, stackedrecord.OwnPlan{})
			if err != nil {
				return nil, false, err
			}
			if err := ctx.Err(); err != nil {
				return nil, false, err
			}
			return body, true, nil
		}
		// agent-docs/prism-boolean-design.md Part G §3 A5: a prism-group tool.
		if pp, ok, err := prismboolean.TryGroupCut(ctx, a, b); err != nil {
			if errors.Is(err, decaderr.ErrUnsupported) {
				return nil, false, hooks.AsBooleanError(op, meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err))
			}
			return nil, false, err
		} else if ok {
			return found(prismboolean.AnalyticBody(ctx, env, pp))
		}
	}
	return nil, false, nil
}

// found adapts a builder's (body, error) result to a route hit.
func found(b *topo.Body, err error) (*topo.Body, bool, error) {
	if err != nil {
		return nil, false, err
	}
	return b, true, nil
}

// Body builds a Boolean's result body under env's producer identity without
// touching the document: no operand is retired and nothing is registered. The
// caller commits what it returns; Patterned's Union fallback chains it over
// instances not yet registered and commits only the last result. a and b must
// belong to one document.
func Body(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body, hooks Hooks) (*topo.Body, error) {
	return BodyScaled(ctx, op, env, a, b, hooks, 1)
}

// BodyScaled runs a fresh ordinary pair pipeline with a smaller operand chord
// and no shared replay meter.
func BodyScaled(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks, scale float64) (*topo.Body, error) {
	if confirm, asError := hooks.ConfirmEmpty, hooks.AsBooleanError; confirm != nil {
		hooks.ConfirmEmpty = nil
		hooks.AsBooleanError = func(op meshbool.OperationKind, err error) error { return asError(op, confirm(ctx, op, a, b, err)) }
	}
	if n, ok, err := Analytic(ctx, op, env, a, b, hooks); err != nil {
		return nil, err
	} else if ok {
		return n, nil
	}
	// agent-docs/prism-boolean-design.md Part L: a result that is one operand or nothing.
	if !hooks.Ordinary && !hooks.MatchingFaces && !needsInsetMesh(a, b) {
		// A Split piece whose plane provably crosses the target skips the search for a lying pair.
		if hooks.crossing = splitCrossing(ctx, op, a, b, hooks); !hooks.crossing.straddles {
			if n, ok, err := lyingpair.Boolean(ctx, op, env, a, b); err != nil {
				return nil, hooks.AsBooleanError(op, err)
			} else if ok {
				if hooks.Partial != nil {
					*hooks.Partial = true
				}
				return n, nil
			}
		}
	}
	// agent-docs/prism-boolean-design.md Part L: a join of solids that are apart keeps both records.
	if hooks.Inset && op == meshbool.OpUnion {
		if n, ok, err := apartrecord.Union(ctx, env, a, b); err != nil {
			return nil, hooks.AsBooleanError(op, err)
		} else if ok {
			return n, nil
		}
	}
	// agent-docs/prism-boolean-design.md Part G §3 A9: a notch whose outline is tangent to the target's at a recorded
	// vertex of both has an exact build, which the mesh path can only chord.
	if op == meshbool.OpCut && prismboolean.TangentNotch(a.Payload, b.Payload) {
		notched, ok, err := sideNotch(ctx, env, a, b, false)
		if ctxErr := ctx.Err(); ctxErr != nil {
			return nil, ctxErr
		}
		if err == nil && ok {
			return notched, nil
		}
	}

	// A tool that Transform placed, read in the receiver's frame.
	if n, ok, err := placedToolRoutes(ctx, op, env, a, b, hooks); err != nil {
		return nil, err
	} else if ok {
		return n, nil
	}

	if n, ok, err := sideNotchLast(ctx, op, env, a, b, hooks); err != nil {
		return nil, err
	} else if ok {
		return n, nil
	}

	if n, ok, err := roundWallCut(ctx, op, env, a, b, hooks); err != nil {
		return nil, err
	} else if ok {
		return n, nil
	}

	// Every route above keeps what this record would refuse, so it takes only a pair they all miss.
	if op == meshbool.OpCut {
		if body, ok, err := blindPocket(ctx, env, a, b, hooks); err != nil {
			return nil, err
		} else if ok {
			return body, nil
		}
		if body, ok, err := throughBore(ctx, env, a, b, hooks); err != nil {
			return nil, err
		} else if ok {
			return body, nil
		}
	}

	if n, ok, err := ringCut(ctx, op, env, a, b, hooks); err != nil {
		return nil, err
	} else if ok {
		return n, nil
	}

	if n, ok, err := counterboreCut(ctx, op, env, a, b, hooks); err != nil {
		return nil, err
	} else if ok {
		return n, nil
	}

	if op == meshbool.OpCut {
		if body, ok, err := overrunBore(ctx, env, a, b, hooks); err != nil {
			return nil, err
		} else if ok {
			return body, nil
		}
	}

	if n, ok, err := crossing(ctx, op, env, a, b, hooks); err != nil {
		return nil, err
	} else if ok {
		return n, nil
	}

	if hooks.NoMesh {
		return nil, ErrNoRoute
	}

	// The mesh that an earlier step gives is finer than one of the whole record at this pair's chord. A tilted cut of a prism
	// reads the record itself.
	if hooks.StoredMeshes != nil && (op == meshbool.OpUnion || !tiltedcut.Candidate(a, b)) {
		ma, mb, changed, err := hooks.StoredMeshes(ctx, a, b)
		if err != nil {
			return nil, err
		}
		if changed {
			body, err := meshPair(ctx, op, env, ma, mb, hooks, scale)
			if err == nil || ctx.Err() != nil {
				*hooks.OfStored = err == nil
				return body, err
			}
		}
	}
	return meshPair(ctx, op, env, a, b, hooks, scale)
}

// crossing is the common part of two extrusions whose sweeps are at right angles (agent-docs/cross-extrusion-design.md). It
// takes only a pair that no other route builds, for a caller that puts the mesh Boolean off. A record that does not build is
// a miss.
func crossing(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body, hooks Hooks) (*topo.Body, bool, error) {
	if op != meshbool.OpIntersect || hooks.Ordinary || hooks.MatchingFaces || !hooks.Inset || hooks.Partial == nil || MeshOnly(ctx) {
		return nil, false, nil
	}
	p, ok, err := crossprism.Of(ctx, a, b)
	if err != nil || !ok {
		return nil, false, err
	}
	body, err := crossprism.Build(ctx, env, p)
	if err != nil {
		return nil, false, ctx.Err()
	}
	*hooks.Partial = true
	return body, true, nil
}

// roundWallCut is the keyway closed inside a plain round prism's height (agent-docs/prism-boolean-design.md Part G §3
// "Keyway in a plain round prism"). It takes only a pair that no other route builds. Ordinary leaves that pair to the
// mesh, so it sets Partial.
func roundWallCut(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks) (*topo.Body, bool, error) {
	if hooks.Ordinary || hooks.MatchingFaces || op != meshbool.OpCut || MeshOnly(ctx) {
		return nil, false, nil
	}
	body, ok, err := prismboolean.CutRoundWall(ctx, env, a, b)
	if err != nil || !ok {
		return nil, false, err
	}
	if err := boolupstream.Attach(ctx, op, body, a, b); err != nil {
		return nil, false, err
	}
	if hooks.Partial != nil {
		*hooks.Partial, *hooks.FinerMesh = true, true
	}
	if hooks.BlendOnMesh != nil {
		*hooks.BlendOnMesh = true // a blend of the same edges states a tighter bound on the ordinary mesh
	}
	return body, true, nil
}

// counterboreCut widens one circular hole of a brep body with blended loops, or of a prism with chamfered cap loops,
// down to a floor inside the hole's wall (agent-docs/prism-boolean-design.md Part G §3 "Counterbore of a banded body").
// It takes only a pair that every other route misses. A record that does not build is a miss. The ordinary mesh stays beside the record for the operations
// that refuse it, so a result sets Partial.
func counterboreCut(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks) (*topo.Body, bool, error) {
	if op != meshbool.OpCut || hooks.Ordinary || hooks.MatchingFaces || hooks.Partial == nil || MeshOnly(ctx) ||
		needsInsetMesh(a, b) {
		return nil, false, nil
	}
	host := a.Payload
	if chamfered, ok := host.(capblend.Payload); ok {
		// The restatement builds every contour, so only a round tool wider than a round hole asks for it.
		if !widensHole(chamfered.Profile, b.Payload) {
			return nil, false, nil
		}
		bp, ok, err := breprecord.OfCapBlend(ctx, chamfered)
		if err != nil || !ok {
			return nil, false, ctx.Err()
		}
		host = bp
	}
	if target, ok := host.(breprecord.Payload); !ok || len(target.LoopBands) == 0 {
		return nil, false, nil
	}
	tool := b.Payload
	// host is a BRep, into whose frame no tool is stated with a radius charge.
	if placed, _, ok, err := prismboolean.ToolInFrame(ctx, host, b.Payload); err != nil {
		return nil, false, ctx.Err()
	} else if ok {
		tool = placed
	}
	record, ok, err := classbgeom.Counterbore(ctx, host, tool)
	if err != nil || !ok {
		return nil, false, ctx.Err()
	}
	body, err := prismboolean.AnalyticBody(ctx, env, record)
	if err != nil {
		return nil, false, ctx.Err()
	}
	if err := boolupstream.Attach(ctx, op, body, a, b); err != nil {
		return nil, false, err
	}
	*hooks.Partial, *hooks.FinerMesh = true, true
	return body, true, nil
}

// widensHole reports whether tool is a prism of one whole circle wider than some circular hole of profile.
func widensHole(profile momentinput.Profile, tool topo.Payload) bool {
	pp, ok := tool.(prismrecord.Payload)
	if !ok || len(pp.Profile.Holes) != 0 || len(pp.Profile.Outer.Segments) != 1 {
		return false
	}
	circle, ok := pp.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	return ok && slices.ContainsFunc(profile.Holes, func(loop momentinput.LoopRecord) bool {
		if len(loop.Segments) != 1 {
			return false
		}
		hole, ok := loop.Segments[0].(sectionrecord.CircleSeg)
		return ok && hole.Radius.Base() < circle.Radius.Base()
	})
}

// plainCylinder reports whether p is a prism of one whole circle with no hole.
func plainCylinder(p topo.Payload) bool {
	pp, ok := p.(prismrecord.Payload)
	if !ok || len(pp.Profile.Holes) != 0 || len(pp.Profile.Outer.Segments) != 1 {
		return false
	}
	_, ok = pp.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	return ok
}

// drillOrBox reports whether p is a prism without holes of one whole circle, or of one rectangle along its sketch's axes.
func drillOrBox(p topo.Payload) bool {
	pp, ok := p.(prismrecord.Payload)
	if !ok || len(pp.Profile.Holes) != 0 {
		return false
	}
	_, box := momentinput.AxisRectangle(pp.Profile)
	return box || plainCylinder(p)
}

// turnedBRepTool reports whether target is a BRep and tool is placed with other axes. A translation alone does not
// count: the mesh of a translated pocket retains the rows on a rounded end that a later blend reads.
func turnedBRepTool(target, tool topo.Payload) bool {
	_, ok := target.(breprecord.Payload)
	return ok && tool != nil && target.Transform().Basis() != tool.Transform().Basis()
}

// placedToolRoutes runs the prism routes of a Cut again for a tool that Transform placed otherwise than the target, stated in
// the target's frame and placement (agent-docs/prism-boolean-design.md §3.1 "Tool on its own plane"), for a BRep in that
// frame with its axes taken in turn. A plain cylinder takes every tool; another prism, and a stack, a drill or a box. A
// BRep takes only a tool with other axes (turnedBRepTool). It runs after every other exact route, so every pair one of them
// takes keeps its result. Newly admitted pairs keep the mesh when their displaced section would hide the retained blends.
// The pair took the mesh path before, so whatever it does not build still does, and only
// cancellation is an error. Every record it builds has another result with Ordinary, so it sets Partial.
func placedToolRoutes(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks) (*topo.Body, bool, error) {
	_, meshOnly := ctx.Value(meshOnlyKey{}).(struct{})
	if meshOnly || hooks.Ordinary || op != meshbool.OpCut || needsInsetMesh(a, b) {
		return nil, false, nil
	}
	cylinder := plainCylinder(a.Payload)
	if _, brep := a.Payload.(breprecord.Payload); brep {
		if !turnedBRepTool(a.Payload, b.Payload) {
			return nil, false, nil
		}
	} else if !cylinder && !drillOrBox(b.Payload) {
		return nil, false, nil
	}
	meet := false
	placing := hooks
	placing.MeetOnMesh = &meet // set on hooks only where a route keeps its result
	body, ok, err := placedPrism(ctx, op, env, a, b, placing)
	if err == nil && !ok {
		body, ok, err = placedEdgePockets(ctx, env, a.Payload, b.Payload)
	}
	if err != nil || !ok {
		return nil, false, ctx.Err()
	}
	if !cylinder && !placedToolKeepsBlends(ctx, body) {
		return nil, false, ctx.Err()
	}
	if hooks.Partial != nil {
		*hooks.Partial, *hooks.FinerMesh = true, !meet
	}
	if meet && hooks.MeetOnMesh != nil {
		*hooks.MeetOnMesh = true
	}
	if err := boolupstream.Attach(ctx, op, body, a, b); err != nil {
		return nil, false, err
	}
	if err := prismboolean.RememberSources(ctx, op, body, []*topo.Body{a, b}); err != nil {
		return nil, false, err
	}
	return body, true, nil
}

func placedPrism(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks) (*topo.Body, bool, error) {
	tool, radius, ok, err := prismboolean.PlacedTool(ctx, a.Payload, b.Payload, true)
	// These routes build their own bodies, so none of them can charge a turned tool's radius.
	if err != nil || !ok || radius != 0 {
		return nil, false, ctx.Err()
	}
	trial := hooks
	trial.Partial, trial.FinerMesh = nil, nil
	body, ok, err := prismPair(ctx, op, env, prismrecord.OwnedPayload(a), tool, trial)
	if !ok && err == nil {
		body, ok, err = recordRoutes(ctx, op, env, a.Payload, tool, trial)
	}
	if !ok && err == nil {
		body, ok, err = classBRoute(ctx, op, env, a.Payload, tool, trial)
	}
	if !ok && err == nil {
		body, ok, err = insideRoundWalls(ctx, op, env, a.Payload, tool, trial)
	}
	return body, ok, err
}

// Only try a different exact origin after the original placement misses.
// Keep this retry local to open pockets and attach the original operands.
func placedEdgePockets(ctx context.Context, env topo.Env, a, b topo.Payload) (*topo.Body, bool, error) {
	target, ok := a.(breprecord.Payload)
	tool, prism := b.(prismrecord.Payload)
	if !ok || !prism || len(tool.Profile.Outer.Segments) < 7 || tool.SectionDelta != 0 || tool.Z0Delta != 0 || tool.Z1Delta != 0 {
		return nil, false, nil
	}
	target, ok = classbgeom.PocketTarget(ctx, target)
	if !ok {
		return nil, false, ctx.Err()
	}
	placed, _, ok, err := prismboolean.PlacedTool(ctx, target, tool, true) // a BRep target takes no radius charge
	if err != nil || !ok {
		return nil, false, ctx.Err()
	}
	record, ok := classbgeom.EdgePockets(ctx, target, placed)
	if !ok {
		return nil, false, ctx.Err()
	}
	body, err := prismboolean.AnalyticBody(ctx, env, record)
	if err != nil {
		return nil, false, ctx.Err()
	}
	return body, true, nil
}

// placedToolKeepsBlends keeps displaced stacks and BReps on the mesh route.
// A displaced prism can still serve blends with its exact exterior loop.
func placedToolKeepsBlends(ctx context.Context, body *topo.Body) bool {
	if p, ok := body.Payload.(prismrecord.Payload); ok && p.SectionDelta != 0 {
		record, ok, err := prismrecord.CarrierRecordOf(proofbound.NewWorkBudget(ctx), body)
		return err == nil && ok && record.ExactLoop(0)
	}
	return !displacedSection(body.Payload)
}

// meshPair is BodyScaled after its exact routes.
func meshPair(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks, scale float64) (*topo.Body, error) {
	// A small overlap and a protruding cylindrical tool can each justify
	// a finer chord. Preserve the existing small-overlap fallback. For the
	// target-sized request retry only geometric refusals, and a work limit
	// where the target was meshed finer for it than the pair asks.
	if choice := booleaneval.PreferredCutChord(ctx, op, a, b); choice != booleaneval.PairDiameter {
		preferredHooks := hooks
		retry := choice == booleaneval.OverlapDiameter
		if choice == booleaneval.TargetDiameter {
			_, held := a.Payload.(facetedrecord.Payload)
			// The public error mapper may erase the evaluator's refusal tag.
			preferredHooks.AsBooleanError = func(op meshbool.OperationKind, cause error) error {
				retry = retryTargetChord(cause)
				if _, ok := errors.AsType[*proofbound.WorkLimitError](cause); ok || prismcells.IsWorkLimit(cause) {
					retry = !held
					return cause
				}
				return hooks.AsBooleanError(op, cause)
			}
		}
		body, err := meshBody(booleaneval.WithOverlapChord(ctx), op, env, a, b, preferredHooks, scale)
		if err == nil || ctx.Err() != nil || !retry {
			return body, err
		}
	}
	body, err := meshBody(booleaneval.WithoutOverlapChord(ctx), op, env, a, b, hooks, scale)
	if err == nil || ctx.Err() != nil || op != meshbool.OpCut || !errors.Is(err, decaderr.ErrUnsupported) {
		return body, err
	}
	// agent-docs/prism-boolean-design.md Part G §3 A9: a blind side notch, or a
	// blind pocket across holes of a target with any number of them, the mesh
	// path refused. It
	// runs after the mesh path, so a pair the mesh path builds keeps that
	// result and the readings that depend on it (Section from history, the
	// retained edge blend). A miss, or any refusal of its own, returns the mesh
	// path's refusal, so the caller's error is the one it got before A9.
	notched, ok, notchErr := sideNotch(ctx, env, a, b, false)
	if ctxErr := ctx.Err(); ctxErr != nil {
		return nil, ctxErr
	}
	if notchErr == nil && ok {
		return notched, nil
	}
	return nil, err
}

// needsInsetMesh keeps the trim restriction through group operations,
// faceted restatements and the side-notch fallback.
func needsInsetMesh(a, b *topo.Body) bool {
	return prismrecord.HasInset(a.Payload) || prismrecord.HasInset(b.Payload) ||
		booleaneval.HasInsetRim(a) || booleaneval.HasInsetRim(b)
}

// sideNotch builds general-boolean §3 A9's BRep for a Cut, with the planar
// faces' operand roles Analytic attaches to every analytic hit.
func sideNotch(ctx context.Context, env topo.Env, a, b *topo.Body, keepMesh bool) (*topo.Body, bool, error) {
	body, ok, err := sideNotchBody(ctx, env, a, b, keepMesh)
	if err != nil || !ok {
		return nil, false, err
	}
	if err := boolupstream.Attach(ctx, meshbool.OpCut, body, a, b); err != nil {
		return nil, false, err
	}
	return body, true, nil
}

// sideNotchBody is sideNotch without the operand roles.
func sideNotchBody(ctx context.Context, env topo.Env, a, b *topo.Body, keepMesh bool) (*topo.Body, bool, error) {
	if needsInsetMesh(a, b) {
		return nil, false, ctx.Err()
	}
	cut := prismboolean.TrySideNotchCut
	if keepMesh {
		cut = prismboolean.TrySideNotchWithMesh
	}
	bp, ok, err := cut(ctx, a.Payload, b.Payload)
	if err != nil || !ok {
		return nil, false, err
	}
	return found(prismboolean.AnalyticBody(ctx, env, bp))
}

// roundOutlines reads two round parts about one line by their outlines (agent-docs/prism-boolean-design.md Part M). It is
// after every other exact route, so a pair another one takes keeps its result, and like rebuildWide it sets Partial, so
// the mesh stays beside the records for the operations that refuse them.
func roundOutlines(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks) (*topo.Body, bool, error) {
	if hooks.Ordinary || needsInsetMesh(a, b) {
		return nil, false, nil
	}
	found, ok, err := turnedoutline.Boolean(ctx, op, env, a, b, hooks.Inset)
	if err != nil || !ok {
		return nil, false, err
	}
	if found.Empty {
		return nil, false, hooks.AsBooleanError(op, meshbool.ExpectedBoolean(meshbool.BooleanExpectedEmpty,
			fmt.Errorf("%w: the intersect result is empty", decaderr.ErrBooleanFailed)))
	}
	if hooks.Partial != nil {
		*hooks.Partial = true
	}
	return found.Body, true, nil
}

// sideNotchLast gives a Cut that no other exact route takes general-boolean §3 A9's BRep (a blind slot, notch or step
// open to a side of its target). It is last before the mesh path, so a pair another route takes keeps its result, and
// like rebuildWide it sets Partial, so the ordinary mesh stays beside the record, built when an operation first reads
// it. It admits nothing where the caller keeps no mesh (Partial is nil), and a refusal of A9's own leaves the pair to
// the mesh.
func sideNotchLast(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks) (*topo.Body, bool, error) {
	_, meshOnly := ctx.Value(meshOnlyKey{}).(struct{})
	if meshOnly || op != meshbool.OpCut || hooks.Ordinary || hooks.Partial == nil {
		return nil, false, nil
	}
	notched, ok, err := sideNotch(ctx, env, a, b, true)
	if ctxErr := ctx.Err(); ctxErr != nil {
		return nil, false, ctxErr
	}
	if err != nil || !ok {
		return nil, false, nil //nolint:nilerr // the mesh path takes the pair, and reports what it refuses
	}
	if err := prismboolean.RememberSources(ctx, op, notched, []*topo.Body{a, b}); err != nil {
		return nil, false, err
	}
	*hooks.Partial = true
	if hooks.MitreOnMesh != nil {
		*hooks.MitreOnMesh = true
	}
	return notched, true, nil
}

// retryTargetChord retries a geometric refusal at the original pair chord.
func retryTargetChord(err error) bool {
	if err == nil || errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) || prismcells.IsWorkLimit(err) {
		return false
	}
	if _, ok := errors.AsType[*proofbound.WorkLimitError](err); ok {
		return false
	}
	_, expected := errors.AsType[*meshbool.BooleanExpectedError](err)
	return expected || errors.Is(err, decaderr.ErrUnsupported)
}

// meshBody is BodyScaled's mesh pipeline at the chord ctx selects.
func meshBody(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body,
	hooks Hooks, scale float64) (*topo.Body, error) {
	var seat revolveseat.Seat
	seated := false
	if op == meshbool.OpUnion {
		var err error
		first, second := a, b
		if a, b, seat, err = seatedUnion(ctx, env, a, b); err != nil {
			return nil, hooks.AsBooleanError(op, err)
		}
		seated = a != first || b != second
	}
	var eval booleaneval.Evaluation
	var tilted bool
	var err error
	if !hooks.Ordinary {
		eval, tilted, err = booleaneval.TiltedCut(ctx, op, a, b, hooks.Mesher, scale, hooks.crossing.of(a, b))
	}
	if tilted && hooks.Partial != nil {
		*hooks.Partial = true
	}
	if err == nil && !tilted {
		eval, err = booleaneval.Evaluate(ctx, op, a, b, hooks.Mesher, scale, nil, nil)
	}
	if err != nil {
		if op == meshbool.OpCut && unmovedEmpty(err) {
			if lost := booleaneval.LostCutPoint(ctx, a, b, nil); lost != nil {
				err = lost
			}
		}
		return nil, hooks.AsBooleanError(op, err)
	}
	if seated {
		// A seated Union stands the clipped record in for a Revolve, so no operand face states the result
		// group's true patch (agent-docs/faceted-source-retention-design.md §3.6).
		for i := range eval.Payload.Groups {
			eval.Payload.Groups[i].PlaneRim = nil
		}
	}
	chargeSeat(&eval, seat, a, b)
	if op == meshbool.OpUnion && seat.Overhang == 0 {
		eval.Payload.ObliqueBoss = obliqueboss.Recognize(a, b)
		eval.Payload.PrismUnionFillet = facetedrecord.RecognizePrismUnionFillet(a, b)
	}
	if op == meshbool.OpCut {
		eval.Payload.CrossCylinderBore = crossbore.RecognizeBore(a, b)
	}
	if op == meshbool.OpIntersect && eval.Shift == nil {
		eval.Payload.Enclosure = booloperand.IntersectionEnclosure(a, b)
	}

	// Adjacent exact coplanar faces of the two operands become one face (agent-docs/union-face-merge-design.md).
	// A record proved against the unmerged face set (oblique boss, cross bore) and a shifted result's faces,
	// which carry the move, are left alone. PrismUnionFillet does not block the merge: its consumers re-check single-role faces at the selected
	// edge and decline on a merged face.
	if eval.Shift == nil && eval.Audit != nil && eval.Payload.ObliqueBoss == nil &&
		eval.Payload.CrossCylinderBore == nil {
		src, groups, changed, err := facemerge.Merge(ctx, facemerge.Input{
			Verts: eval.Payload.Verts, VertexBound: eval.Payload.VertexBound, Tris: eval.Payload.Tris,
			Src: eval.Payload.Src, Groups: eval.Payload.Groups, Adj: eval.Audit.Adj, OperandAGroups: eval.OperandAGroups,
		})
		if err != nil {
			return nil, hooks.AsBooleanError(op, err)
		}
		if changed {
			eval.Payload.RemapCapSideGroups(src)
			eval.Payload.Flat.Regroup(eval.Payload.Src, src)
			eval.Payload.Src, eval.Payload.Groups = src, groups
		}
	}
	stateOperandCylinders(&eval, a, b)

	volume := measurement.Measurement{Value: units.CubicMillimeters(eval.Volume),
		Exactness: measurement.ExactnessOf(eval.VolumeBound), Bound: units.CubicMillimeters(eval.VolumeBound)}
	body, err := facetedrecord.BuildWithSourcePlaneProof(ctx, env, eval.Payload, eval.Audit, volume, eval.VolumeRat,
		eval.Shift == nil && seat.Overhang == 0)
	if err != nil {
		return nil, hooks.AsBooleanError(op, err)
	}

	if err := eval.TightenMass(ctx, body); err != nil {
		return nil, hooks.AsBooleanError(op, err)
	}
	if op == meshbool.OpCut && eval.Shift == nil {
		if err := chamferarea.Apply(ctx, a, b, body); err != nil {
			return nil, err
		}
	}
	if op == meshbool.OpUnion && eval.Shift == nil && seat.Overhang == 0 {
		chamferarea.ApplyUnion(a, b, body)
	}
	eval.PublishFlushArea(body)

	body.OperationWarnings = append(body.OperationWarnings, eval.Diagnostics(op)...)
	if op == meshbool.OpCut && (eval.ShiftCertificate.IsTranslation() || eval.ShiftCertificate.IsPureGrowth()) ||
		op == meshbool.OpUnion && eval.ShiftCertificate != nil && eval.ShiftCertificate.IsSingleComponentAdjustment() {
		body.PrivateShift = eval.ShiftCertificate
	}

	if op == meshbool.OpCut {
		if err := loftfacestrim.RecordConeToe(ctx, a, b, body); err != nil {
			return nil, err
		}
	}
	if op == meshbool.OpUnion && seat.Overhang == 0 {
		if err := hooks.LowerSupport(ctx, body, a, b); err != nil {
			return nil, err
		}
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	// Every older refusal has had its say. A moved operand gives another true result, which the check does not know.
	if final, ok := body.Payload.(facetedrecord.Payload); ok && op == meshbool.OpCut && eval.Shift == nil {
		if err := booleaneval.LostCutPoint(ctx, a, b, &final); err != nil {
			return nil, hooks.AsBooleanError(op, err)
		}
	}
	return body, nil
}

// unmovedEmpty reports whether err says that an attempt on the operands' own places kept no facet.
func unmovedEmpty(err error) bool {
	expected, ok := errors.AsType[*meshbool.BooleanExpectedError](err)
	return ok && expected.Kind == meshbool.BooleanExpectedEmpty && expected.AppliedShift == nil
}

// refuseSheetOperand reports ErrUnsupported when b is a sheet, for an operation
// agent-docs/surface-design.md Table X does not admit a sheet to.
func refuseSheetOperand(b *topo.Body, operation string) error {
	if b != nil && b.Kind == topo.BodySheet {
		return fmt.Errorf(`%w: %s does not accept a sheet body (agent-docs/surface-design.md Table X)`, decaderr.ErrUnsupported, operation)
	}
	return nil
}

// hasBands reports a brep record with blended loops, which not every operation reads.
func hasBands(p topo.Payload) bool {
	bp, ok := p.(breprecord.Payload)
	return ok && len(bp.LoopBands) != 0
}

// givesBands reports an operand whose every class B result has blended loops: a record with them, and a chamfered prism.
func givesBands(p topo.Payload) bool {
	_, chamfered := p.(capblend.Payload)
	return chamfered || hasBands(p)
}

// classB attempts op over the pair of bodies. ok=false (err nil) is a silent
// miss: the caller takes the mesh path unchanged. It is
// classbgeom.OfPayloadsOrMesh over the operands' payloads, placed as the first operand is.
func classB(ctx context.Context, op meshbool.OperationKind, a, b topo.Payload, hooks Hooks) (p topo.Payload, orMesh, ok bool, err error) {
	// A body this evaluator did not build has no payload and no class.
	if a == nil || b == nil {
		return nil, false, false, nil
	}
	if hooks.Ordinary && (givesBands(a) || givesBands(b)) {
		return nil, false, false, nil
	}
	// A turned shaft's Cut reads the shaft as the prism, or the stack of
	// coaxial prisms, it denotes exactly
	// (agent-docs/prism-boolean-design.md Part G §3 "Revolved shaft as a prism").
	if rp, ok := a.(revolveplan.Payload); ok && op == meshbool.OpCut {
		steps, ok := rp.CylinderSteps()
		if !ok {
			return nil, false, false, nil
		}
		if len(steps) == 1 {
			p, ok, err = classbgeom.CutPrismView(ctx, steps[0], b)
			return p, false, ok, err
		}
		p, ok, err = classbgeom.CutSteppedView(ctx, steps, b)
		return p, false, ok, err
	}
	p, orMesh, ok, err = classbgeom.OfPayloadsOrMesh(ctx, op, a, b, a.Transform(), hooks.Ordinary)
	if err != nil || !ok || op != meshbool.OpUnion {
		return p, orMesh, ok, err
	}
	p, err = prismboolean.KeepStack(ctx, p, a, b)
	return p, orMesh, err == nil, err
}

// commonAxisRevolve keeps the typed error boundary after the recorded meridians
// have been admitted by revolveplan.
func commonAxisRevolve(ctx context.Context, op meshbool.OperationKind, env topo.Env,
	a, b *topo.Body, hooks Hooks) (*topo.Body, bool, error) {
	result, admitted, empty, err := revolveplan.PrepareCommonAxis(ctx, op, a, b)
	if err == nil && !admitted {
		// A prism along the Revolve's axis that holds the Revolve's part between its caps stands for a Revolve too.
		result, admitted, empty, err = revolveseat.Section(ctx, op, a, b)
	}
	restated := false
	if err == nil && !admitted {
		// Two Revolves about one line of space may be drawn on two planes, or have axes that start at two places.
		result, admitted, empty, err = revolveseat.TurnedPair(ctx, op, a, b)
		restated = admitted
	}
	// A restated pair whose meridian rounds keeps the mesh as its second recipe (Partial), which answers what the
	// record refuses. The build of that recipe takes no such record.
	if err == nil && restated && !empty && result.SectionDelta != 0 {
		if !hooks.Inset || hooks.Ordinary || hooks.Partial == nil {
			admitted, restated = false, false
		}
	}
	if err == nil && !admitted {
		// A ball whose centre lies on the other Revolve's axis is a Revolve about that axis.
		result, admitted, empty, err = revolveseat.BallPair(ctx, op, a, b)
	}
	if err != nil {
		return nil, false, err
	}
	if !admitted {
		// The record of several solids keeps the ordinary result as its second shape, whose own build sets no Inset.
		if !hooks.Inset {
			return nil, false, nil
		}
		return commonAxisPieces(ctx, op, env, a, b)
	}
	if empty {
		return nil, true, hooks.AsBooleanError(op, meshbool.ExpectedBoolean(meshbool.BooleanExpectedEmpty,
			fmt.Errorf("%w: the common-axis result contains no volume", decaderr.ErrBooleanFailed)))
	}
	body, err := revolveplan.Build(ctx, env, result, freeform.NewFreeformWork())
	if err != nil {
		// A restated pair whose rounded meridian the build does not take is left to the mesh.
		if restated && result.SectionDelta != 0 && errors.Is(err, decaderr.ErrUnsupported) {
			return nil, false, ctx.Err()
		}
		return nil, false, err
	}
	if restated && result.SectionDelta != 0 {
		*hooks.Partial = true
	}
	return body, true, nil
}

// commonAxisPieces builds a common-axis result that falls into several pieces: one turned solid each, joined where
// their boxes prove them apart (agent-docs/coplanar-contact-design.md §29.5). A piece that has no record or no build
// is a miss, and the pair keeps its later routes.
func commonAxisPieces(ctx context.Context, op meshbool.OperationKind, env topo.Env,
	a, b *topo.Body) (*topo.Body, bool, error) {
	pieces, ok, err := revolveseat.Pieces(ctx, op, a, b)
	// A piece sketch cannot record exactly is one of these misses: the mesh still states the pair.
	if errors.Is(err, decaderr.ErrUnsupported) || errors.Is(err, decaderr.ErrUnrecordableProfile) {
		return nil, false, ctx.Err()
	}
	if err != nil || !ok || len(pieces) > apartrecord.MaxParts {
		return nil, false, err
	}
	scratch := env
	scratch.Alloc = revolveboretess.ScratchAlloc{}
	bodies := make([]*topo.Body, len(pieces))
	for i, piece := range pieces {
		bodies[i], err = revolveplan.Build(ctx, scratch, piece, freeform.NewFreeformWork())
		if errors.Is(err, decaderr.ErrUnsupported) {
			return nil, false, ctx.Err()
		}
		if err != nil {
			return nil, false, err
		}
	}
	return apartrecord.UnionAll(ctx, env, bodies)
}

// AnalyticIntersect is the read-only twin of Body's analytic dispatch for
// Intersect (agent-docs/prism-boolean-design.md §14 PR4; agent-docs/interference-design.md
// §5.2, §12): it runs the same admission and resolution, writes nothing to the
// document and consumes neither operand. ok=false (err nil) means the pair is
// not admitted by the analytic path and the caller falls back to the mesh
// path unchanged. A non-nil err is a genuine analytic-resolution refusal,
// returned as a *meshbool.BooleanExpectedError so the caller can share the mesh
// path's expected-outcome classification.
func AnalyticIntersect(ctx context.Context, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	if needsInsetMesh(a, b) {
		return nil, false, ctx.Err()
	}
	pp, ok, err := prismboolean.Try(ctx, meshbool.OpIntersect, prismrecord.OwnedPayload(a), prismrecord.OwnedPayload(b))
	if err != nil {
		if errors.Is(err, decaderr.ErrUnsupported) {
			return nil, false, meshbool.ExpectedBoolean(meshbool.BooleanExpectedUnsupported, err)
		}
		return nil, false, err
	}
	if !ok {
		return nil, false, nil
	}
	body, err := prismrecord.Build(ctx, env, pp, freeform.NewFreeformWork())
	if err != nil {
		return nil, false, err
	}
	return body, true, nil
}

// stateOperandCylinders records, beside the tag of each wall of a stacked BRep
// operand, the cylinder the wall was cut from (internal/joinedwall), so that the
// pieces a level cut from one cylinder can be told to be one wall. The pieces
// stay faces of their own with the surfaces they have on the operand. A shift
// moves b alone, so a shifted result states none for b's walls.
func stateOperandCylinders(eval *booleaneval.Evaluation, a, b *topo.Body) {
	offset := 0
	for i, operand := range [2]*topo.Body{a, b} {
		if i > 0 && eval.Shift != nil {
			return
		}
		if bp, ok := operand.Payload.(breprecord.Payload); ok {
			eval.Payload.Groups = joinedwall.Of(operand, bp).State(eval.Payload.Groups, offset)
		}
		offset += len(topobuild.Faces(operand))
	}
}
