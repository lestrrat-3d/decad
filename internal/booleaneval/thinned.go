package booleaneval

import (
	"context"
	"errors"
	"maps"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/boolshift"
	"github.com/lestrrat-3d/decad/internal/chaintol"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

type thinningKey struct{}

// WithThinning lets a modeling operation's Evaluate cut faceted operands without the cut points they do not need
// (meshbool.ThinOperand; agent-docs/evaluator-design.md §9, "Cut points on flat patches").
func WithThinning(ctx context.Context) context.Context {
	return context.WithValue(ctx, thinningKey{}, true)
}

// errThinDeclined ends an attempt on thinned operands whose answer could differ from the held meshes' own.
var errThinDeclined = errors.New("decad: the thinned operands do not stand in for the held ones")

type thinnedPairKey struct{}

// thinnedPair joins the two evaluate calls of a thinnedAttempt. The first scans the held meshes and writes its
// answers here. The second builds the result from the thinned ones and takes the answers over.
type thinnedPair struct {
	// values is the context of the operation, without this pair.
	values  context.Context //nolint:containedctx // only its values are read, as gateAttempt's
	scanned bool
	// gate is the check the held attempt leaves to verification, nil when it leaves none.
	gate *topo.HeldCheck
	// fold is the scan of the thinned result for a fold, which its rounding could leave, nil when it moved nothing.
	fold *topo.HeldCheck
	// crossings counts the runs of the held rim between each two source faces (meshbool.Stats.Crossings).
	crossings map[[2]int]int
}

func thinnedPairOf(ctx context.Context) *thinnedPair {
	p, _ := ctx.Value(thinnedPairKey{}).(*thinnedPair)
	return p
}

// scans reports whether this evaluate call is the scan of the held meshes.
func (p *thinnedPair) scans() bool { return p != nil && !p.scanned }

// answer keeps what the held meshes answer, or returns why they must build the result themselves.
func (p *thinnedPair) answer(gate gateAttempt, ma, mb *meshbool.BoolMesh, crossings map[[2]int]int,
	maxRim, dPair float64, separated bool) error {
	// With no rim, only the place of one operand's surface says whether the other is inside it, and thinning moves
	// that surface.
	if ma.UnprovenCorner || len(crossings) == 0 {
		return errThinDeclined
	}
	if err := meshbool.RefuseRimPastPair(maxRim, dPair); err != nil {
		return err
	}
	gate.values = p.values
	p.gate, p.crossings, p.scanned = gate.left(ma, mb, !separated), crossings, true
	return nil
}

// agrees reports whether the thinned meshes cross between the same source faces as the held ones, in as many runs for
// each two faces, with every corner of the rim proven. It is true of an attempt that thinned nothing.
func (p *thinnedPair) agrees(crossings map[[2]int]int, unproven bool) bool {
	return p == nil || !unproven && maps.Equal(p.crossings, crossings)
}

// thinnedMesher answers for the operands thinnedMeshes read, and for any other request as the mesher it wraps.
type thinnedMesher struct {
	OperandMesher
	operands [2]thinnedOperand
}

type thinnedOperand struct {
	body       *topo.Body
	chord      float64
	mesh       *topo.Mesh
	restating  bool
	thinnable  bool
	overTarget bool
}

func (m *thinnedMesher) TessellateOperand(ctx context.Context, body *topo.Body, chord float64) (*topo.Mesh, bool, error) {
	for _, o := range m.operands {
		if o.body == body && o.chord == chord {
			return o.mesh, o.restating, ctx.Err()
		}
	}
	return m.OperandMesher.TessellateOperand(ctx, body, chord)
}

// thinnedMeshes meshes both operands as evaluate asks for them and thins those it can. ok is false when neither got
// smaller. An error is only ever ctx's: evaluate reports every other one itself.
func thinnedMeshes(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, meshes OperandMesher,
	chordScale float64) (*thinnedMesher, bool, error) {
	out := &thinnedMesher{OperandMesher: meshes, operands: [2]thinnedOperand{
		{body: a, thinnable: thinnable(a), overTarget: op == meshbool.OpCut && spansTarget(a, b)},
		{body: b, thinnable: thinnable(b)},
	}}
	if !out.operands[0].thinnable && !out.operands[1].thinnable {
		return nil, false, nil
	}
	tolMM, dPair, err := booloperand.PairChord(ctx, a, b)
	if err != nil {
		return nil, false, ctx.Err()
	}
	tolMM *= chordScale
	diam, smaller := chordDiameter(ctx, op, a, b, dPair), false
	for i := range out.operands {
		o := &out.operands[i]
		if o.chord, err = evaluationOperandChord(ctx, o.body, tolMM, diam, chordScale, o.overTarget, nil); err != nil {
			return nil, false, ctx.Err()
		}
		if o.mesh, o.restating, err = meshes.TessellateOperand(ctx, o.body, o.chord); err != nil {
			return nil, false, ctx.Err()
		}
		// A closed part that crosses nothing is kept or dropped by where the other operand's surface stands, and
		// thinning moves that surface. No rim tells the two answers apart.
		if one, err := meshbool.OneShell(proofbound.NewWorkBudget(ctx), o.mesh); err != nil || !one {
			return nil, false, ctx.Err()
		}
		if !o.thinnable || o.mesh.Planar() != nil {
			continue
		}
		if o.mesh, err = meshbool.ThinOperand(ctx, proofbound.NewWorkBudget(ctx), o.mesh, measuredFacets(ctx, o.mesh)); err != nil {
			return nil, false, err
		}
		smaller = smaller || o.mesh.ThinMove > 0
	}
	return out, smaller, nil
}

// measuredFacets reports whether the gates read a facet of m by its distance from the plane or cylinder its face names
// (prepBoolMesh), and not by the bounds of its corners.
func measuredFacets(ctx context.Context, m *topo.Mesh) func(facet int) bool {
	if retainedPlaneSlabDisabled(ctx) {
		return nil
	}
	plane, cylinder := retainedPlaneOf(m), retainedCylinderOf(m)
	return func(facet int) bool {
		if _, _, ok := plane(facet); ok {
			return true
		}
		_, ok := cylinder(facet)
		return ok
	}
}

// thinnable reports whether b holds a mesh of its own that states a plain bound per corner.
func thinnable(b *topo.Body) bool {
	fp, faceted := b.Payload.(facetedrecord.Payload)
	return faceted && len(fp.Tris) >= meshbool.MinThinFacets && fp.PlainMesh()
}

// thinnedAttempt is evaluate's unshifted attempt of a modeling operation with the operands thinned. Every answer that
// can refuse the pair comes from the held meshes: they are scanned first, up to the cut of the first facet, and the
// checks they leave to verification are the result's. ok is false when the pair has to be evaluated on them alone:
// for an Intersect, when an operand is not one shell, when nothing was thinned, when either call refuses, when the held
// meshes do not cross, when the two rims run between different faces or in different numbers of runs, or when the
// result would fold. An error is only ever ctx's.
func thinnedAttempt(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, meshes OperandMesher,
	chordScale float64, twins *operandTwins) (Evaluation, bool, error) {
	// A chain tolerance reports its use from the held facets, and a loft Union's source binds the meshes it was read on.
	// An Intersect keeps only what lies inside both operands, so a part that thinning puts on the other side of a
	// surface appears or goes with nothing of the result near it.
	if op == meshbool.OpIntersect || ctx.Value(thinningKey{}) == nil || !leavesGates(ctx, nil, nil) || chaintol.Of(ctx) > 0 ||
		boolshift.EarlierMoveOf(ctx).Distance > 0 || ctx.Value(loftUnionSourceKey{}) != nil {
		return Evaluation{}, false, nil
	}
	thinned, ok, err := thinnedMeshes(ctx, op, a, b, meshes, chordScale)
	if err != nil || !ok {
		return Evaluation{}, false, err
	}
	pair := &thinnedPair{values: ctx}
	trial := context.WithValue(ctx, thinnedPairKey{}, pair)
	if ctx.Value(nearFlushKey{}) != nil {
		// Faces found flush here start no shifted retry: the held attempt that follows finds them itself.
		trial = context.WithValue(trial, nearFlushKey{}, &nearFlushTrial{})
	}
	if _, err := evaluate(trial, op, a, b, meshes, chordScale, nil, nil, twins, nil, nil, nil, nil, 0); err != nil {
		return Evaluation{}, false, ctx.Err()
	}
	ev, err := evaluate(trial, op, a, b, thinned, chordScale, nil, nil, twins, nil, nil, nil, nil, 0)
	if err == nil && pair.fold != nil {
		// Its answer decides which meshes build the result, so it is found here. Verification reads the kept answer.
		err = pair.fold.Run(ctx)
	}
	if err != nil {
		return Evaluation{}, false, ctx.Err()
	}
	ev.Thinned = true
	return ev, true, nil
}
