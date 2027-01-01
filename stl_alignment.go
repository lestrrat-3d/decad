package decad

import (
	"context"
	"iter"
	"math"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/prismtess"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/tessdispatch"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

// captureSTL reads root identity seals while WithBoundedIdleLive holds the
// document read lock. Geometry is immutable after eager publication.
func (d *Document) captureSTL(b *Body, liveNodes iter.Seq[*topo.Body]) (prismrecord.Payload, bool, error) {
	var zero prismrecord.Payload
	node := bodyIdentityNode(b)
	var source *topo.Body
	for cur := b; ; {
		id := bodyIdentityNode(cur)
		if id == nil || cur.placement != nil || cur.blindProof != nil || id.Doc != &d.n || id.Owner != cur ||
			id.GeometryPending || !id.Solid || id.Kind != topo.BodySolid {
			return zero, false, ErrUnsupported
		}
		if _, found := d.n.StepTag[id]; found {
			return zero, false, ErrUnsupported
		}
		op := d.producers[cur]
		if op == nil || op.doc != &d.n || len(op.outputs) != len(op.seal.outputs) {
			return zero, false, ErrUnsupported
		}
		inputs, made := op.eachOf(cur)
		if !made {
			return zero, false, ErrUnsupported
		}
		if op.kind == OperationExtrude {
			if len(op.inputs) != 0 || len(op.seal.inputs) != 0 || !op.matchesIdentitySeal() {
				return zero, false, ErrUnsupported
			}
			break
		}
		if source != nil || op.kind != OperationMirroredCopy || len(inputs) != 1 || len(op.seal.inputs) != len(op.inputs) ||
			inputs[0].Role != operationRoleSource || inputs[0].Use != InputReferenced ||
			inputs[0].Body == nil || inputs[0].Body == cur || inputs[0].Body.placement != nil ||
			!op.matchesIdentitySeal() {
			return zero, false, ErrUnsupported
		}
		cur = inputs[0].Body
		source = bodyIdentityNode(cur)
	}
	live, ancestor := false, source == nil
	for v := range liveNodes {
		live = live || v == node
		ancestor = ancestor || v == source
	}
	if !live || !ancestor {
		return zero, false, ErrRetiredBody
	}
	pp, ok := node.ReadPayload().(prismrecord.Payload)
	if !ok {
		return zero, false, ErrUnsupported
	}
	if source != nil {
		if _, ok := source.ReadPayload().(prismrecord.Payload); !ok {
			return zero, false, ErrUnsupported
		}
	}
	return pp, source != nil, nil
}

// Install the private export reader here because it reads root Body and Document
// identity, history, and tessellation cache state.
func init() {
	prismtess.PrepareAlignedSTL = func(ctx context.Context, body any, tol units.Value, out *prismtess.STLResult) error {
		b, _ := body.(*Body)
		return prepareAlignedSTL(ctx, b, tol, out)
	}
}

// prepareAlignedSTL publishes only the verified baseline to the body cache.
func prepareAlignedSTL(ctx context.Context, b *Body, tol units.Value, out *prismtess.STLResult) error {
	if out != nil {
		*out = prismtess.STLResult{}
	}
	id := bodyIdentityNode(b)
	if ctx == nil || id == nil || out == nil || id.Doc == nil {
		return ErrDegenerate
	}
	if err := ctx.Err(); err != nil {
		return err
	}
	chord, err := sectionrecord.MagnitudeIn(tol, units.Length, units.Millimeter, "STL tolerance")
	if err != nil {
		return err
	}
	if !(chord > 0) {
		return ErrDegenerate
	}
	d := documentHandle(id.Doc)
	if d == nil || ctx.Value(operationHistorySuppressedKey{}) != nil || unionFoldJournalOf(ctx, d) != nil || d.n.StepOf(ctx) != nil {
		return ErrUnsupported
	}
	if err := ctx.Err(); err != nil {
		return err
	}
	var pp prismrecord.Payload
	var mirror bool
	err = d.n.WithBoundedIdleLive(128, func(liveNodes iter.Seq[*topo.Body]) error {
		var captureErr error
		pp, mirror, captureErr = d.captureSTL(b, liveNodes)
		return captureErr
	})
	if cancel := ctx.Err(); cancel != nil {
		return cancel
	}
	if err != nil {
		return err
	}
	key := math.Float64bits(chord)
	if entry := tessCacheOf(ctx, b).Load(); entry != nil && entry.ChordBits == key && entry.Verify == int(VerifyAll) {
		if entry.Blind || entry.Mesh == nil {
			return ErrUnsupported
		}
		out.Mesh = meshHandle(entry.Mesh)
		return ctx.Err()
	}
	obs := prismtess.NewObservation(ctx, pp, mirror, tol)
	node, err := prismtess.BuildObserved(ctx, id, pp, tessdispatch.PrismWallRole, chord, obs)
	if err != nil {
		return err
	}
	baseline, err := finishTessellation(ctx, b, id, node, nil, key, VerifyAll, false, nil)
	if err != nil {
		return err
	}
	out.Mesh = baseline
	if obs != nil {
		obs.Select(ctx, &baseline.n, out)
	}
	return ctx.Err()
}
