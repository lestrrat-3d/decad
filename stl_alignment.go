package decad

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/prismtess"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/tessdispatch"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

// captureSTL reads root identity seals and the live index in one short read
// interval. Geometry is immutable after eager publication. Never realize a
// deferred handle here, including through a fallback tessellation.
func (d *Document) captureSTL(b *Body) (prismrecord.Payload, bool, error) {
	d.n.LiveMu.RLock()
	defer d.n.LiveMu.RUnlock()
	var zero prismrecord.Payload
	if len(d.n.LiveSet) > 128 || d.n.ActiveRun() != nil {
		return zero, false, ErrUnsupported
	}
	var source *Body
	for cur := b; ; {
		if cur == nil || cur.placement != nil || cur.blindProof != nil || cur.n.Doc != &d.n || cur.n.Owner != cur ||
			cur.n.GeometryPending || !cur.n.Solid || cur.n.Kind != topo.BodySolid {
			return zero, false, ErrUnsupported
		}
		if _, found := d.n.StepTag[&cur.n]; found {
			return zero, false, ErrUnsupported
		}
		op := d.producers[cur]
		if op == nil || op.doc != &d.n || len(op.outputs) != 1 || len(op.seal.outputs) != 1 || op.outputs[0] != cur {
			return zero, false, ErrUnsupported
		}
		if op.kind == OperationExtrude {
			if len(op.inputs) != 0 || len(op.seal.inputs) != 0 || !op.matchesIdentitySeal() {
				return zero, false, ErrUnsupported
			}
			break
		}
		if source != nil || op.kind != OperationMirroredCopy || len(op.inputs) != 1 || len(op.seal.inputs) != 1 ||
			op.inputs[0].Role != operationRoleSource || op.inputs[0].Use != InputReferenced ||
			op.inputs[0].Body == nil || op.inputs[0].Body == cur || op.inputs[0].Body.placement != nil ||
			!op.matchesIdentitySeal() {
			return zero, false, ErrUnsupported
		}
		source = op.inputs[0].Body
		cur = source
	}
	live, ancestor := false, source == nil
	for _, v := range d.n.LiveSet {
		live = live || v == &b.n
		ancestor = ancestor || v == &source.n
	}
	if !live || !ancestor {
		return zero, false, ErrRetiredBody
	}
	pp, ok := b.n.Payload.(prismrecord.Payload)
	if !ok {
		return zero, false, ErrUnsupported
	}
	if source != nil {
		if _, ok := source.n.Payload.(prismrecord.Payload); !ok {
			return zero, false, ErrUnsupported
		}
	}
	return pp, source != nil, nil
}

// PrepareAlignedSTL is the internal capability bridge for export.STLAlignedCircles.
// Only the ordinary verified baseline is eligible for the body cache.
func PrepareAlignedSTL(ctx context.Context, b *Body, tol units.Value, out *prismtess.STLResult) error {
	if out != nil {
		*out = prismtess.STLResult{}
	}
	if ctx == nil || b == nil || out == nil || b.n.Doc == nil {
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
	d := documentHandle(b.n.Doc)
	if d == nil || ctx.Value(operationHistorySuppressedKey{}) != nil || unionFoldJournalOf(ctx, d) != nil || d.n.StepOf(ctx) != nil {
		return ErrUnsupported
	}
	if err := ctx.Err(); err != nil {
		return err
	}
	pp, mirror, err := d.captureSTL(b)
	if cancel := ctx.Err(); cancel != nil {
		return cancel
	}
	if err != nil {
		return err
	}
	key := math.Float64bits(chord)
	if entry := b.n.Tess.Load(); entry != nil && entry.ChordBits == key && entry.Verify == int(VerifyAll) {
		if entry.Blind || entry.Mesh == nil {
			return ErrUnsupported
		}
		out.Mesh = meshHandle(entry.Mesh)
		return ctx.Err()
	}
	obs := prismtess.NewObservation(ctx, pp, mirror, tol)
	node, err := prismtess.BuildObserved(ctx, &b.n, pp, tessdispatch.PrismWallRole, chord, obs)
	if err != nil {
		return err
	}
	baseline, err := finishTessellation(ctx, b, &b.n, node, key, VerifyAll, false, nil)
	if err != nil {
		return err
	}
	out.Mesh = baseline
	if obs != nil {
		obs.Select(&baseline.n, out)
	}
	return ctx.Err()
}
