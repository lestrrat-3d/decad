package decad

import (
	"cmp"
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/cutshape"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

// blendTurnedRim blends the rims of turned holes in the record p of b, and first the upright edges of the same selection,
// as two calls do (agent-docs/coplanar-contact-design.md §29.6). It returns nil where the record does not take them.
func blendTurnedRim(ctx context.Context, kind OperationKind, b *Body, q *EdgeQuery, p revolveinset.Payload,
	edges []*Edge, rim []*topo.Edge, blend blendFunc,
	name string, corner revolveinset.CornerBlend) (*Body, error) {
	d := documentHandle(b.n.Doc)
	evalCtx, err := d.evalContext(ctx)
	if err != nil {
		return nil, err
	}
	var upright []*Edge
	for _, e := range edges {
		if !slices.Contains(rim, edgeNode(e)) {
			upright = append(upright, e)
		}
	}
	ref := d.producerAt(ctx)
	env := envOf(documentNode(d), ref)
	record := p
	if len(upright) != 0 {
		base, err := p.Base(evalCtx, env)
		if err != nil {
			return nil, ctx.Err()
		}
		at, ok := pickAt(q, upright, nil, base)
		var next blended
		var n *topo.Body
		if ok {
			if next, err = blend(evalCtx, bodyHandle(base), at, true); err != nil || next.Span > 1 {
				return nil, ctx.Err()
			}
			if n, ok, err = p.Blended(evalCtx, env, base, edgeNodes(next.edges), next.Body); err != nil {
				return nil, err
			}
		}
		if !ok { // edges of a flat face, which the record does not blend
			return blendRimThenMesh(ctx, kind, b, q, p, upright, rim, blend, name, corner)
		}
		record, ok = n.ReadPayload().(revolveinset.Payload)
		if !ok {
			return nil, nil //nolint:nilnil // the caller takes the ordinary route
		}
	}
	n, arced, ok, err := record.RimBlended(evalCtx, env, rim, name, len(upright), corner)
	if err != nil || !ok {
		return nil, err
	}
	out := bodyHandle(n)
	out.keepOwnMesh(evalCtx, ref)
	out.cut.turned = b.turned()
	if arced {
		out.preferMeshBlend(b, q, edges, blend, ref)
	}
	return commitModifyResult(ctx, kind, b, out)
}

// keepOwnMesh gives b, an exact record, its own mesh with the faces' names and surfaces as its second shape. That is the
// same solid as the record, so no operand is meshed and no Boolean runs
// (agent-docs/coplanar-contact-design.md §29.6).
func (b *Body) keepOwnMesh(ctx context.Context, ref producerID) {
	b.cut = &cutShape{values: ctx, room: math.Inf(1),
		build: func(ctx context.Context) (*Body, error) {
			return b.ownFacets(ctx, ref)
		},
		floor: func(context.Context) (float64, error) { return 0, nil }}
}

// ownFacets is the mesh of b's own record, with the faces' names and surfaces, under the identity ref.
func (b *Body) ownFacets(ctx context.Context, ref producerID) (*Body, error) {
	ctx = topo.WithTransientIDs(topo.WithProducer(ctx, ref), b.n.Doc)
	fp, audit, err := booleaneval.View(ctx, ownNode(b), pairMeshes{})
	if err != nil {
		return nil, err
	}
	v, bound, exact, err := booleaneval.VolumeReading(ctx, audit, fp.VolSymDiff)
	if err != nil {
		return nil, err
	}
	volume := measurement.Measurement{Value: units.CubicMillimeters(v),
		Exactness: measurement.ExactnessOf(bound), Bound: units.CubicMillimeters(bound)}
	view, err := facetedrecord.BuildWithProof(ctx, envOf(b.n.Doc, ref), fp, audit, volume, exact)
	if err != nil {
		return nil, err
	}
	// The view holds another mesh of the same solid, so the record's readings are its own.
	if err := heldmass.Tighter(view, heldmass.Of(ownNode(b))); err != nil {
		return nil, err
	}
	// The view is built from the record, so it rests on every check the record rests on.
	topo.InheritHeldChecks(ctx, view, []*topo.Body{ownNode(b)})
	return bodyHandle(view), nil
}

// preferMeshBlend makes the second shape of b, a record of an arc-walled rim blend of from, the same blend on from's
// mesh. So a later operation that reads a mesh reads the one it would read without the record, whose checks and facet
// counts it is known to pass. Where that blend is refused, as after a turn that leaves no mesh edge to read, the record's
// own mesh stands. It stands too where the mesh blend is not the record's: it takes an edge that is no counterpart of
// taken, the edges of from that the record blends, or a warning says it moved geometry. It is in root because the second
// shape is a field of Body.
func (b *Body) preferMeshBlend(from *Body, q *EdgeQuery, taken []*Edge, blend blendFunc, ref producerID) {
	own := b.cut.build
	onMesh := func(ctx context.Context) (*Body, error) {
		mesh, err := from.turnedMesh(ctx)
		if err == nil && mesh == from {
			mesh, err = from.operandIn(ctx)
		}
		if err != nil || mesh == from {
			return nil, cmp.Or(err, ErrUnsupported)
		}
		ctx = topo.WithTransientIDs(topo.WithProducer(ctx, ref), b.n.Doc)
		// The query names edges of from, so it is read there and mapped to the mesh. A recipe commits nothing.
		edges, err := selectEdgesOnShape(q, mesh, true)
		if err != nil {
			return nil, err
		}
		next, err := blend(ctx, mesh, blendPick{edges: pickedEdges{EdgeSelector: q, edges: edges}}, true)
		if err != nil {
			return nil, err
		}
		// A rim may be several edges on the mesh, so the two are not matched one to one.
		mates, proven := cutshape.NewEdgeMates(ownNode(from), ownNode(mesh)).Of(edgeNodes(taken))
		other := func(e *Edge) bool { return !mates[edgeNode(e)] }
		if next.committed != nil || next.Span > 1 || next.Body.Origin != b.n.Origin ||
			!boolchain.WarningsMoveNoGeometry(next.Body) || !proven || slices.ContainsFunc(next.edges, other) {
			return nil, ErrUnsupported
		}
		if err := boolupstream.AttachBlended(ctx, next.Body, bodyNode(mesh)); err != nil {
			return nil, err
		}
		return bodyHandle(next.Body), nil
	}
	b.cut.ballRim = true
	b.cut.build = func(ctx context.Context) (*Body, error) {
		out, err := onMesh(ctx)
		if err == nil || ctx.Err() != nil {
			return out, err
		}
		return own(ctx)
	}
}

// blendRimThenMesh blends the rims in the record p and then rest, straight edges that the record does not take, on the
// mesh of that record. The rims stay exact faces of the mesh's record.
func blendRimThenMesh(ctx context.Context, kind OperationKind, b *Body, q *EdgeQuery, p revolveinset.Payload,
	rest []*Edge, rim []*topo.Edge, blend blendFunc, name string, corner revolveinset.CornerBlend) (*Body, error) {
	d := documentHandle(b.n.Doc)
	evalCtx, err := d.evalContext(ctx)
	if err != nil {
		return nil, err
	}
	ref := d.producerAt(ctx)
	n, arced, ok, err := p.RimBlended(evalCtx, envOf(documentNode(d), ref), rim, name, len(rest), corner)
	// An arc-walled rim with edges the record does not take is left to the ordinary route, whose mesh takes them all.
	if err != nil || !ok || arced {
		return nil, err
	}
	// No commit publishes this record, so it takes b's checks here.
	topo.InheritHeldChecks(evalCtx, n, []*topo.Body{ownNode(b)})
	record := bodyHandle(n)
	record.keepOwnMesh(evalCtx, ref)
	mesh, err := record.operandIn(evalCtx)
	if err != nil {
		return nil, err
	}
	at, ok := pickAt(q, rest, nil, ownNode(mesh))
	if mesh == record || !ok {
		return nil, nil //nolint:nilnil // the caller takes the ordinary route
	}
	next, err := blend(evalCtx, mesh, at, true)
	if err != nil || next.committed != nil {
		return nil, ctx.Err()
	}
	return commitResult(ctx, kind, b, next.Result)
}
