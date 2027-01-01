package brepmodify

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/modifyselect"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// boxBevel chamfers a selection that holds all twelve outer edges of a box
// (agent-docs/modify-design.md Part G §4.3d). It bevels those edges in one
// record and hands every other selected edge to the brep route over it.
// matched is false where the selection holds no such box.
func boxBevel(ctx context.Context, env topo.Env, b *topo.Body, call Request) (*topo.Body, bool, error) {
	if len(call.Edges) < 12 || call.Asym != nil {
		return nil, false, nil
	}
	var bp breprecord.Payload
	var err error
	ok := true
	if pp, prism := b.Payload.(prismrecord.Payload); prism {
		bp, _, err = breprecord.OfPrismWithRoles(pp)
	} else {
		bp, _, ok, err = brepModifyRecord(ctx, b.Payload, call.Op)
	}
	if err != nil || !ok {
		return nil, false, ctx.Err() // the receiver's own route states the refusal
	}
	r, err := newBrepLoopRead(ctx, bp, call)
	if err != nil {
		return nil, false, ctx.Err()
	}
	if err := r.matchEdges(); err != nil {
		return nil, false, err
	}
	bevelled, rest, matched, err := r.fullSelection().view.BevelBox(ctx)
	if err != nil || !matched {
		return nil, matched, err
	}
	if len(rest) > 0 {
		inner := call
		inner.Edges = r.selection(rest).edges()
		body, err := brepLoopRoute(ctx, env, bevelled, bevelled, inner)
		return body, true, err
	}
	bevelled.AssignRoles()
	body, err := breprecord.Build(ctx, env, bevelled)
	if err != nil {
		return nil, true, err
	}
	if body.Volume.Value.Base() <= 0 {
		return nil, true, fmt.Errorf(`%w: the chamfer of the box's outer edges leaves no volume`, decaderr.ErrDegenerate)
	}
	return body, true, nil
}

// BoxEdgeChamfer chamfers a selection that holds only outer edges of a box,
// and not all twelve (agent-docs/modify-design.md Part G §4.3e). Chamfer reads
// it only for a selection every other route refused, so matched is false
// wherever it has no body to give.
func BoxEdgeChamfer(ctx context.Context, env topo.Env, b *topo.Body, call ChamferCall) (Result, bool, error) {
	if len(call.Edges) == 0 || call.Asym != nil {
		return Result{}, false, nil
	}
	request := Request{Op: "chamfers", Sel: call.Sel, Edges: modifyselect.DropSeamEdges(b, call.Edges),
		Loop: &capblend.Setback{Dc: call.D, DcDelta: call.DDelta, Ds: call.D, DsDelta: call.DDelta}, LoopKind: breprecord.BandChamfer}
	var bp breprecord.Payload
	var err error
	ok := true
	if pp, prism := b.Payload.(prismrecord.Payload); prism {
		bp, _, err = breprecord.OfPrismWithRoles(pp)
	} else {
		bp, _, ok, err = brepModifyRecord(ctx, b.Payload, request.Op)
	}
	if err != nil || !ok {
		return Result{}, false, ctx.Err()
	}
	r, err := newBrepLoopRead(ctx, bp, request)
	if err != nil || r.matchEdges() != nil {
		return Result{}, false, ctx.Err()
	}
	bevelled, matched, err := r.fullSelection().view.BevelBoxEdges(ctx)
	if err != nil || !matched {
		return Result{}, false, ctx.Err()
	}
	bevelled.AssignRoles()
	body, err := breprecord.Build(ctx, env, bevelled)
	if err != nil || body.Volume.Value.Base() <= 0 {
		return Result{}, false, ctx.Err()
	}
	return Result{Body: body}, true, nil
}
