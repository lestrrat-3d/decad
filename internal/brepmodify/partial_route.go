package brepmodify

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breploop"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/modifyselect"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// selectedStraightEdgesShareVertex gates the restatement retry to straight
// edge selections whose topology has a common corner.
func selectedStraightEdgesShareVertex(edges []*topo.Edge) bool {
	for i, edge := range edges {
		if _, ok := edge.Curve.(surfacegeom.Line3); !ok {
			return false
		}
		for _, earlier := range edges[:i] {
			if edge.Start == earlier.Start || edge.Start == earlier.End ||
				edge.End == earlier.Start || edge.End == earlier.End {
				return true
			}
		}
	}
	return false
}

// brepFilletPartialLoop reads each selected edge through route E, then moves
// only the selected walls and offsets only their walks of the common cap
// loop (breploop.State.RewritePartialFillet). The band's patches close the
// record's open cap, side and terminal arcs during the body build. It stays
// in the root because it subsets the call's public edges for route E.
func brepFilletPartialLoop(ctx context.Context, env topo.Env, bp breprecord.Payload, call Request,
	sel breploop.Sel, selected []bool) (*topo.Body, error) {
	r, blends, err := readPartialChain(ctx, bp, call, sel, selected)
	if err != nil {
		return nil, err
	}
	return r.buildPartialFillet(ctx, env, sel, selected, blends)
}

// readPartialChain reads the straight edges of the partial loop sel through
// route E, and the loop again on the record route E restated.
func readPartialChain(ctx context.Context, bp breprecord.Payload, call Request,
	sel breploop.Sel, selected []bool) (*brepLoopRead, []*breprecord.EdgeBlend, error) {
	initial, err := newBrepLoopRead(ctx, bp, call)
	if err != nil {
		return nil, nil, err
	}
	if err := initial.matchEdges(); err != nil {
		return nil, nil, err
	}
	ordinals, terminals, err := initial.state.PartialFilletLines(sel, selected)
	if err != nil {
		return nil, nil, err
	}
	lineCall := call
	lineCall.Edges = make([]*topo.Edge, len(ordinals))
	for i, ordinal := range ordinals {
		lineCall.Edges[i] = call.Edges[ordinal]
	}
	er, blends, err := prepareBrepEdgeBlends(ctx, bp, lineCall, true, terminals)
	if err != nil {
		return nil, nil, err
	}
	for i, eb := range blends {
		eb.Ordinal = ordinals[i]
	}
	r, err := newBrepLoopRead(ctx, er.BP, call)
	if err != nil {
		return nil, nil, err
	}
	if err := r.matchEdges(); err != nil {
		return nil, nil, err
	}
	if err := r.state.RequirePartialRestated(sel, selected,
		`restating the straight walls changed the selected planar loop`); err != nil {
		return nil, nil, err
	}
	return r, blends, nil
}

// brepFilletPartialLoops builds one partial fillet band per group of call's
// edge ordinals, each group a proper subset of one planar-face loop
// (breploop.Selection.PartialLoopGroups), in order, each on the record the
// previous group's band produced. The public edges are matched again on each
// record; a group that no longer reads as a partial loop there refuses SL1.
// Only the last body is returned.
func brepFilletPartialLoops(ctx context.Context, env topo.Env, bp breprecord.Payload, call Request,
	groups [][]int) (*topo.Body, error) {
	var body *topo.Body
	for _, group := range groups {
		stepCall := call
		stepCall.Edges = make([]*topo.Edge, len(group))
		for i, ordinal := range group {
			stepCall.Edges[i] = call.Edges[ordinal]
		}
		r, err := newBrepLoopRead(ctx, bp, stepCall)
		if err != nil {
			return nil, err
		}
		if err := r.matchEdges(); err != nil {
			return nil, err
		}
		sel, selected, ok := r.fullSelection().view.PartialSelectedLoop()
		if !ok {
			return nil, r.state.Refuse("SL1",
				`a selected chain does not lie on part of one planar-face loop of the record an earlier chain's band rewrote`)
		}
		if body, err = brepFilletPartialLoop(ctx, env, bp, stepCall, sel, selected); err != nil {
			return nil, err
		}
		next, ok := body.Payload.(breprecord.Payload)
		if !ok {
			return nil, fmt.Errorf(`%w: a partial-loop fillet produced no brep record`, decaderr.ErrUnsupported)
		}
		bp = next
	}
	return body, nil
}

func (r *brepLoopRead) buildPartialFillet(ctx context.Context, env topo.Env, sel breploop.Sel,
	selected []bool, blends []*breprecord.EdgeBlend) (*topo.Body, error) {
	out, err := r.state.RewritePartialFillet(sel, selected, blends)
	if err != nil {
		return nil, err
	}
	body, err := breprecord.Build(ctx, env, out)
	if err != nil {
		if ctxErr := ctx.Err(); ctxErr != nil {
			return nil, ctxErr
		}
		return nil, fmt.Errorf(`%w; the partial-loop fillet's rewritten brep record; selector %s matched [%s]`,
			err, r.call.Sel, modifyselect.EdgesContext(r.call.Edges))
	}
	if body.Volume.Value.Base() <= 0 {
		return nil, fmt.Errorf(`%w: the partial-loop fillet encloses no volume`, decaderr.ErrDegenerate)
	}
	return body, nil
}

// brepChamferPartialLoop admits one or two adjacent selected straight walks
// on a planar face (breploop.State.AdmitPartialChamfer). The chain's two
// vertices end on unselected straight walks. Route E supplies the two
// end-face corner rewrites and its topology gates.
func brepChamferPartialLoop(ctx context.Context, env topo.Env, bp breprecord.Payload,
	call Request, sel breploop.Sel, selected []bool) (*topo.Body, error) {
	initial, err := newBrepLoopRead(ctx, bp, call)
	if err != nil {
		return nil, err
	}
	if err := initial.matchEdges(); err != nil {
		return nil, err
	}
	if err := initial.state.AdmitPartialChamfer(sel, selected, len(call.Edges)); err != nil {
		return nil, err
	}
	er, blends, err := prepareBrepEdgeBlends(ctx, bp, call, true, nil)
	if err != nil {
		return nil, err
	}
	breploop.MarkChainTerminals(blends)
	r, err := newBrepLoopRead(ctx, er.BP, call)
	if err != nil {
		return nil, err
	}
	if err := r.matchEdges(); err != nil {
		return nil, err
	}
	if err := r.state.RequirePartialRestated(sel, selected,
		`restating the straight walls changed the selected partial loop`); err != nil {
		return nil, err
	}
	return r.buildPartialChamfer(ctx, env, sel, selected, blends)
}

// chamferSmoothChain bevels a chain that runs along at least one arc of one
// planar loop (agent-docs/modify-design.md Part G §4.3a). matched is false
// where the selection is no such chain.
func (r *brepLoopRead) chamferSmoothChain(ctx context.Context, env topo.Env) (*topo.Body, bool, error) {
	if !slices.ContainsFunc(r.call.Edges, func(e *topo.Edge) bool {
		_, arc := e.Curve.(surfacegeom.Arc3)
		return arc
	}) {
		return nil, false, nil
	}
	sel, selected, ok := r.fullSelection().view.PartialSelectedLoop()
	if !ok {
		return nil, false, nil
	}
	next, blends, err := readPartialChain(ctx, r.state.Payload, r.call, sel, selected)
	if err != nil {
		return nil, true, err
	}
	body, err := next.buildPartialChamfer(ctx, env, sel, selected, blends)
	return body, true, err
}

// prismSmoothChain is chamferSmoothChain over a prism's brep face view.
func prismSmoothChain(ctx context.Context, env topo.Env, pp prismrecord.Payload, call Request) (*topo.Body, bool, error) {
	bp, _, err := breprecord.OfPrismWithRoles(pp)
	if err != nil {
		return nil, false, err
	}
	r, err := newBrepLoopRead(ctx, bp, call)
	if err != nil {
		return nil, false, err
	}
	if err := r.matchEdges(); err != nil {
		return nil, false, err
	}
	return r.chamferSmoothChain(ctx, env)
}

func (r *brepLoopRead) buildPartialChamfer(ctx context.Context, env topo.Env, sel breploop.Sel,
	selected []bool, blends []*breprecord.EdgeBlend) (*topo.Body, error) {
	out, err := r.state.RewritePartialChamfer(sel, selected, blends)
	if err != nil {
		return nil, err
	}
	body, err := breprecord.Build(ctx, env, out)
	if err != nil {
		if ctxErr := ctx.Err(); ctxErr != nil {
			return nil, ctxErr
		}
		return nil, fmt.Errorf(`%w; the partial-loop chamfer's rewritten brep record`, err)
	}
	return body, nil
}
