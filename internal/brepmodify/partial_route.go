package brepmodify

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breploop"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/modifyselect"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionaudit"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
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

// ArcRimFillet rounds rim arcs whose open ends meet radial walls (agent-docs/modify-design.md Part G §4.3a). matched
// is false for any other selection and where a gate refuses, which leaves the caller's own refusal standing.
func ArcRimFillet(ctx context.Context, env topo.Env, b *topo.Body, fc FilletCall) (*topo.Body, bool, error) {
	pp, isPrism := b.Payload.(prismrecord.Payload)
	if !isPrism {
		return nil, false, nil
	}
	rmm := fc.R
	call := Request{Op: "fillets", Sel: fc.Sel, Edges: fc.Edges, CurveName: fc.Hooks.CurveName,
		Blend: &BlendOp{Size: rmm, Even: rmm, Kind: blendKindFillet,
			Corner: func(loop survey2d.CornerLoop, _, ci int, _ *topo.Edge) (*offset2d.Blend, error) {
				return offset2d.Fillet(loop.Walks, ci, rmm, sectionaudit.Tolerance)
			}},
		Loop:     &capblend.Setback{Dc: rmm, Ds: rmm},
		LoopKind: breprecord.BandFillet,
	}
	if len(call.Edges) == 0 || slices.ContainsFunc(call.Edges, func(e *topo.Edge) bool {
		_, arc := e.Curve.(surfacegeom.Arc3)
		return !arc
	}) {
		return nil, false, nil
	}
	body, err := buildArcRimFillets(ctx, env, pp, call)
	if ctxErr := ctx.Err(); ctxErr != nil {
		return nil, false, ctxErr
	}
	if err != nil {
		return nil, false, nil //nolint:nilerr // a refusal here leaves the other routes in charge
	}
	return body, true, nil
}

// buildArcRimFillets builds the band of each cap loop in turn, each on the record the previous one produced.
func buildArcRimFillets(ctx context.Context, env topo.Env, pp prismrecord.Payload, call Request) (*topo.Body, error) {
	refuse := fmt.Errorf(`%w: the selection is no set of arc chains on exact carriers`, decaderr.ErrUnsupported)
	cr, valid, err := pp.CarrierRecord(proofbound.NewWorkBudget(ctx))
	if err != nil || !valid {
		return nil, refuse
	}
	// Junctions may be displaced; the strips charge that. A displaced carrier would leave the radial test unproven.
	for _, loop := range cr.Segment {
		if slices.ContainsFunc(loop, func(h float64) bool { return h != 0 }) {
			return nil, refuse
		}
	}
	bp, _, err := breprecord.OfPrismWithRoles(pp)
	if err != nil {
		return nil, err
	}
	all, err := newBrepLoopRead(ctx, bp, call)
	if err != nil {
		return nil, err
	}
	if err := all.matchEdges(); err != nil {
		return nil, err
	}
	groups := all.fullSelection().view.PartialLoopGroups()
	if groups == nil {
		ordinals := make([]int, len(call.Edges))
		for i := range ordinals {
			ordinals[i] = i
		}
		groups = [][]int{ordinals}
	}
	var body *topo.Body
	for _, group := range groups {
		step := call
		step.Edges = make([]*topo.Edge, len(group))
		for i, ordinal := range group {
			step.Edges[i] = call.Edges[ordinal]
		}
		if body, err = buildArcRimFillet(ctx, env, bp, step); err != nil {
			return nil, err
		}
		next, ok := body.Payload.(breprecord.Payload)
		if !ok {
			return nil, refuse
		}
		bp = next
	}
	return body, nil
}

// buildArcRimFillet is one loop's band: it restates the walls at the chain's free ends as planes, puts a corner blend
// on each, which the partial fillet's terminal replaces, and rewrites the loop.
func buildArcRimFillet(ctx context.Context, env topo.Env, bp breprecord.Payload, call Request) (*topo.Body, error) {
	r, sel, selected, err := readRimChain(ctx, bp, call)
	if err != nil {
		return nil, err
	}
	ends, err := r.rimChainEnds(sel, selected)
	if err != nil {
		return nil, err
	}
	var walls []int
	for _, end := range ends {
		if !bp.Faces[end.wall].Planar() && !slices.Contains(walls, end.wall) {
			walls = append(walls, end.wall)
		}
	}
	if len(walls) > 0 {
		if bp, err = breprecord.RestateWalls(ctx, bp, walls); err != nil {
			return nil, err
		}
		if r, sel, selected, err = readRimChain(ctx, bp, call); err != nil {
			return nil, err
		}
		if ends, err = r.rimChainEnds(sel, selected); err != nil {
			return nil, err
		}
	}
	blends := make([]*breprecord.EdgeBlend, len(ends))
	for i, end := range ends {
		face := r.state.Payload.Faces[end.wall]
		if !face.Planar() {
			return nil, fmt.Errorf(`%w: a chain's end wall is no plane`, decaderr.ErrUnsupported)
		}
		loops, err := offset2d.ProfileCornerLoopsBudget(r.state.Budget, *face.Region)
		if err != nil {
			return nil, err
		}
		li, ci, ok := brepgeom.BrepCornerAt(loops, r.state.Topology.Embeds[end.wall], face.Z0, end.vertex)
		if !ok {
			return nil, fmt.Errorf(`%w: a chain's end vertex is no corner of its end wall`, decaderr.ErrUnsupported)
		}
		blend, err := call.Blend.Corner(loops[li], li, ci, call.Edges[end.ordinal])
		if err != nil {
			return nil, err
		}
		// One end of the blend carries this corner; the other vertex slot stays inactive.
		blends[i] = &breprecord.EdgeBlend{Ordinal: end.ordinal, V: [2][3]float64{end.vertex},
			Terminal: [2]bool{true, false}, End: [2]breprecord.EdgeEnd{{Face: end.wall, Loop: li, Corner: ci}},
			Blend: [2]*offset2d.Blend{blend}}
	}
	return r.buildPartialFillet(ctx, env, sel, selected, blends)
}

func readRimChain(ctx context.Context, bp breprecord.Payload, call Request) (*brepLoopRead, breploop.Sel, []bool, error) {
	r, err := newBrepLoopRead(ctx, bp, call)
	if err != nil {
		return nil, breploop.Sel{}, nil, err
	}
	// A circle cut at its seam leaves two arcs on one circle, which the band joins as any tangent pair.
	r.state.SplitArcs = true
	if err := r.matchEdges(); err != nil {
		return nil, breploop.Sel{}, nil, err
	}
	sel, selected, ok := r.fullSelection().view.PartialSelectedLoop()
	if !ok {
		return nil, breploop.Sel{}, nil, fmt.Errorf(`%w: the selection is no part of one loop`, decaderr.ErrUnsupported)
	}
	return r, sel, selected, nil
}

// rimChainEnd is one free end of a chain: the selected edge ending there, the face that holds the unselected wall beside
// it, and the end vertex in reference coordinates.
type rimChainEnd struct {
	ordinal, wall int
	vertex        [3]float64
}

func (r *brepLoopRead) rimChainEnds(sel breploop.Sel, selected []bool) ([]rimChainEnd, error) {
	refuse := fmt.Errorf(`%w: the chain's free ends are not arcs beside straight walls`, decaderr.ErrUnsupported)
	state := r.state
	n := len(selected)
	use := func(seg int) int { return state.LoopUse[[3]int{sel.Face, sel.Loop, seg}] }
	var ends []rimChainEnd
	for i, on := range selected {
		if !on {
			continue
		}
		u := state.Topology.Uses[use(i)]
		if u.Walk.IsLine() {
			return nil, refuse
		}
		for k, beside := range [2]int{(i + n - 1) % n, (i + 1) % n} {
			if selected[beside] {
				continue
			}
			edge := state.Topology.EdgeOf[use(beside)]
			if edge < 0 || !state.Topology.Uses[use(beside)].Walk.IsLine() {
				return nil, refuse
			}
			end := rimChainEnd{wall: -1, vertex: u.From}
			if k == 1 {
				end.vertex = u.To
			}
			for _, ui := range state.Topology.Edges[edge] {
				if f := state.Topology.Uses[ui].Face; f != sel.Face {
					end.wall = f
				}
			}
			end.ordinal = -1
			for ordinal, matched := range state.Matched {
				if matched == state.Topology.EdgeOf[use(i)] {
					end.ordinal = ordinal
				}
			}
			if end.wall < 0 || end.ordinal < 0 {
				return nil, refuse
			}
			ends = append(ends, end)
		}
	}
	if len(ends) == 0 {
		return nil, refuse
	}
	return ends, nil
}
