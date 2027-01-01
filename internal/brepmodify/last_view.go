package brepmodify

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/joinedwall"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/retainedblend"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// The last view blend (agent-docs/modify-design.md Part B §2.4) is the retained
// edge blend on the faceted view of an exact body whose selection every other
// route refused, where a selected straight edge ends on a slanted flat face,
// such as an earlier chamfer. The result is
// a mesh-held body with retained face surfaces. ok is false, and the caller's
// refusal stands, where the receiver is not admitted or the blend builds nothing.

// LastViewFillet is the last view blend's Fillet. It admits an exact BRep record
// that kept no slabs, and one straight cap edge of an exact prism.
func LastViewFillet(ctx context.Context, env topo.Env, b *topo.Body, call FilletCall) (Result, bool, error) {
	if call.RDelta != 0 {
		return Result{}, false, nil
	}
	blend := func(view *topo.Body, fp facetedrecord.Payload, edges []*topo.Edge, _ map[*topo.Edge]*topo.Face) (*topo.Body, bool, error) {
		return retainedblend.Fillet(ctx, env, view, fp, edges, call.R, 0)
	}
	if pp, ok := b.Payload.(prismrecord.Payload); ok {
		if pp.InsetBlend || pp.SurfaceResult || pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 ||
			!straightPrismCapEdge(CapsOf(b), call.Edges) || !endsSlanted(call.Edges) || RequireRimBlendProof(b) != nil {
			return Result{}, false, nil //nolint:nilerr // a body without the proof is a miss: the earlier refusal stands
		}
		return lastViewResult(ctx)(retainedViewBlend(ctx, env, call.Hooks, b, call.Edges, nil, nil, nil, nil, joinedwall.Walls{}, blend))
	}
	return lastRecordView(ctx, env, call.Hooks, b, call.Edges, blend)
}

// LastViewChamfer is the last view blend's equal-setback Chamfer. It admits an
// exact BRep record that kept no slabs.
func LastViewChamfer(ctx context.Context, env topo.Env, b *topo.Body, call ChamferCall) (Result, bool, error) {
	if call.DDelta != 0 || call.Asym != nil {
		return Result{}, false, nil
	}
	return lastRecordView(ctx, env, call.Hooks, b, call.Edges,
		func(view *topo.Body, fp facetedrecord.Payload, edges []*topo.Edge, _ map[*topo.Edge]*topo.Face) (*topo.Body, bool, error) {
			return retainedblend.Chamfer(ctx, env, view, fp, edges, call.D, 0, nil)
		})
}

// lastRecordView runs blend on the view of b's BRep record, where the record
// holds no displacement and kept no slabs. A record that kept them takes this
// view inside Fillet and Chamfer.
func lastRecordView(ctx context.Context, env topo.Env, hooks Hooks, b *topo.Body, edges []*topo.Edge,
	blend viewBlendFunc) (Result, bool, error) {
	bp, ok := b.Payload.(breprecord.Payload)
	if !ok || bp.Stack != nil || bp.SlabCut || bp.InsetRim || bp.CarrierCharge != 0 || bp.SectionDelta() != 0 ||
		bp.AxialDelta() != 0 || !endsSlanted(edges) || RequireRimBlendProof(b) != nil {
		return Result{}, false, nil //nolint:nilerr // a body without the proof is a miss: the earlier refusal stands
	}
	return lastViewResult(ctx)(recordViewBlend(ctx, env, hooks, b, bp, edges, nil, blend))
}

// endsSlanted reports whether every selected edge is straight and one of them
// ends on a flat face neither square to it nor along it. It reads built
// surfaces only to leave other refusals at their old cost: it admits nothing,
// and the retained edge blend's own gates decide what builds.
func endsSlanted(edges []*topo.Edge) bool {
	slanted := false
	for _, e := range edges {
		if _, ok := e.Curve.(surfacegeom.Line3); !ok || e.Start == nil || e.End == nil {
			return false
		}
		along, ok := e.End.Position.Sub(e.Start.Position).Normalize()
		if !ok {
			return false
		}
		slanted = slanted || endFaceSlanted(e, e.Start, along) || endFaceSlanted(e, e.End, along)
	}
	return slanted
}

// endFaceSlanted reads the faces that meet vertex v of edge e beside its own two.
func endFaceSlanted(e *topo.Edge, v *topo.Vertex, along r3.Vec) bool {
	for _, face := range e.Faces {
		for _, loop := range face.Loops {
			for _, use := range loop.CoEdges {
				next := use.Edge
				if next == e || (next.Start != v && next.End != v) {
					continue
				}
				for _, end := range next.Faces {
					plane, ok := end.Surface.(surfacegeom.Plane)
					if !ok || slices.Contains(e.Faces, end) {
						continue
					}
					if c := math.Abs(plane.Frame.N().Dot(along)); c > 1e-9 && c < 1-1e-9 {
						return true
					}
				}
			}
		}
	}
	return false
}

// lastViewResult reads a view blend's answer: a body, or nothing. A refusal is
// dropped so that the earlier routes' refusal stands, unless ctx ended.
func lastViewResult(ctx context.Context) func(*topo.Body, bool, error) (Result, bool, error) {
	return func(out *topo.Body, matched bool, err error) (Result, bool, error) {
		if ctxErr := ctx.Err(); ctxErr != nil {
			return Result{}, false, ctxErr
		}
		if !matched || err != nil {
			return Result{}, false, nil //nolint:nilerr // the earlier refusal stands
		}
		return Result{Body: out}, true, nil
	}
}
