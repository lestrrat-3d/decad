package brepmodify

import (
	"context"
	"errors"
	"strings"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/joinedwall"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// stackedViewBlend runs blend on the faceted view of a BRep that keeps the
// slabs it was built from (an A1 union, general-boolean §3 "A1 as a brep") or
// that a blind Cut built through the same build (A7, A9). matched=false with a
// nil error means b is not such a record, or the blend does not recognize the
// selection; the caller keeps its own refusal. The view states the body's held
// mesh with each analytic face kept as a retained tag, and the retained edge
// blend proves its own result there, as it does for a mesh Boolean result.
func stackedViewBlend(ctx context.Context, env topo.Env, hooks Hooks, b *topo.Body, edges []*topo.Edge,
	refs map[*topo.Edge]*topo.Face, blend viewBlendFunc,
) (*topo.Body, bool, error) {
	bp, ok := b.Payload.(breprecord.Payload)
	if !ok || (bp.Stack == nil && !bp.SlabCut) || len(edges) == 0 {
		return nil, false, nil
	}
	return recordViewBlend(ctx, env, hooks, b, bp, edges, refs, blend)
}

// recordViewBlend is stackedViewBlend's view of the record bp of b, whatever built it.
func recordViewBlend(ctx context.Context, env topo.Env, hooks Hooks, b *topo.Body, bp breprecord.Payload,
	edges []*topo.Edge, refs map[*topo.Edge]*topo.Face, blend viewBlendFunc,
) (*topo.Body, bool, error) {
	// A planar record face (a cap, an interface face, a wall on an axis-aligned
	// plane) lies on its recorded plane, so it keeps its retained tag. A swept
	// wall (wall(k): a circular or oblique wall) is rewritten between canonical
	// vertices: an arc takes its radius from its first vertex and an oblique
	// plane passes through its walked ends, so it lies only within the record's
	// section displacement of the wall it denotes, and a holed union's merged
	// carrier lies CarrierCharge from it. Where either is nonzero, a wall whose own
	// record states no displacement keeps its tag as it is (exactWall), and of the others:
	//   - a circular wall whose operand circle the record states takes that
	//     circle as its tag, which is the surface it denotes, and states no
	//     displacement (joinedwall.Of);
	//   - any other circular wall keeps its Cylinder tag and states that displacement on
	//     it, for the retained edge blend to charge or refuse (stackedViewCharge);
	//   - an oblique planar wall keeps its Plane tag when its tilt is certified
	//     (stackedViewTilt) and states it: NormalBound as its departure and
	//     ExtentDelta as how far the true patch lies from the tag over the face;
	//   - every other swept wall stays in the view untagged, a plain faceted
	//     obstacle as a displaced prism's side faces are (brep-modify §2.2).
	tilt := stackedViewTilt(b, bp)
	circles := joinedwall.Of(b, bp)
	run := func(circles joinedwall.Walls) (*topo.Body, bool, error) {
		return retainedViewBlend(ctx, env, hooks, b, edges, refs, stackedViewUntag(b, bp, tilt, circles),
			stackedViewCharge(b, bp, circles), tilt, circles, blend)
	}
	out, matched, err := run(circles)
	if ctx.Err() == nil && (!matched || err != nil) {
		// A slab level splits a cylinder's wall where another body met it. Read
		// the pieces as the one wall they are (joinedwall.Walls), and keep the first
		// refusal where that builds nothing either.
		if whole, joins := circles.Join(); joins {
			if body, ok, wholeErr := run(whole); ok && wholeErr == nil {
				return body, true, nil
			}
		}
	}
	if viewMissed(ctx, err) {
		// The view never read the selection: the receivers' refusal stands.
		return nil, false, nil
	}
	return out, matched, err
}

// stackedViewUntag lists, by index in topobuild.Faces order, the faces of b
// whose surface the view must not keep as a retained tag: every face but a
// planar record face, a circular wall of recorded circle or with a charge
// (stackedViewCharge), a tilted oblique wall (tilt, from stackedViewTilt) and a
// wall whose own record is exact (exactWall) once the record bp carries a section
// displacement or a carrier charge, and none otherwise.
func stackedViewUntag(b *topo.Body, bp breprecord.Payload, tilt map[int]viewTilt, circles joinedwall.Walls) map[int]struct{} {
	if bp.SectionDelta() == 0 && bp.CarrierCharge == 0 {
		return nil
	}
	charge := stackedViewCharge(b, bp, circles)
	untag := map[int]struct{}{}
	for i, f := range topobuild.Faces(b) {
		_, charged := charge[i]
		_, tilted := tilt[i]
		_, recorded := circles.Tags[i]
		if recorded || charged || tilted || recordPlanarFace(b, f) || exactWall(b, bp, f) {
			continue
		}
		untag[i] = struct{}{}
	}
	return untag
}

// viewMissed reports whether err is a refusal raised while building the
// faceted view, before any blend read the selection, on a live context.
func viewMissed(ctx context.Context, err error) bool {
	_, ok := errors.AsType[viewBuildError](err)
	return ok && ctx.Err() == nil
}

// recordPlanarFace reports whether f is one of b's planar record faces,
// face(k) under b's own producer.
func recordPlanarFace(b *topo.Body, f *topo.Face) bool {
	for _, origin := range f.Origins {
		if origin.Producer == b.Origin.Producer && strings.HasPrefix(origin.Role, "face(") {
			return true
		}
	}
	return false
}

// exactWall reports whether f is a swept wall of b whose own record in bp states
// no displacement, while the largest one of bp belongs to another wall
// (stackedunion.Many's displaced sections).
func exactWall(b *topo.Body, bp breprecord.Payload, f *topo.Face) bool {
	k, ok := recordWallIndex(b, bp, f)
	return ok && bp.CarrierCharge == 0 && bp.Faces[k].Delta == 0
}

// viewBlendAfter is view's blend where it builds one, for a route that refused
// with refusal; otherwise that refusal, or ctx's own error.
func viewBlendAfter(ctx context.Context, view func() (*topo.Body, bool, error), refusal error) (Result, error) {
	if ctxErr := ctx.Err(); ctxErr != nil {
		return Result{}, ctxErr
	}
	out, matched, err := view()
	if matched && err == nil {
		return Result{Body: out}, nil
	}
	if ctxErr := ctx.Err(); ctxErr != nil {
		return Result{}, ctxErr
	}
	return Result{}, refusal
}

// ViewCutterChamfer runs the cutter chamfers of a mesh Boolean result on the
// faceted view of a stacked or slab-cut BRep: whole loops with sharp corners
// (loops says whether to try them), runs of a loop's edges, then tangent chains
// that share no base plane. The view states the tags those routes read. It
// reports false, leaving the caller's refusal in charge, unless one builds.
func ViewCutterChamfer(ctx context.Context, env topo.Env, hooks Hooks, b *topo.Body, edges []*topo.Edge,
	d, dDelta float64, loops bool,
) (Result, bool, error) {
	var built Result
	_, matched, err := stackedViewBlend(ctx, env, hooks, b, edges, nil,
		func(view *topo.Body, _ facetedrecord.Payload, edges []*topo.Edge, _ map[*topo.Edge]*topo.Face) (*topo.Body, bool, error) {
			routes := []func(context.Context, topo.Env, Hooks, *topo.Body, []*topo.Edge, float64, float64, *Asymmetric) (Result, bool, error){
				RetainedLoopChamfer, PartialLoopChamfer, ChainCutterChamfer,
			}
			if !loops {
				routes = routes[1:]
			}
			for _, route := range routes {
				out, recognised, err := route(ctx, env, hooks, view, edges, d, dDelta, nil)
				if recognised {
					built = out
					return out.Body, true, err
				}
			}
			return nil, false, nil
		})
	if ctxErr := ctx.Err(); ctxErr != nil {
		return Result{}, false, ctxErr
	}
	return built, matched && err == nil, nil
}

// SlantedLoopChamfer chamfers whole loops beside a wall at any angle to their face, or beside the flat bevel an earlier
// chamfer left (loopWall), on a mesh Boolean result or on the faceted view of a stacked or slab-cut BRep. It runs after
// every other route. It reports false, leaving the caller's refusal in charge, for a view that does not build and for a
// selection it does not recognise.
func SlantedLoopChamfer(ctx context.Context, env topo.Env, hooks Hooks, b *topo.Body, edges []*topo.Edge,
	d, dDelta float64) (Result, bool, error) {
	if res, matched, err := loopChamfer(ctx, env, hooks, b, edges, d, dDelta, nil, true); matched || err != nil {
		return res, matched, err
	}
	var built Result
	_, matched, err := stackedViewBlend(ctx, env, hooks, b, edges, nil,
		func(view *topo.Body, _ facetedrecord.Payload, edges []*topo.Edge, _ map[*topo.Edge]*topo.Face) (*topo.Body, bool, error) {
			out, recognised, err := loopChamfer(ctx, env, hooks, view, edges, d, dDelta, nil, true)
			built = out
			return out.Body, recognised, err
		})
	if ctxErr := ctx.Err(); ctxErr != nil {
		return Result{}, false, ctxErr
	}
	return built, matched && err == nil, nil
}
