package brepmodify

import (
	"context"
	"errors"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breploop"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// PocketBlend applies a convex blend to the uncut prism after the exact
// rewrite cannot prove its sweep clear of a blind pocket. The intact and
// pocketed sections prove that the stack lies inside the prism. Intersecting
// the stack with the blended prism subtracts the blend only where there is
// still material, and carries the original faces through the Boolean.
func PocketBlend(ctx context.Context, env topo.Env, hooks Hooks, body *topo.Body, edges []*topo.Edge, refusal error,
	blend func(context.Context, topo.Env, *topo.Body, []*topo.Edge) (Result, error),
) (Result, bool, error) {
	if _, missed := errors.AsType[*breploop.BlendClearanceError](refusal); !missed {
		return Result{}, false, nil
	}
	prism, role, ok := pocketHost(ctx, body)
	if !ok || len(edges) == 0 || hooks.Boolean == nil {
		return Result{}, false, ctx.Err()
	}
	// The host, blend and intersection use consecutive fresh producers.
	// The caller advances the cursor by the full span before publishing.
	if env.Ref < 0 || env.Ref > provenance.Producer(math.MaxInt)-3 {
		return Result{}, false, nil
	}
	host, err := prismrecord.Build(ctx, env, prism, freeform.NewFreeformWork())
	if err != nil {
		return Result{}, false, ctx.Err()
	}
	sourceCap, hostCap := topobuild.FacesByRole(body)[role], topobuild.FacesByRole(host)[role]
	mapped, ok := pocketHostEdges(edges, sourceCap, hostCap, topobuild.Edges(host))
	if !ok {
		return Result{}, false, nil
	}
	env.Ref++
	rounded, err := blend(ctx, env, host, mapped)
	if err != nil || rounded.Body == nil {
		return Result{}, false, ctx.Err()
	}
	if _, mesh := rounded.Body.Payload.(facetedrecord.Payload); mesh {
		return Result{}, false, nil
	}
	steps := max(1, rounded.Span)
	// Leave room for the intersection's producer and the cursor after it.
	if steps >= math.MaxInt-int(env.Ref) {
		return Result{}, false, nil
	}
	env.Ref += provenance.Producer(steps)
	out, err := hooks.Boolean(ctx, meshbool.OpIntersect, env, body, rounded.Body)
	if err != nil || out == nil {
		return Result{}, false, ctx.Err()
	}
	return Result{Body: out, Span: steps + 2}, true, nil
}

// pocketHost reads the intact cap of an exact two-slab pocket. The other
// section has the same outer and existing holes plus one new hole.
func pocketHost(ctx context.Context, body *topo.Body) (prismrecord.Payload, string, bool) {
	sp, ok := body.Payload.(stackedrecord.Payload)
	if !ok || len(sp.Slabs) != 2 || sp.SectionDelta != 0 || sp.AxialDelta() != 0 || sp.Rounded != nil {
		return prismrecord.Payload{}, "", false
	}
	lower, upper := sp.Slabs[0], sp.Slabs[1]
	if lower.Z1 != upper.Z0 || len(lower.Regions) != 1 || len(upper.Regions) != 1 {
		return prismrecord.Payload{}, "", false
	}
	full, cut := upper.Regions[0], lower.Regions[0]
	role := provenance.RoleCapEnd
	if len(full.Holes) > len(cut.Holes) {
		full, cut = cut, full
		role = provenance.RoleCapStart
	}
	if len(cut.Holes) != len(full.Holes)+1 {
		return prismrecord.Payload{}, "", false
	}
	budget := proofbound.NewWorkBudget(ctx)
	same, err := momentinput.ExactLoopEqual(budget, full.Outer, cut.Outer)
	if err != nil || !same {
		return prismrecord.Payload{}, "", false
	}
	for i, hole := range full.Holes {
		same, err = momentinput.ExactLoopEqual(budget, hole, cut.Holes[i])
		if err != nil || !same {
			return prismrecord.Payload{}, "", false
		}
	}
	return prismrecord.Payload{Frame: sp.Frame, Xform: sp.Xform, Profile: full, Z0: lower.Z0, Z1: upper.Z1}, role, true
}

// pocketHostEdges maps whole straight lines between the two intact caps.
// Each is convex on the source prism: locally the material lies below the cap
// and on the material side of the upright wall, including along a hole's rim.
func pocketHostEdges(selected []*topo.Edge, sourceCap, hostCap *topo.Face, candidates []*topo.Edge) ([]*topo.Edge, bool) {
	if sourceCap == nil || hostCap == nil {
		return nil, false
	}
	mapped := make([]*topo.Edge, 0, len(selected))
	for _, e := range selected {
		if !exactPocketLine(e) || !slices.Contains(e.Faces, sourceCap) {
			return nil, false
		}
		var match *topo.Edge
		a, b := e.Start.Position, e.End.Position
		for _, candidate := range candidates {
			if !exactPocketLine(candidate) || !slices.Contains(candidate.Faces, hostCap) {
				continue
			}
			c, d := candidate.Start.Position, candidate.End.Position
			if a == c && b == d || a == d && b == c {
				if match != nil {
					return nil, false
				}
				match = candidate
			}
		}
		if match == nil {
			return nil, false
		}
		mapped = append(mapped, match)
	}
	return mapped, true
}

func exactPocketLine(e *topo.Edge) bool {
	_, line := e.Curve.(surfacegeom.Line3)
	return line && e.Start != nil && e.End != nil &&
		e.Start.Bound.Base() == 0 && e.End.Bound.Base() == 0
}
