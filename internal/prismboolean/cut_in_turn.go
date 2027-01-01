package prismboolean

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// CutInTurn cuts target by each tool in order and builds only the last result
// (agent-docs/prism-boolean-design.md Part G §3 "Cut by tools in turn"). Each
// step is the section cut that a pair takes (cutRecord) on the record of the step
// before, so the record built is the one that a chain of pair cuts ends with. It
// admits a plain solid prism or a stack as target, and plain solid prisms as
// tools: for a Cut of these booleandispatch.Analytic takes no route before Try.
// env names the producer of the last cut.
//
// matched=false with a nil error is a silent miss: an operand is not admitted, or
// a step or the build misses or refuses. The caller then cuts pair by pair, which
// gives the result or the refusal of its own. Only cancellation returns an error.
// The result's planar faces inherit the roles of target and tools, and none of a
// step between.
func CutInTurn(ctx context.Context, env topo.Env, target *topo.Body, tools []*topo.Body) (*topo.Body, bool, error) {
	var section topo.Payload
	if stack, ok := target.Payload.(stackedrecord.Payload); ok {
		// A displaced lining or a closed shell stays with the chain: Build reads more than the slabs of such a stack.
		if stack.RepeatInsetLocal != 0 || stack.ClosedShell {
			return nil, false, nil
		}
		section = stack
	} else if prism, ok := plainPrism(target); ok {
		section = prism
	} else {
		return nil, false, nil
	}
	for _, tool := range tools {
		cutter, ok := plainPrism(tool)
		if !ok {
			return nil, false, nil
		}
		next, ok, err := cutRecord(ctx, section, cutter)
		if err != nil || !ok {
			return nil, false, ctx.Err()
		}
		section = next
	}
	body, err := AnalyticBody(ctx, env, section)
	if err != nil {
		return nil, false, ctx.Err()
	}
	if err := boolupstream.AttachCut(ctx, body, target, tools); err != nil {
		return nil, false, ctx.Err()
	}
	if err := RememberSources(ctx, meshbool.OpCut, body, append([]*topo.Body{target}, tools...)); err != nil {
		return nil, false, err
	}
	return body, true, ctx.Err()
}

// CutApartInTurn is CutInTurn for tools that lie apart on one plane
// (prismcells.ToolsApart). A Cut that would otherwise unite its tools takes it
// first, so one cut of several profiles builds what cuts of one profile each
// build (Part G §3 "Cut by tools in turn"). Any other tool set is a miss.
func CutApartInTurn(ctx context.Context, env topo.Env, target *topo.Body, tools []*topo.Body) (*topo.Body, bool, error) {
	prisms := make([]prismrecord.Payload, len(tools))
	for i, tool := range tools {
		p, ok := plainPrism(tool)
		if !ok {
			return nil, false, nil
		}
		prisms[i] = p
	}
	apart, err := prismcells.ToolsApart(proofbound.NewWorkBudget(ctx), prisms)
	if err != nil || !apart {
		return nil, false, ctx.Err()
	}
	return CutInTurn(ctx, env, target, tools)
}

// cutRecord is the record booleandispatch.Analytic builds for a Cut of section, a prism or a stack, by tool. It tries
// the routes in that order. A pair whose first route gives any other record is a miss.
func cutRecord(ctx context.Context, section topo.Payload, tool prismrecord.Payload) (topo.Payload, bool, error) {
	if _, ok := section.(stackedrecord.Payload); ok {
		if next, ok, err := TryStackedThroughCut(ctx, section, tool); ok || err != nil {
			return next, ok, err
		}
		return stackedStep(TryStackedBlindCut(ctx, section, tool))
	}
	if next, ok, err := Try(ctx, meshbool.OpCut, section, tool); ok || err != nil {
		return next, ok, err
	}
	if _, ok, err := TryCrossingBlindCut(ctx, section, tool); ok || err != nil {
		return nil, false, err
	}
	return stackedStep(TryBlindStackedCut(ctx, section, tool))
}

// stackedStep states a stacked route's answer as cutRecord's.
func stackedStep(next stackedrecord.Payload, ok bool, err error) (topo.Payload, bool, error) {
	return next, ok, err
}

// plainPrism is body's record when it is a solid prism with no inset.
func plainPrism(body *topo.Body) (prismrecord.Payload, bool) {
	p, ok := prismrecord.OwnedPayload(body).(prismrecord.Payload)
	return p, ok && !p.SurfaceResult && !prismrecord.HasInset(p)
}
