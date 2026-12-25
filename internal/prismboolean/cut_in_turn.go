package prismboolean

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// CutInTurn cuts target by each tool in order and builds only the last result
// (agent-docs/prism-boolean-design.md Part G §3 "Cut by tools in turn"). Each
// step is the section cut a pair of prisms takes (Try) on the record of the step
// before, so the record built is the one that a chain of pair cuts ends with. It
// admits plain solid prisms: for a Cut of two of them booleandispatch.Analytic
// takes no route before Try. env names the producer of the last cut.
//
// matched=false with a nil error is a silent miss: an operand is not admitted, or
// a step or the build misses or refuses. The caller then cuts pair by pair, which
// gives the result or the refusal of its own. Only cancellation returns an error.
// The result's planar faces inherit the roles of target and tools, and none of a
// step between.
func CutInTurn(ctx context.Context, env topo.Env, target *topo.Body, tools []*topo.Body) (*topo.Body, bool, error) {
	section, ok := plainPrism(target)
	if !ok {
		return nil, false, nil
	}
	for _, tool := range tools {
		cutter, ok := plainPrism(tool)
		if !ok {
			return nil, false, nil
		}
		next, ok, err := Try(ctx, meshbool.OpCut, section, cutter)
		if err != nil || !ok || next.Carriers != nil {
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

// plainPrism is body's record when it is a solid prism with neither an inset nor
// a carrier record.
func plainPrism(body *topo.Body) (prismrecord.Payload, bool) {
	p, ok := prismrecord.OwnedPayload(body).(prismrecord.Payload)
	return p, ok && !p.SurfaceResult && p.Carriers == nil && !prismrecord.HasInset(p)
}
