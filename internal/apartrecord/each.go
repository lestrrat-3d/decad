package apartrecord

import (
	"context"
	"errors"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Route builds the operation on one solid and one tool. A nil body with ok is a proven empty result.
type Route func(ctx context.Context, solid, tool *topo.Body) (body *topo.Body, ok bool, err error)

// Each does a Cut (cut) or an Intersect of a and b one solid at a time, since that is the operation on the whole. A solid
// whose box shares no volume with the tool's stays as it is, or drops out of an Intersect. ok is false where neither operand of an
// Intersect, or not the target of a Cut, is a record of solids that are apart, where a result is no part of such a record,
// where one solid meets several of the tool, and where nothing is left; another route must then answer. scratch allocates bodies that no caller sees.
func Each(ctx context.Context, cut bool, env topo.Env, scratch topo.Alloc, a, b *topo.Body, route Route) (*topo.Body, bool, error) {
	if _, ok := a.Payload.(Payload); !ok && !cut {
		a, b = b, a
	}
	p, ok := a.Payload.(Payload)
	tools, _, okB := partsOf(ctx, b)
	if !ok || !okB || !cut && len(tools) != 1 {
		return nil, false, ctx.Err()
	}
	solids, err := p.Bodies(ctx, topo.Env{Doc: env.Doc, Alloc: scratch}, false)
	if err != nil {
		return nil, false, err
	}
	cutters := []*topo.Body{b}
	if many, ok := b.Payload.(Payload); ok {
		if cutters, err = many.Bodies(ctx, topo.Env{Doc: env.Doc, Alloc: scratch}, false); err != nil {
			return nil, false, err
		}
	}
	var kept []Part
	var made []bool // which of kept this operation changed
	changed := 0
	for i, solid := range solids {
		part, meets := p.now[i], -1
		for j := range tools {
			if measurement.BoxesDisjoint(part.Box, tools[j].Box) {
				continue
			}
			if meets >= 0 { // the names of a step between two tools would reach the result
				return nil, false, nil
			}
			meets = j
		}
		if meets < 0 {
			if cut {
				kept, made = append(kept, part), append(made, false)
			}
			continue
		}
		tool := tools[meets]
		if part.Ref == tool.Ref && part.Solid != tool.Solid { // copies of one body, whose plain roles do not tell them apart
			return nil, false, nil
		}
		out, ok, err := route(ctx, solid, cutters[meets])
		if err != nil || !ok {
			return nil, false, err
		}
		if out == nil {
			continue
		}
		left, _, ok := partsOf(ctx, out)
		if !ok || len(left) != 1 || out.PrivateShift != nil || len(out.OperationWarnings) != 0 {
			return nil, false, ctx.Err()
		}
		// The route read plain roles, so what its result inherits still lacks the numbers.
		for _, names := range left[0].Names {
			for _, refs := range [][]provenance.Ref{names.Origins, names.Upstream} {
				for k, ref := range refs {
					if ref = part.shown(ref); tool.Ref != part.Ref {
						ref = tool.shown(ref)
					}
					refs[k] = ref
				}
			}
		}
		left[0].Solid = changed
		changed++
		kept, made = append(kept, left[0]), append(made, true)
	}
	if len(kept) == 0 {
		return nil, false, nil
	}
	gap := math.Inf(1)
	for i := range kept {
		for j := range i {
			between := distance(kept[i].Box, kept[j].Box)
			if !made[i] && !made[j] {
				between = math.Max(between, p.Gap)
			}
			gap = math.Min(gap, between) // a changed solid's record can lie outside the solid it is made of
		}
	}
	body, err := build(ctx, env, Payload{Base: kept, BaseGap: gap, Xform: r3.Identity()})
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return body, err == nil, err
}
