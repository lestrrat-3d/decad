package booleandispatch

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/lyingpair"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/revolveboretess"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// Apart builds op on a and b where one of them is a record of solids that are apart and the result is one too, without a
// mesh (agent-docs/prism-boolean-design.md Part L). A solid that only a mesh could answer leaves ok false.
func Apart(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body, hooks Hooks) (*topo.Body, bool, error) {
	switch op {
	case meshbool.OpUnion:
		return apartrecord.Union(ctx, env, a, b)
	case meshbool.OpCut, meshbool.OpIntersect:
	default:
		return nil, false, nil
	}
	hooks.AsBooleanError = func(_ meshbool.OperationKind, err error) error { return err }
	scratch := env
	scratch.Alloc = revolveboretess.ScratchAlloc{}
	return apartrecord.Each(ctx, op == meshbool.OpCut, env, scratch.Alloc, a, b, func(ctx context.Context, solid, tool *topo.Body) (*topo.Body, bool, error) {
		out, ok, err := Analytic(ctx, op, scratch, solid, tool, hooks)
		if err == nil && !ok {
			out, ok, err = lyingpair.Boolean(ctx, op, scratch, solid, tool)
		}
		if ctxErr := ctx.Err(); ctxErr != nil {
			return nil, false, ctxErr
		}
		if err != nil {
			return nil, unmovedEmpty(err), nil // the mesh route states any other refusal
		}
		return out, ok, nil
	})
}
