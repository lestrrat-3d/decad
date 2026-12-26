package revolveinset

import (
	"context"
	"errors"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// Across is a Boolean of a prism and a full Revolve that enters or leaves it through a side wall
// (agent-docs/coplanar-contact-design.md §29.6 "Parts in a side wall"). Cut of the prism is Cut, and Union is Union.
// Intersect, and Cut of the prism from the Revolve, give a Revolve where the prism holds the Revolve's part between two
// faces. An empty result is a miss: the mesh path refuses it.
func Across(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	_, toolFirst := a.Payload.(revolveplan.Payload)
	prism, tool := a, b
	if toolFirst {
		prism, tool = b, a
	}
	switch {
	case op == meshbool.OpUnion:
		return Union(ctx, env, a, b)
	case op == meshbool.OpCut && !toolFirst:
		return Cut(ctx, env, a, b)
	}
	if _, turned := tool.Payload.(revolveplan.Payload); !turned {
		return nil, false, nil
	}
	p, ok := recordOf(prism, tool)
	if !ok || p.Host != nil || len(p.Voids)+len(p.Bosses) != 0 {
		return nil, false, nil
	}
	part, ok, empty, err := p.SideSection(ctx, op, tool, toolFirst, p.origins)
	if err != nil || !ok || empty {
		return nil, false, err
	}
	body, err := revolveplan.Build(ctx, env, part, freeform.NewFreeformWork())
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return body, err == nil, err
}
