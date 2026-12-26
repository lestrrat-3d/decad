package revolveboretess

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/prismtess"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/revolvetess"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// Bored meshes a turned part with straight holes from end to end (agent-docs/coplanar-contact-design.md §29.8), as Inset
// does a prism with turned holes.
func Bored(ctx context.Context, body *topo.Body, p revolveinset.Bored, chord float64, proofs bool) (*topo.Mesh, error) {
	env := topo.Env{Doc: &topo.Document{}, Ref: body.Origin.Producer, Alloc: ScratchAlloc{}}
	turned, ends, holes, err := p.Parts(ctx, env)
	if err != nil {
		return nil, err
	}
	base, err := revolvetess.TessellateRevolve(ctx, turned, p.Turned, chord, sourceLevel(proofs))
	if err != nil {
		return nil, err
	}
	tools := make([]attached, len(holes))
	for i, h := range holes {
		pm, err := prismtess.Build(ctx, h.Body, p.Posts[i], func(loop, seg int) string { return fmt.Sprintf("side(%d,%d)", loop, seg) },
			chord, proofs, nil, 0)
		if err != nil {
			return nil, err
		}
		tools[i] = attach(h, pm)
	}
	return sew(ctx, body, turned, capCovers(p.Plate, ends), base, tools, proofs)
}
