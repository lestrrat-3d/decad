package decad

import (
	"context"
	"sync"

	"github.com/lestrrat-3d/decad/internal/patternassembly"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// A placement owns the source record and the identity reservation for one
// world-space reading. Document membership is independent of that reading.
type prismPlacement struct {
	once    sync.Once
	ids     *topo.PrismPlacementIDs
	source  *prismrecord.PlacementShape
	motion  r3.Transform
	pattern *resolvedPattern
	index   int
}

func reservePrismPlacement(ctx context.Context, d *Document, ref producerID, p *prismPlacement) *Body {
	ids := d.n.ReservePrismPlacementIDs(ctx, p.source.Curves)
	if ids == nil {
		return nil
	}
	p.ids = ids
	return bornBody(&Body{placement: p, n: topo.Body{
		Doc: documentNode(d), Origin: provenance.Ref{Producer: ref, Role: provenance.RoleBody},
		Kind: topo.BodySolid, Solid: true, GeometryPending: true,
	}})
}

// completePrismPlacement builds the world record into the original identity
// node. The reserved context keeps IDs stable when reads happen out of order.
func (b *Body) completePrismPlacement() {
	p := b.placement
	if p == nil {
		return
	}
	p.once.Do(func() {
		node := bodyIdentityNode(b)
		env := envOf(node.Doc, node.Origin.Producer)
		ctx := p.ids.Context()
		payload := p.source.Payload
		var err error
		if p.pattern != nil {
			err = patternassembly.CompletePrismPlacement(ctx, env, p.pattern.Spec, payload, p.index, node)
		} else {
			payload.Xform = p.motion
			err = prismrecord.CompletePlacement(ctx, env, payload, node)
		}
		if err != nil {
			panic("decad: admitted prism placement failed: " + err.Error())
		}
		node.GeometryPending = false
	})
}

func patternPlacementSource(rp resolvedPattern, b *Body, keeping bool) *prismrecord.PlacementShape {
	if rp.Circular {
		if !keeping || rp.Count != 2 && rp.Count != 4 {
			return nil
		}
		source := prismrecord.PlacementShapeOf(bodyNode(b))
		if source == nil || !source.AdmitsQuarterPattern(rp.Center) {
			return nil
		}
		return source
	}
	if rp.Dir.Len() != 1 || !prismrecord.PlacementGrid(rp.Dir.X) || !prismrecord.PlacementGrid(rp.Dir.Y) ||
		!prismrecord.PlacementGrid(rp.Dir.Z) || !prismrecord.PlacementGrid(rp.StepMM) || !rp.StepRat.IsInt() {
		return nil
	}
	source := prismrecord.PlacementShapeOf(bodyNode(b))
	if source == nil {
		return nil
	}
	last, err := rp.WorldMotion(rp.Count - 1)
	if err != nil || !source.Admits(last) {
		return nil
	}
	last, err = composePatternMotion(source.Payload.Xform, last)
	if err != nil || !source.Admits(last) {
		return nil
	}
	return source
}

func sharedPatternPlacements(ctx context.Context, d *Document, rp resolvedPattern, b *Body, keeping bool) ([]*Body, error) {
	source := patternPlacementSource(rp, b, keeping)
	if source == nil || ctx.Value(operationHistorySuppressedKey{}) != nil {
		return nil, nil
	}
	ref := d.producerAt(ctx)
	if !keeping {
		if _, err := d.evalContext(ctx); err != nil {
			return nil, err
		}
	}
	out := make([]*Body, 0, rp.Count-1)
	for i := 1; i < rp.Count; i++ {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		p := &prismPlacement{source: source, index: i}
		if keeping {
			p.pattern = &rp
		} else {
			motion, err := rp.WorldMotion(i)
			if err != nil {
				return nil, err
			}
			p.motion, err = composePatternMotion(source.Payload.Xform, motion)
			if err != nil {
				return nil, err
			}
		}
		instance := reservePrismPlacement(ctx, d, ref+producerID(i-1), p)
		if instance == nil {
			return nil, nil
		}
		out = append(out, instance)
	}
	return out, nil
}
