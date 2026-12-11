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
type prismTranslation struct {
	once    sync.Once
	ids     *topo.PrismTranslationIDs
	source  *prismrecord.TranslationShape
	motion  r3.Transform
	pattern *resolvedPattern
	index   int
}

func reservePrismTranslation(ctx context.Context, d *Document, ref producerID, p *prismTranslation) *Body {
	ids := d.n.ReservePrismTranslationIDs(ctx, p.source.Curves)
	if ids == nil {
		return nil
	}
	p.ids = ids
	return bornBody(&Body{translation: p, n: topo.Body{
		Doc: documentNode(d), Origin: provenance.Ref{Producer: ref, Role: provenance.RoleBody},
		Kind: topo.BodySolid, Solid: true, GeometryPending: true,
	}})
}

// completePrismTranslation builds the world record into the original identity
// node. The reserved context keeps IDs stable when reads happen out of order.
func (b *Body) completePrismTranslation() {
	p := b.translation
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
			err = patternassembly.CompletePrismTranslation(ctx, env, p.pattern.Spec, payload, p.index, node)
		} else {
			payload.Xform = p.motion
			err = prismrecord.CompleteTranslation(ctx, env, payload, node)
		}
		if err != nil {
			panic("decad: admitted prism translation failed: " + err.Error())
		}
		node.GeometryPending = false
	})
}

func patternTranslationSource(rp resolvedPattern, b *Body) *prismrecord.TranslationShape {
	if rp.Circular || rp.Dir.Len() != 1 || !prismrecord.TranslationGrid(rp.Dir.X) || !prismrecord.TranslationGrid(rp.Dir.Y) ||
		!prismrecord.TranslationGrid(rp.Dir.Z) || !prismrecord.TranslationGrid(rp.StepMM) || !rp.StepRat.IsInt() {
		return nil
	}
	source := prismrecord.TranslationShapeOf(bodyNode(b))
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

func sharedPatternTranslations(ctx context.Context, d *Document, rp resolvedPattern, b *Body, keeping bool) ([]*Body, error) {
	source := patternTranslationSource(rp, b)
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
		p := &prismTranslation{source: source, index: i}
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
		instance := reservePrismTranslation(ctx, d, ref+producerID(i-1), p)
		if instance == nil {
			return nil, nil
		}
		out = append(out, instance)
	}
	return out, nil
}
