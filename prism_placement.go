package decad

import (
	"context"
	"sync"

	"github.com/lestrrat-3d/decad/internal/patternassembly"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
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
	corners []topo.CornerImage // of the source's HeldCorners, settled with the geometry

	sectionSource *prismPlacement
	sectionMu     sync.Mutex
	moved         *prismrecord.Payload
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

func (p *prismPlacement) mirrorPlacement(ctx context.Context, reflection r3.Transform) *prismPlacement {
	shape, base := p.source, p.motion
	sectionSource := p.sectionSource
	if p.pattern != nil {
		// A frame-keeping pattern moves the profile itself. Preserve that
		// record so the later reader gets the same exact section and frame.
		p.sectionMu.Lock()
		moved, err := p.movedProfile(ctx)
		p.sectionMu.Unlock()
		if err != nil {
			return nil
		}
		shape, base = shape.WithMovedProfile(moved), moved.Xform
		sectionSource = p
	}
	if shape == nil || !shape.AdmitsCopyMotion(reflection) {
		return nil
	}
	composed, err := base.Then(reflection)
	if err != nil || !shape.Admits(composed) {
		return nil
	}
	return &prismPlacement{
		source: shape, motion: composed, sectionSource: sectionSource,
	}
}

// movedProfile reads or prepares the frame-keeping recipe under sectionMu.
func (p *prismPlacement) movedProfile(ctx context.Context) (prismrecord.Payload, error) {
	if p.moved != nil {
		return *p.moved, nil
	}
	moved, err := patternassembly.MovePrismProfile(ctx, p.pattern.Spec, p.source.Payload, p.index)
	if err == nil {
		p.moved = &moved
	}
	return moved, err
}

// completePrismPlacement builds the world record into the original identity
// node. The reserved context keeps IDs stable when reads happen out of order.
func (b *Body) completePrismPlacement() {
	p := b.placement
	if p == nil {
		return
	}
	p.once.Do(func() {
		node := shapeNode(b)
		env := envOf(node.Doc, node.Origin.Producer)
		ctx := p.ids.Context()
		payload := p.source.Payload
		section := p.sectionSource
		if p.pattern != nil {
			section = p
		}
		var err error
		if section != nil {
			// The first geometry read resolves the common section walks.
			// Later builds share that record just as eager placements do.
			section.sectionMu.Lock()
			defer section.sectionMu.Unlock()
			payload, err = section.movedProfile(ctx)
		}
		if p.pattern == nil {
			payload.Xform = p.motion
		}
		if err == nil {
			err = prismrecord.CompletePlacement(ctx, env, payload, node)
		}
		if err != nil {
			panic("decad: admitted prism placement failed: " + err.Error())
		}
		if len(p.corners) != 0 {
			node.HeldCorners = topo.SettleCorners(p.corners, topobuild.Vertices(node))
		}
		node.GeometryPending = false
		if section != nil && section.moved.Walks == nil {
			built, ok := node.ReadPayload().(prismrecord.Payload)
			if !ok {
				panic("decad: completed prism placement lost its payload")
			}
			section.moved.Walks = built.Walks
		}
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
	shapeOf := prismrecord.PlacementShapeOf
	if keeping {
		shapeOf = prismrecord.LinearPatternShapeOf
	}
	source := shapeOf(bodyNode(b))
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

// carryCorners gives moved, the image of source under motion, the corners source holds for its operands
// (topo.Body.HeldCorners). A placement whose geometry is not built yet settles them when it is. source is not built for it.
func carryCorners(moved, source *Body, motion r3.Transform) {
	var images []topo.CornerImage
	if source.placement != nil {
		images = source.placement.corners
	} else if node := ownNode(source); len(node.HeldCorners) != 0 {
		images = topo.CornerImages(node.HeldCorners, node.ReadPayload().Transform())
	}
	if len(images) == 0 {
		return
	}
	images = topo.MoveCorners(images, motion)
	if moved.placement != nil {
		moved.placement.corners = images
		return
	}
	node := ownNode(moved)
	node.HeldCorners = topo.SettleCorners(images, topobuild.Vertices(node))
}
