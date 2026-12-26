package revolveseat

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// OnePlacement gives a pair of a Revolve and another operand one placement, where the two are placed differently
// (agent-docs/coplanar-contact-design.md §29.9). It writes the Revolve under the other's placement (revolveplan.Payload.Under),
// or else the other one, if it is a prism, under the Revolve's. Where neither is a Revolve, cylinderBeside writes a cylinder
// as one, which keeps its own placement where that takes no exact restatement. ok is false where nothing was restated. The restated node holds its operand's own faces, or none, and has no
// handle, so no route that meshes or publishes an operand may take it.
func OnePlacement(ctx context.Context, a, b *topo.Body) (*topo.Body, *topo.Body, bool) {
	if a.Payload == nil || b.Payload == nil {
		return a, b, false
	}
	_, okA := a.Payload.(revolveplan.Payload)
	_, okB := b.Payload.(revolveplan.Payload)
	if !okA && !okB {
		return cylinderBeside(ctx, a, b)
	}
	if okA == okB || a.Payload.Transform() == b.Payload.Transform() {
		return a, b, false
	}
	turned, other := &a, &b
	if okB {
		turned, other = &b, &a
	}
	if moved, ok := under(*turned, (*other).Payload.Transform()); ok {
		*turned = moved
		return a, b, true
	}
	moved, ok := under(*other, (*turned).Payload.Transform())
	if ok {
		*other = moved
	}
	return a, b, ok
}

// under is body with its record written under the placement to.
func under(body *topo.Body, to r3.Transform) (*topo.Body, bool) {
	out := &topo.Body{Solid: body.Solid, Origin: body.Origin, Kind: body.Kind, Doc: body.Doc, Lumps: body.Lumps}
	switch p := body.Payload.(type) {
	case revolveplan.Payload:
		moved, ok := p.Under(to)
		out.Payload = moved
		return out, ok
	case prismrecord.Payload:
		moved, ok := prismUnder(p, to)
		out.Payload = moved
		return out, ok
	}
	return nil, false
}

// prismUnder is the exact prism pp written under the placement to. Its section and its levels stay as they are, and its
// plane is restated so that the plane's origin and axes, and the held normal its levels are measured along, lie exactly
// where they were.
func prismUnder(pp prismrecord.Payload, to r3.Transform) (prismrecord.Payload, bool) {
	if !ExactPrism(pp) {
		return prismrecord.Payload{}, false
	}
	frame, rest, ok := prismplacement.Restated(prismplacement.Operand{Frame: pp.Frame, Xform: pp.Xform}, r3.Vec{}, to)
	if !ok || rest != (r3.Vec{}) {
		return prismrecord.Payload{}, false
	}
	normal := func(f r3.Frame, m r3.Transform) proofarith.DyV3 {
		return proofarith.DvSub(proofarith.DvTransform(m, proofarith.DyVec(f.N())), proofarith.DyVec(m.Translation()))
	}
	if !proofarith.DvEqual(normal(frame, to), normal(pp.Frame, pp.Xform)) {
		return prismrecord.Payload{}, false
	}
	pp.Frame, pp.Xform, pp.Carriers = frame, to, nil // the carriers' owner is the prism's body
	return pp, true
}
