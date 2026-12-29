package revolveseat

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// cylinderBeside is OnePlacement for two operands that are no Revolves: it writes one of them, a straight cylinder, as a
// Revolve under the other's placement (agent-docs/coplanar-contact-design.md §29.9 "A moved cylinder"). Of two cylinders
// it takes the thinner one, since the other cannot stand inside it. ok is false where the axis can be placed at floats,
// because a prism's record holds that cylinder too.
func cylinderBeside(ctx context.Context, a, b *topo.Body) (*topo.Body, *topo.Body, bool) {
	ca, okA := wholeCircle(a.Payload)
	cb, okB := wholeCircle(b.Payload)
	turned, other := &b, a
	if !okB || okA && ca.Radius.Mag() < cb.Radius.Mag() {
		turned, other = &a, b
	}
	if !okA && !okB {
		return a, b, false
	}
	moved, ok := TurnedCylinder(ctx, *turned, other.Payload.Transform())
	if ok {
		rp, _ := moved.Payload.(revolveplan.Payload)
		ok = rp.Xform != other.Payload.Transform() || rp.OriginRest != (r3.Vec{})
	}
	if ok {
		*turned = moved
	}
	return a, b, ok
}

// wholeCircle is the section of an exact straight cylinder whose radius is recorded in millimetres.
func wholeCircle(payload topo.Payload) (sectionrecord.CircleSeg, bool) {
	pp, ok := payload.(prismrecord.Payload)
	if !ok || !ExactPrism(pp) || len(pp.Profile.Holes) != 0 || len(pp.Profile.Outer.Segments) != 1 {
		return sectionrecord.CircleSeg{}, false
	}
	circle, ok := pp.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok {
		return sectionrecord.CircleSeg{}, false
	}
	_, ok = readCarrier(circle) // a positive radius in millimetres and finite numbers
	return circle, ok
}

// TurnedCylinder is body, a straight cylinder, written as a Revolve under the placement to, or under its own where a rounded
// turn keeps it from to. The Revolve turns the rectangle
// between the cylinder's two levels about the line through its centre, in the plane of the sweep and the section's U. That
// plane starts at the centre, whose three coordinates are sums that need not be floats: they are held as two floats each,
// and ok is false where two do not hold one. The turn runs in the plane of U and the exact product of the sweep and U, which
// must be the section's V up to sign. The node has no faces. Its record names the cylinder's faces by segment.
func TurnedCylinder(ctx context.Context, body *topo.Body, to r3.Transform) (*topo.Body, bool) {
	circle, ok := wholeCircle(body.Payload)
	if !ok {
		return nil, false
	}
	return turnedRound(ctx, body, circle, 0, to)
}

// TurnedRound is TurnedCylinder under body's own placement, for a cylinder or a tube: a straight sweep of one whole
// circle, with no hole or with one whole circle about the same centre as its hole.
func TurnedRound(ctx context.Context, body *topo.Body) (*topo.Body, bool) {
	pp, ok := body.Payload.(prismrecord.Payload)
	if !ok || !ExactPrism(pp) || len(pp.Profile.Outer.Segments) != 1 || len(pp.Profile.Holes) > 1 {
		return nil, false
	}
	circle, ok := pp.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok {
		return nil, false
	}
	if _, ok = readCarrier(circle); !ok {
		return nil, false
	}
	inner := 0.0
	if len(pp.Profile.Holes) == 1 {
		hole := pp.Profile.Holes[0]
		if len(hole.Segments) != 1 {
			return nil, false
		}
		bore, ok := hole.Segments[0].(sectionrecord.CircleSeg)
		if !ok || bore.Center != circle.Center {
			return nil, false
		}
		if _, ok = readCarrier(bore); !ok || !(bore.Radius.Mag() < circle.Radius.Mag()) {
			return nil, false
		}
		inner = bore.Radius.Mag()
	}
	return turnedRound(ctx, body, circle, inner, pp.Xform)
}

// turnedRound is the reading itself. inner is the bore's radius, 0 for a solid cylinder.
func turnedRound(ctx context.Context, body *topo.Body, circle sectionrecord.CircleSeg, inner float64, to r3.Transform) (*topo.Body, bool) {
	if body.Kind != topo.BodySolid || !body.Solid {
		return nil, false
	}
	pp, _ := body.Payload.(prismrecord.Payload)
	u, v, n := proofarith.DyVec(pp.Frame.U()), proofarith.DyVec(pp.Frame.V()), proofarith.DyVec(pp.Frame.N())
	across := proofarith.DvCross(n, u)
	if !proofarith.DvEqual(across, v) && !proofarith.DvIsZero(proofarith.DvAdd(across, v)) {
		return nil, false
	}
	origin, rest, ok := twoFloats(proofarith.DvAdd(proofarith.DyVec(pp.Frame.Origin()), proofarith.DvAdd(
		proofarith.DvScale(u, proofarith.MustDyOf(circle.Center.U)), proofarith.DvScale(v, proofarith.MustDyOf(circle.Center.V)))))
	if !ok {
		return nil, false
	}
	frame, err := r3.NewFrame(origin, pp.Frame.N(), pp.Frame.U())
	if err != nil || frame.Origin() != origin || frame.U() != pp.Frame.N() || frame.V() != pp.Frame.U() {
		return nil, false
	}
	radius := circle.Radius.Mag()
	corners := []sectionrecord.Point2{{U: pp.Z0, V: inner}, {U: pp.Z1, V: inner}, {U: pp.Z1, V: radius}, {U: pp.Z0, V: radius}}
	loop := make([]sectionrecord.CurveSegment, len(corners))
	for i, corner := range corners {
		loop[i] = sectionrecord.LineSeg{Start: corner, End: corners[(i+1)%len(corners)], TEnd: 1}
	}
	meridian := momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: loop}}
	ax, side, err := revolveplan.ResolveAxisSide(ctx, meridian, revolveaxis.Line2{DU: 1}, freeform.NewFreeformWork())
	if err != nil || side < 0 {
		return nil, false
	}
	// The first segment lies on the axis, or is the bore's wall.
	names := make([][]provenance.Ref, len(loop))
	faces := topobuild.FacesByRole(body)
	for i, role := range []string{provenance.RoleCapEnd, "side(0,0)", provenance.RoleCapStart} {
		face := faces[role]
		if face == nil {
			return nil, false
		}
		names[i+1] = slices.Clone(face.Origins)
	}
	if inner != 0 {
		face := faces["side(1,0)"]
		if face == nil {
			return nil, false
		}
		names[0] = slices.Clone(face.Origins)
	}
	own := revolveplan.Payload{Profile: meridian, Frame: frame, OriginRest: rest, Ax: ax, Phi1: 2 * math.Pi, Full: true,
		Den: revolveangle.FullTurn(), Xform: pp.Xform, RadialProof: ax.RadialProof, SourceSideOrigins: [][][]provenance.Ref{names}}
	turned, ok := own.Under(to)
	if !ok {
		turned = own // a rounded turn: only a turned part of a prism (lean) takes it
	}
	return &topo.Body{Solid: true, Origin: body.Origin, Kind: body.Kind, Doc: body.Doc, Payload: turned}, true
}
