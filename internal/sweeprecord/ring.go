package sweeprecord

import (
	"context"
	"math/big"
	"slices"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

// RingWall lines a bent round bar with a wall t mm thick and opens both its ends: the bar's own sweep over the ring
// between its circle and the circle t inside it (agent-docs/modify-design.md §8, "A bent round bar"). ok is false where payload is not an
// open solid sweep along an arc or several spans of one full circle, built on exactly its path, where AxialCut has
// turned one of its spans, or where the inner radius is no positive float; the caller then refuses as it would without
// this route.
func RingWall(ctx context.Context, env topo.Env, payload topo.Payload, t float64) (*topo.Body, bool, error) {
	sp, ok := payload.(Payload)
	if !ok || sp.SurfaceResult || sp.ClosedCircle || sp.ClosedComposite || sp.Off != (OffPath{}) ||
		len(sp.Spans) == 0 && !sp.Arc || slices.ContainsFunc(sp.Spans, func(span SpanPayload) bool { return span.Axial }) {
		return nil, false, nil
	}
	profile := sp.Prism.Profile
	if len(sp.Spans) == 0 {
		profile = sp.Revolve.Profile
	}
	if len(profile.Holes) != 0 || len(profile.Outer.Segments) != 1 {
		return nil, false, nil
	}
	outer, circle := profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !circle || outer.Radius.Unit() != units.Millimeter {
		return nil, false, nil
	}
	radius := outer.Radius.Mag() - t
	whole, thick := proofarith.FloatRat(outer.Radius.Mag()), proofarith.FloatRat(t)
	if whole == nil || thick == nil || !(radius > 0) || new(big.Rat).Sub(whole, thick).Cmp(proofarith.FloatRat(radius)) != 0 {
		return nil, false, nil
	}
	// A hole walks its circle the other way round.
	inner := outer
	inner.Radius, inner.CCW = units.Millimeters(radius), !outer.CCW
	inner.TStart, inner.TEnd = outer.TEnd, outer.TStart
	profile.Holes = []sectionrecord.LoopRecord{{Segments: []sectionrecord.CurveSegment{inner}}}

	sp.Prism.Profile, sp.Prism.Walks = profile, nil
	sp.Revolve.Profile = profile
	sp.Spans = slices.Clone(sp.Spans)
	for i := range sp.Spans {
		sp.Spans[i].Prism.Profile, sp.Spans[i].Prism.Walks = profile, nil
		sp.Spans[i].Revolve.Profile = profile
	}
	body, err := sp.Placed(ctx, env, sp.Transform())
	return body, true, err
}
