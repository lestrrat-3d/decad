package revolveseat

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

// JoinVoid returns in less the full Revolve tool, whose axis is exactly that of one hole it touches: a ball under a drilled
// hole, a wider mouth. P − V − T = P − (V ∪ T), so the hole's whole tool and tool are joined, and the join is one hole in
// the place of the old one. The int is the place that the old hole had in in.Voids; the new one is the last. The other
// answers are AddVoid's.
func (in Inset) JoinVoid(ctx context.Context, tool *topo.Body, origins func(role string) []provenance.Ref) (Inset, int, bool, error) {
	for i, old := range in.Voids {
		joined, ok, err := joinTools(ctx, old.Tool, tool)
		if err != nil {
			return Inset{}, 0, false, err
		}
		if !ok {
			continue
		}
		rest := in
		rest.Voids = slices.Delete(slices.Clone(in.Voids), i, i+1)
		out, ok, err := rest.AddVoid(ctx, joined, origins)
		return out, i, ok, err
	}
	return Inset{}, 0, false, nil
}

// JoinHole is JoinVoid for a straight round hole of the prism's section, which it takes out of the section. The hole is
// read as the full Revolve of a rectangle about tool's axis, from below the lower cap to above the higher one. The int is
// the hole's place in the section's list of holes.
func (in Inset) JoinHole(ctx context.Context, tool *topo.Body, origins func(role string) []provenance.Ref) (Inset, int, bool, error) {
	rp, pp, ok := operandsHoled(tool, &topo.Body{Kind: topo.BodySolid, Solid: true, Payload: in.Prism}, true)
	// The holes of a turned host's ring are not the body's.
	if !ok || rp.ArcShift != 0 || in.Host != nil || len(pp.Profile.Holes) == 0 {
		return Inset{}, 0, false, nil
	}
	m, span, ok := axialSpan(rp, pp)
	if !ok {
		return Inset{}, 0, false, nil
	}
	_, side, ok := m.reach(nil, nil)
	at := slices.IndexFunc(pp.Profile.Holes, func(hole sectionrecord.LoopRecord) bool {
		c, round := hole.Segments[0].(sectionrecord.CircleSeg)
		if !round || len(hole.Segments) != 1 || min(c.TStart, c.TEnd) != 0 || max(c.TStart, c.TEnd) != 1 ||
			c.Radius.Unit() != units.Millimeter {
			return false
		}
		centre := pointOf(c.Center)
		return centre.ok() && centre.sub(point{u: span.Centre[0], v: span.Centre[1]}).norm2().Sign() == 0
	})
	if !ok || at < 0 {
		return Inset{}, 0, false, nil
	}
	circle, _ := pp.Profile.Holes[at].Segments[0].(sectionrecord.CircleSeg)
	radius := circle.Radius.Mag()
	// Whole numbers past the caps, whose points the plane is likely to hold exactly.
	bar, ok, err := m.standIn(ctx, rp, math.Floor(span.Z0-radius), math.Ceil(span.Z1+radius), 0, float64(side)*radius)
	if err != nil || !ok {
		return Inset{}, 0, false, err
	}
	// The segments are standIn's: the axis, a cap, the wall and a cap. The caps lie outside the prism and name no face.
	bar.SourceSideOrigins = [][][]provenance.Ref{{nil, nil, slices.Clone(origins(fmt.Sprintf("side(%d,0)", at+1))), nil}}
	joined, ok, err := joinTools(ctx, bar, tool)
	if err != nil || !ok {
		return Inset{}, 0, false, err
	}
	in.Prism.Profile.Holes = slices.Delete(slices.Clone(pp.Profile.Holes), at, at+1)
	out, ok, err := in.AddVoid(ctx, joined, origins)
	return out, at, ok, err
}

// joinTools joins a hole's tool, whose record holds its faces' names, with tool, where both turn about one line of space.
// The result has no faces either.
func joinTools(ctx context.Context, old revolveplan.Payload, tool *topo.Body) (*topo.Body, bool, error) {
	was := &topo.Body{Kind: topo.BodySolid, Solid: true, Payload: old}
	for _, route := range []func(context.Context, meshbool.OperationKind, *topo.Body, *topo.Body) (revolveplan.Payload, bool, bool, error){
		revolveplan.PrepareCommonAxis, TurnedPair, BallPair,
	} {
		join, ok, empty, err := route(ctx, meshbool.OpUnion, was, tool)
		if err != nil {
			return nil, false, err
		}
		if ok && !empty {
			return &topo.Body{Kind: topo.BodySolid, Solid: true, Origin: tool.Origin, Doc: tool.Doc, Payload: join}, true, nil
		}
	}
	return nil, false, nil
}

// named is rp, read from body, with the names of body's faces by segment, so that a later join finds them without body.
func named(body *topo.Body, rp revolveplan.Payload) (revolveplan.Payload, bool, error) {
	names := make([][]provenance.Ref, len(rp.Profile.Outer.Segments))
	for i := range names {
		refs, ok, err := revolveplan.SourceFace(body, rp, prismcells.Origin{Hole: -1, Segment: i})
		if err != nil || !ok {
			return revolveplan.Payload{}, false, err
		}
		names[i] = refs
	}
	rp.SourceSideOrigins = [][][]provenance.Ref{names}
	return rp, true, nil
}
