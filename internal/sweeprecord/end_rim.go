package sweeprecord

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/sweeparc"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// RimBlend rounds or bevels the one circular edge rim of rod, the full revolution of a straight run's rectangle
// meridian, and returns the rebuilt solid.
type RimBlend func(rod *topo.Body, rp revolveplan.Payload, rim *topo.Edge) (*topo.Body, error)

// endRim is one selected end rim: the run it bounds and the meridian segment of that run's end disc, 0 at the run's
// start and 2 at its end.
type endRim struct {
	run, disc int
}

// BlendEndRims is the exact route for a Fillet or Chamfer of the end rims of a round composite Sweep whose end run is
// straight (agent-docs/sweep-design.md §20). Each such run becomes the full revolution of its blended meridian, as an
// axial span, and the composite body replays with it. size is the blend's setback along the run and across its end
// disc. ok=false and no error means the receiver or the selection is outside the route.
func BlendEndRims(ctx context.Context, env topo.Env, body *topo.Body, edges []*topo.Edge, size, sizeDelta float64,
	blend RimBlend) (*topo.Body, bool, error) {
	sp, ok := body.Payload.(Payload)
	if !ok {
		return nil, false, nil
	}
	radius, ok := roundSection(sp)
	if !ok {
		return nil, false, nil
	}
	rims, ok := endRims(sp, body, edges)
	if !ok {
		return nil, false, nil
	}
	next := sp
	next.Spans = append([]SpanPayload(nil), sp.Spans...)
	work := freeform.NewFreeformWork()
	for _, rim := range rims {
		span, ok, err := blendEndRun(ctx, env, sp, rim, radius, size, sizeDelta, work, blend)
		if err != nil || !ok {
			return nil, ok, err
		}
		next.Spans[rim.run] = span
	}
	out, err := replayWork(ctx, env, next, NewCompositeWork(next.Prism.Profile))
	return out, true, err
}

// endRims reads edges as end rims of body: each is the edge of the start cap or of the end cap, on a run that is a
// straight line not yet rebuilt.
func endRims(sp Payload, body *topo.Body, edges []*topo.Edge) ([]endRim, bool) {
	ends := map[string]endRim{
		provenance.RoleCapStart: {run: 0, disc: 0},
		provenance.RoleCapEnd:   {run: len(sp.Spans) - 1, disc: 2},
	}
	rims := make([]endRim, 0, len(edges))
	for _, edge := range edges {
		found := false
		for _, face := range edge.Faces {
			for _, origin := range face.Origins {
				rim, ok := ends[origin.Role]
				if !ok || face.Body != body {
					continue
				}
				span := sp.Spans[rim.run]
				if span.Arc || span.Axial || sp.Path.Records[rim.run].Arc != nil {
					return nil, false
				}
				delete(ends, origin.Role)
				rims = append(rims, rim)
				found = true
			}
		}
		if !found {
			return nil, false
		}
	}
	return rims, len(rims) > 0
}

// blendEndRun states the run of rim as an axial span with that rim blended. The meridian frame is the run's own: origin
// at the run's start, U the section's U and V the path direction, so the run is the rectangle [0, radius] × [0, length].
// ok=false means the record does not state that rectangle exactly.
func blendEndRun(ctx context.Context, env topo.Env, sp Payload, rim endRim, radius, size, sizeDelta float64,
	work *freeform.FreeformWork, blend RimBlend) (SpanPayload, bool, error) {
	span := sp.Spans[rim.run]
	record := sp.Path.Records[rim.run]
	section := span.Prism.Frame
	n := section.N()
	if span.Prism.SectionDelta != 0 || !sweeparc.IsZero(sweeparc.Sub(sweeparc.VecOf(section.Origin()), sweeparc.VecOf(record.Start))) {
		return SpanPayload{}, false, nil
	}
	length, ok := exactAlong(record.End, record.Start, n)
	if !ok || !(length > 0) {
		return SpanPayload{}, false, nil
	}
	reach := proofbound.AbsSumUpper(size, sizeDelta)
	if reach >= length {
		return SpanPayload{}, true, fmt.Errorf(`%w: a rim blend of %.6g mm reaches the bend at the far end of a %.6g mm straight run`,
			decaderr.ErrUnsupported, reach, length)
	}
	// meridianDelta tells the recorded coordinates apart by the size, which a size near their rounding would not.
	if size <= 1e-6*(radius+length) {
		return SpanPayload{}, true, fmt.Errorf(`%w: a rim blend of %.6g mm is too small for this run's error bound`,
			decaderr.ErrUnsupported, size)
	}
	frame, ok := exactFrame(record.Start, section.U(), n)
	if !ok {
		return SpanPayload{}, false, nil
	}
	rod, err := revolveAbout(ctx, env, rectangle(radius, 0, length), frame, work)
	if err != nil {
		return SpanPayload{}, true, err
	}
	rp, ok := rod.Payload.(revolveplan.Payload)
	edge := discRim(rod, rim.disc)
	if !ok || edge == nil {
		return SpanPayload{}, true, fmt.Errorf(`%w: the straight sweep run has no end rim`, decaderr.ErrUnsupported)
	}
	blended, err := blend(rod, rp, edge)
	if err != nil {
		return SpanPayload{}, true, err
	}
	result, ok := blended.Payload.(revolveplan.Payload)
	if !ok {
		return SpanPayload{}, true, fmt.Errorf(`%w: the blended sweep run is no revolution`, decaderr.ErrUnsupported)
	}
	// The end disc shrinks by the blend; the section at the bend stays the whole circle.
	discs := [2]float64{radius, radius}
	discs[rim.disc/2] = 0
	caps, err := axialCapSegments(result.Profile, discs, 0, length)
	if err != nil {
		return SpanPayload{}, true, err
	}
	corner := 0.0 // the v of the blended disc
	if rim.disc != 0 {
		corner = length
	}
	if delta := meridianDelta(result.Profile, radius, length, size, sizeDelta, corner); delta != 0 {
		result.SectionDelta, result.SectionWhole, result.RadialProof = delta, true, false
	}
	result.Xform = span.Prism.Xform
	return SpanPayload{Prism: span.Prism, Revolve: result, Axial: true, AxialCaps: caps}, true, nil
}

// meridianDelta bounds how far a blended rectangle meridian's recorded points lie from the ones the blend denotes: how
// far the size may be from the one asked for, and what rounding the rewrite left in each coordinate. Every denoted u is
// 0, radius or radius−size, and every denoted v is 0, length or size in from the blended disc at corner. It is zero
// where the record states the blend exactly.
func meridianDelta(profile momentinput.Profile, radius, length, size, sizeDelta, corner float64) float64 {
	exact := func(x float64) *big.Rat { return new(big.Rat).SetFloat64(x) }
	in := new(big.Rat).Add(exact(corner), exact(size))
	if corner != 0 {
		in.Sub(exact(corner), exact(size))
	}
	us := []*big.Rat{new(big.Rat), exact(radius), new(big.Rat).Sub(exact(radius), exact(size))}
	vs := []*big.Rat{new(big.Rat), exact(length), in}
	nearest := func(denoted []*big.Rat, held float64) float64 {
		best := math.Inf(1)
		for _, x := range denoted {
			best = min(best, proof.RationalFloatError(x, held))
		}
		return best
	}
	var du, dv float64
	for _, segment := range profile.Outer.Segments {
		var points []sectionrecord.Point2
		switch seg := segment.(type) {
		case sectionrecord.LineSeg:
			points = []sectionrecord.Point2{seg.Start, seg.End}
		case sectionrecord.ArcSeg:
			points = []sectionrecord.Point2{seg.Center, seg.Start, seg.End}
		default:
			return math.Inf(1)
		}
		for _, p := range points {
			du, dv = max(du, nearest(us, p.U)), max(dv, nearest(vs, p.V))
		}
	}
	if du == 0 && dv == 0 && sizeDelta == 0 {
		return 0
	}
	return proofbound.AbsSumUpper(du, dv, sizeDelta, sizeDelta)
}

// discRim is the circular edge of rod's end disc built by meridian segment disc.
func discRim(rod *topo.Body, disc int) *topo.Edge {
	role := fmt.Sprintf("side(0,%d)", disc)
	for _, face := range topobuild.Faces(rod) {
		for _, origin := range face.Origins {
			if origin.Role == role && len(face.Loops) == 1 && len(face.Loops[0].CoEdges) == 1 {
				return face.Loops[0].CoEdges[0].Edge
			}
		}
	}
	return nil
}
