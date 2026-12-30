package brepmodify

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/rimbevel"
	"github.com/lestrrat-3d/decad/internal/rimoffset"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/sketchrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// bevelChordShare is the part of the body's own Boolean chord tolerance the direct mesh is held to. A later Boolean's
// chord follows the diameter of its pair, which is never below the body's own.
const bevelChordShare = 0.4

// bevelRims builds the chamfered prism as one mesh (internal/rimbevel), under the one identity env.Ref. Its walls and
// caps carry the tags and roles of body's faces, as a Cut's result does, and its bevels the role chamfer(k). Any error
// but a context's leaves the receiver to cutRims.
func bevelRims(ctx context.Context, env topo.Env, body *topo.Body, pp prismrecord.Payload, rims []rim, d float64) (*topo.Body, error) {
	holes, loops, err := roundHoles(pp.Profile.Holes)
	if err != nil {
		return nil, err
	}
	faces, err := bevelSources(body, len(pp.Profile.Outer.Segments), len(holes))
	if err != nil {
		return nil, err
	}
	off, err := rimoffset.OffsetLoop(pp.Profile.Outer, d, rimoffset.MaxDeviationRatio*d)
	if err != nil {
		return nil, err
	}
	// sketch decides whether the outline and its offset are simple loops, one inside the other.
	_, ring, err := rimRing(ctx, pp, pp.Z0, pp.Profile.Outer.Segments, off.Segments)
	if err != nil {
		return nil, err
	}
	if err := ringOf(ring, pp.Profile.Outer.Segments, off.Segments); err != nil {
		return nil, err
	}
	if len(holes) != 0 {
		// sketch also decides that every hole lies inside the offset, clear of it and of the other holes.
		_, field, err := rimRing(ctx, pp, pp.Z0, off.Segments, loops...)
		if err != nil {
			return nil, err
		}
		if err := ringOf(field, off.Segments, loops...); err != nil {
			return nil, err
		}
	}
	matches, err := rimoffset.Matches(pp.Profile.Outer, off)
	if err != nil {
		return nil, err
	}
	in := rimbevel.Input{Frame: pp.Frame, Z0: pp.Z0, Z1: pp.Z1, Setback: d,
		Outline: pp.Profile.Outer.Segments, Offset: off.Segments, Matches: matches,
		Holes:  holes,
		Target: bevelChordShare * meshbool.ChordFactor * body.Bounds.Max.Sub(body.Bounds.Min).Len()}
	for _, r := range rims {
		in.Start, in.End = in.Start || r.start, in.End || !r.start
	}
	m, err := rimbevel.Build(ctx, in)
	if err != nil {
		return nil, err
	}

	groups, err := booleaneval.TargetGroups(ctx, body, faces)
	if err != nil {
		return nil, err
	}
	for k := range m.Faces - len(groups) {
		groups = append(groups, facetedrecord.Group{
			Origins: []provenance.Ref{{Producer: env.Ref, Role: fmt.Sprintf("chamfer(%d)", k)}},
			Source:  facetedrecord.BlendSource(env.Ref, k),
		})
	}
	bounds := slices.Repeat([]float64{m.Bound}, len(m.Verts))
	diameter := facetedrecord.SourceDiameterUpper(m.Verts, m.Bound)
	audit, err := facetproof.AuditFacetedMesh(ctx, m.Verts, m.Tris)
	if err != nil {
		return nil, err
	}
	volume, volumeBound, exact, err := booleaneval.VolumeReading(ctx, audit, m.Volume)
	if err != nil {
		return nil, err
	}
	return facetedrecord.BuildWithProof(ctx, env, facetedrecord.Payload{
		Verts: m.Verts, VertexBound: bounds, Tris: m.Tris, Src: m.Face, Groups: groups, MeshBound: m.Bound,
		VolSymDiff: m.Volume, AreaSlack: m.Area, DPair: diameter, Xform: r3.Identity(), BooleanSimilaritySource: true,
		BordersInSlack: true, // Mesh.Area bounds every union of faces, borders included.
		// Verify runs the test of every facet against every other.
		HeldChecks: []*topo.HeldCheck{topo.NewHeldCheck(func(ctx context.Context) error {
			return loftmesh.LoftCrossingAuditBounded(proofbound.NewWorkBudget(ctx), m.Verts, m.Tris, 65_536, 256_000_000)
		})},
	}, audit, measurement.CubicMillimeters(volume, volumeBound), exact)
}

// roundHoles reads each hole of a section as one circle, and refuses any other hole.
func roundHoles(records []sectionrecord.LoopRecord) ([]sectionrecord.CircleSeg, [][]sectionrecord.CurveSegment, error) {
	circles := make([]sectionrecord.CircleSeg, len(records))
	loops := make([][]sectionrecord.CurveSegment, len(records))
	for i, record := range records {
		circle, ok := sectionrecord.CircleSeg{}, false
		if len(record.Segments) == 1 {
			circle, ok = record.Segments[0].(sectionrecord.CircleSeg)
		}
		if !ok {
			return nil, nil, fmt.Errorf(`%w: the direct rim bevel takes round holes only`, decaderr.ErrUnsupported)
		}
		circles[i], loops[i] = circle, record.Segments
	}
	return circles, loops, nil
}

// bevelSources returns the faces of body, a prism of an outer loop of n segments and holes round holes: the wall of each
// outer segment in order, the start and end caps, then the wall of each hole. It refuses a prism whose faces are not
// exactly those.
func bevelSources(body *topo.Body, n, holes int) ([]*topo.Face, error) {
	roles := topobuild.FacesByRole(body)
	names := make([]string, 0, n+2+holes)
	for j := range n {
		names = append(names, fmt.Sprintf("side(0,%d)", j))
	}
	names = append(names, provenance.RoleCapStart, provenance.RoleCapEnd)
	for h := range holes {
		names = append(names, fmt.Sprintf("side(%d,0)", h+1))
	}
	out := make([]*topo.Face, 0, len(names))
	for _, name := range names {
		if f := roles[name]; f != nil && !slices.Contains(out, f) {
			out = append(out, f)
		}
	}
	if len(out) != len(names) || len(topobuild.Faces(body)) != len(names) {
		return nil, fmt.Errorf(`%w: the prism's faces are not one per segment, one per hole and two caps`, decaderr.ErrUnsupported)
	}
	return out, nil
}

// ringOf checks that ring, a region sketch found valid, is bounded by the whole curves of outer and of every hole and by
// nothing else. What sketch says of ring then holds for the two records. Drawing a record moves a joint whose two segments
// disagree on it.
func ringOf(ring *sketch.Profile, outer []sectionrecord.CurveSegment, inner ...[]sectionrecord.CurveSegment) error {
	border, holes, err := sketchrecord.RecordProfileLoops(ring)
	if err != nil {
		return err
	}
	missing := func(want []sectionrecord.CurveSegment) bool {
		return !slices.ContainsFunc(holes, func(got sectionrecord.LoopRecord) bool { return sameCurves(got.Segments, want) })
	}
	if len(holes) != len(inner) || !sameCurves(border.Segments, outer) || slices.ContainsFunc(inner, missing) {
		return fmt.Errorf(`%w: the rim and its offset do not bound one ring`, decaderr.ErrUnsupported)
	}
	return nil
}

// sameCurves reports that border, a simple loop and so without repeats, is made of the curves of want, each whole. A
// curve may be walked either way.
func sameCurves(border, want []sectionrecord.CurveSegment) bool {
	same := func(got, want sectionrecord.CurveSegment) bool {
		switch g := got.(type) {
		case sectionrecord.CircleSeg:
			w, ok := want.(sectionrecord.CircleSeg)
			return ok && g.Center == w.Center && g.Radius == w.Radius && math.Abs(g.TEnd-g.TStart) == 1
		case sectionrecord.FitSplineSeg:
			w, ok := want.(sectionrecord.FitSplineSeg)
			return ok && slices.Equal(g.Fit, w.Fit) && min(g.TStart, g.TEnd) == 0 && max(g.TStart, g.TEnd) == 1
		case sectionrecord.LineSeg:
			w, ok := want.(sectionrecord.LineSeg)
			return ok && (g.Start == w.Start && g.End == w.End || g.Start == w.End && g.End == w.Start) &&
				min(g.TStart, g.TEnd) == 0 && max(g.TStart, g.TEnd) == 1
		}
		return false
	}
	return len(border) == len(want) && !slices.ContainsFunc(border, func(got sectionrecord.CurveSegment) bool {
		return !slices.ContainsFunc(want, func(w sectionrecord.CurveSegment) bool { return same(got, w) })
	})
}
