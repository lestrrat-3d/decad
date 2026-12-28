package brepmodify

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/r3"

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
	if len(pp.Profile.Holes) != 0 {
		return nil, fmt.Errorf(`%w: the direct rim bevel takes a prism without holes`, decaderr.ErrUnsupported)
	}
	faces, err := bevelSources(body, len(pp.Profile.Outer.Segments))
	if err != nil {
		return nil, err
	}
	off, err := rimoffset.OffsetLoop(pp.Profile.Outer, d, rimoffset.MaxDeviationRatio*d)
	if err != nil {
		return nil, err
	}
	// sketch decides whether the offset outline is one simple loop inside the recorded one.
	if _, _, err := rimRing(ctx, pp, pp.Z0, pp.Profile.Outer.Segments, off.Segments); err != nil {
		return nil, err
	}
	matches, err := rimoffset.Matches(pp.Profile.Outer, off)
	if err != nil {
		return nil, err
	}
	in := rimbevel.Input{Frame: pp.Frame, Z0: pp.Z0, Z1: pp.Z1, Setback: d,
		Outline: pp.Profile.Outer.Segments, Offset: off.Segments, Matches: matches,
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
	bevels := make(map[int]int)
	src := make([]int, len(m.Tris))
	for i, label := range m.Label {
		switch {
		case label == rimbevel.StartCap:
			src[i] = m.Segments
		case label == rimbevel.EndCap:
			src[i] = m.Segments + 1
		case label < m.Segments:
			src[i] = label
		default:
			g, ok := bevels[label]
			if !ok {
				k := len(bevels)
				g = len(groups)
				bevels[label] = g
				groups = append(groups, facetedrecord.Group{
					Origins: []provenance.Ref{{Producer: env.Ref, Role: fmt.Sprintf("chamfer(%d)", k)}},
					Source:  facetedrecord.BlendSource(env.Ref, k),
				})
			}
			src[i] = g
		}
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
	verts, tris := m.Verts, m.Tris
	return facetedrecord.BuildWithProof(ctx, env, facetedrecord.Payload{
		Verts: verts, VertexBound: bounds, Tris: tris, Src: src, Groups: groups, MeshBound: m.Bound,
		VolSymDiff: m.Volume, AreaSlack: m.Area, DPair: diameter, Xform: r3.Identity(), BooleanSimilaritySource: true,
		BordersInSlack: true, // Mesh.Area bounds every union of faces, borders included.
		// Verify runs the test of every facet against every other.
		HeldChecks: []*topo.HeldCheck{topo.NewHeldCheck(func(ctx context.Context) error {
			const maxFacets, maxScans = 65_536, 256_000_000
			return loftmesh.LoftCrossingAuditBounded(proofbound.NewWorkBudget(ctx), verts, tris, maxFacets, maxScans)
		})},
	}, audit, measurement.CubicMillimeters(volume, volumeBound), exact)
}

// bevelSources returns the faces of body, a prism of one loop of n segments: the wall of each segment in order, then the
// start and end caps. It refuses a prism whose faces are not exactly those.
func bevelSources(body *topo.Body, n int) ([]*topo.Face, error) {
	roles := topobuild.FacesByRole(body)
	names := make([]string, 0, n+2)
	for j := range n {
		names = append(names, fmt.Sprintf("side(0,%d)", j))
	}
	names = append(names, provenance.RoleCapStart, provenance.RoleCapEnd)
	out := make([]*topo.Face, 0, len(names))
	for _, name := range names {
		f := roles[name]
		if f == nil || slices.Contains(out, f) {
			return nil, fmt.Errorf(`%w: the prism has no face of its own for %s`, decaderr.ErrUnsupported, name)
		}
		out = append(out, f)
	}
	if len(topobuild.Faces(body)) != len(out) {
		return nil, fmt.Errorf(`%w: the prism has faces its section does not name`, decaderr.ErrUnsupported)
	}
	return out, nil
}
