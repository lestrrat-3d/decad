package crossmesh

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// Body records the mesh as a body whose faces stand for own's, the body with the exact faces. The comparison of every
// facet with every other is left to verification. single is the source record of a single bore, or nil.
func (m *Mesh) Body(ctx context.Context, env topo.Env, own *topo.Body, single *facetedrecord.CrossCylinderBoreRecord) (*topo.Body, error) {
	faces := topobuild.Faces(own)
	groups, err := booleaneval.TargetGroups(ctx, own, faces)
	if err != nil {
		return nil, err
	}
	// The facets go in the order of own's faces, because the record makes a face at its first facet, and two faces with
	// the same origins are matched by their order.
	var tris [][3]int
	var src []int
	bore := FirstBore
	for i, f := range faces {
		face := Wall
		if m.order != nil {
			if i >= len(m.order) {
				return nil, declined("the body has other faces than its mesh")
			}
			face = m.order[i]
		} else if m.tube != nil {
			face = m.tube.face(m.Verts, f)
		} else if m.pipe != nil {
			face = m.pipe.face(f, faces[:i])
		} else if m.bars {
			face = m.barFace(f, faces[:i])
		} else if s, flat := f.Surface.(surfacegeom.Plane); flat && bore > FirstBore {
			face = bore - 1 // the floor of the bore before it
		} else if flat {
			// The rims' first vertices are on the two ends.
			o, n := s.Frame.Origin(), s.Frame.N()
			face = End
			if math.Abs(m.Verts[0].Sub(o).Dot(n)) < math.Abs(m.Verts[m.Rims/2].Sub(o).Dot(n)) {
				face = Start
			}
		} else if f.Reversed {
			face = bore
			bore += 2
		}
		if face >= len(m.Facets) {
			return nil, declined("a bore has no facets")
		}
		tris = append(tris, m.Facets[face]...)
		src = append(src, slices.Repeat([]int{i}, len(m.Facets[face]))...)
	}
	audit, err := facetproof.AuditFacetedMesh(ctx, m.Verts, tris)
	if err != nil {
		return nil, err
	}
	v, bound, exact, err := booleaneval.VolumeReading(ctx, audit, m.Volume)
	if err != nil {
		return nil, err
	}
	diameter := 0.0
	ring := m.Verts[:m.Rims]
	if m.bars {
		ring = m.Verts
	}
	for _, p := range ring {
		diameter = max(diameter, 2*p.Sub(m.Verts[0]).Len())
	}
	record := facetedrecord.Payload{Verts: m.Verts, VertexBound: m.Bound, Tris: tris, Src: src, Groups: groups,
		MeshBound: facetproof.FacetBoundMax(tris, m.Bound), VolSymDiff: m.Volume, AreaSlack: m.Area, DPair: diameter,
		Located: topo.NewLocatedError(m.Verts, tris, m.Volume, m.Cells, m.Rest),
		Xform:   r3.Identity(), BooleanSimilaritySource: true, CrossCylinderBore: single,
		HeldChecks: []*topo.HeldCheck{topo.NewHeldCheck(m.Check)}}
	if record.Located != nil {
		// The true body is own's, whose box is read from its exact record.
		extent := booloperand.Extent(own)
		record.Located.Enclosing(topo.BoxOf(m.Verts...).With(topo.Box{Lo: extent.Lo, Hi: extent.Hi}))
	}
	body, err := facetedrecord.BuildWithProof(ctx, env, record, audit, measurement.CubicMillimeters(v, bound), exact)
	if err != nil {
		return nil, err
	}
	// The mesh stands for own's solid, so own's volume, centroid and area are its own too.
	if err := heldmass.TighterArea(body, own.Area); err != nil {
		return nil, err
	}
	return body, heldmass.Tighter(body, heldmass.Of(own))
}

// Check compares every facet with every other. Facets with no corner on a mouth are a plain round prism's, or a turned solid's
// own, whose mesh has its own check. A strip made anew can have a facet between that solid's corners that its mesh did not have.
// A bored pipe's facets between two rims' corners can cross, so all of them are compared.
func (m *Mesh) Check(ctx context.Context) error {
	if m.checked {
		return ctx.Err()
	}
	h := meshbool.HeldRounding{Verts: slices.Clone(m.Verts), Tris: slices.Concat(m.Facets...), Exact: make([]proof.Xpt, len(m.Verts)),
		Moved: make([]bool, len(m.Verts)), Movable: make([]bool, len(m.Verts))}
	for i, v := range m.Verts {
		h.Exact[i], h.Moved[i] = proof.XptOf(v), i >= m.Rims || m.tube != nil
	}
	for _, v := range m.remade {
		h.Moved[v] = true
	}
	return meshbool.CheckHeldRounding(ctx, h, m.Bound, meshbool.DroppedFacets{})
}
