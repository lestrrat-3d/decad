package booleaneval

import (
	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// sourcePlanes names the plane that the true piece of each facet of owner's
// mesh m lies on, for the gate a Verify call runs (evaluator-design §9, "Source
// planes a small gap apart"): the retained plane where there is one
// (retainedPlaneOf), and otherwise the plane the face's TruePlane or its own
// corners fix (agent-docs/faceted-source-retention-design.md §3.7). walls are
// owner's displaced walls, which have no such plane, and neither has a chorded
// loft wall nor a face that states a departure from its plane.
//
// The returned function is not safe for concurrent use.
func sourcePlanes(owner *topo.Body, m *topo.Mesh, walls map[*topo.Face]struct{}) func(facet int) (meshbool.SourcePlane, bool) {
	retained := retainedPlaneOf(m)
	truths := map[*topo.Face]*topo.TruePlane{}
	return func(facet int) (meshbool.SourcePlane, bool) {
		if frame, delta, ok := retained(facet); ok {
			plane, ok := meshbool.SourcePlaneOfFrame(frame, delta)
			plane.Unproven = facet < len(m.Source) && m.Source[facet] != nil && m.Source[facet].TruePlane.Unproven()
			return plane, ok
		}
		if facet >= len(m.Source) || m.Source[facet] == nil {
			return meshbool.SourcePlane{}, false
		}
		f := m.Source[facet]
		truth, seen := truths[f]
		if !seen {
			if _, displaced := walls[f]; !displaced && !f.InsetPlane {
				truth = planarFaceTruth(owner, f)
			}
			truths[f] = truth
		}
		if truth == nil {
			return meshbool.SourcePlane{}, false
		}
		if truth.Exact() {
			return meshbool.SourcePlaneOfFrame(f.Surface.(surfacegeom.Plane).Frame, 0) //nolint:forcetypeassert // planarFaceTruth answers for a Plane only
		}
		corners, ok := truth.Corners()
		if !ok {
			return meshbool.SourcePlane{}, false
		}
		// A true point lies within the face's bound of a held facet of the face.
		reach := 0.0
		for _, v := range m.Triangles[facet] {
			reach = max(reach, distanceUpper(m.Vertices[v], corners[0].At))
		}
		return meshbool.SourcePlaneOfCorners(corners, proofbound.AbsSumUpper(reach, m.FaceBound[f], m.Bound))
	}
}

// sheets names, for a facet of owner's mesh m on a flat face that states a
// departure along its normal and none of its normal or its extent, the plane of
// the face's tag and the face: the true piece lies in a plane parallel to that
// one, the same for every facet of the face (topo.Face.AxialDelta). A flat face
// that states no such departure and is proven to have one true plane
// (planarFaceTruth) gets the plane through three of its corners, which states
// how far the true one is turned from it. walls are owner's displaced walls,
// which state no such plane.
//
// The returned function is not safe for concurrent use.
func sheets(owner *topo.Body, m *topo.Mesh, walls map[*topo.Face]struct{}) func(facet int) (meshbool.SourcePlane, *topo.Face, bool) {
	type read struct {
		plane meshbool.SourcePlane
		ok    bool
	}
	byCorners := map[*topo.Face]read{}
	return func(facet int) (meshbool.SourcePlane, *topo.Face, bool) {
		if facet >= len(m.Source) || m.Source[facet] == nil {
			return meshbool.SourcePlane{}, nil, false
		}
		f := m.Source[facet]
		tag, flat := f.Surface.(surfacegeom.Plane)
		if _, displaced := walls[f]; !flat || displaced || f.InsetPlane || f.TruePlane.Unproven() || chordedLoftWall(owner, f) || f.DenotationMayDiffer ||
			f.ExtentDelta != 0 || f.AxialDelta != 0 && f.NormalBound != 0 {
			return meshbool.SourcePlane{}, nil, false
		}
		if !(f.AxialDelta > 0) {
			at, seen := byCorners[f]
			if !seen {
				// planarFaceTruth proves that the face has one true plane, and each corner lies near a point of it.
				if truth := planarFaceTruth(owner, f); truth != nil {
					at.plane, at.ok = facetedrecord.ClosestFacePlane(f, truth)
				}
				byCorners[f] = at
			}
			return at.plane, f, at.ok
		}
		plane, ok := meshbool.SourcePlaneOfFrame(tag.Frame, f.AxialDelta)
		return plane, f, ok
	}
}

// planarFaceTruth is the statement of the one true plane of f, or nil when
// nothing proves one.
func planarFaceTruth(owner *topo.Body, f *topo.Face) *topo.TruePlane {
	tag, ok := f.Surface.(surfacegeom.Plane)
	if !ok || f.TruePlane.Unproven() || chordedLoftWall(owner, f) {
		return nil
	}
	if f.TruePlane.Names(tag) {
		return f.TruePlane
	}
	// A retained tag's normal departure is a placement's, which keeps the face planar. A built face states one when its
	// true piece leaves the tag.
	if f.AxialDelta != 0 || f.ExtentDelta != 0 || f.NormalBound != 0 && !f.RetainedTag {
		return nil
	}
	return facetedrecord.FaceTruePlane(tag, f)
}

func distanceUpper(a, b r3.Vec) float64 {
	return proofbound.DvLenUpper(proofbound.HeldDelta(a, b))
}

// pieceBounds returns a function that bounds, for each facet of m, how far a
// point of its true piece lies from the held face. The face's own bound says it
// of every point of the face, and the corner bounds of a facet of the facet
// itself. A corner beside a curved face takes that face's bound, so the smaller
// of the two is often the face's own.
//
// The corner bounds are read on the first call, because the gate asks only for a
// pair it would refuse. The function is not safe for concurrent use.
func pieceBounds(m *topo.Mesh) func(facet int) float64 {
	var beta []float64
	read := false
	return func(facet int) float64 {
		if !read {
			read = true
			var err error
			if beta, err = topobuild.VertexBounds(m); err != nil {
				beta = nil
			}
		}
		face := m.FaceBound[m.Source[facet]]
		if beta == nil {
			return face
		}
		tri := m.Triangles[facet]
		return min(face, max(beta[tri[0]], beta[tri[1]], beta[tri[2]]))
	}
}
