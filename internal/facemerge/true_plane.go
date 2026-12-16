package facemerge

import (
	"github.com/lestrrat-3d/decad/internal/anasurf"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// mergedTruePlane states where the true planes of every member of a merged face lie, for the tag of the donor
// (agent-docs/faceted-source-retention-design.md §3.7). The held facets lie in one plane exactly. A member that a
// zero-bound facet anchors has that plane as its true one. A member that only its tag anchors (byTag) has another true
// plane when the tag is rounded, so the merged face need not have one plane: each of the three corners then states the
// distance that reaches the planes of all members. A departure the donor states speaks of the tag alone and covers no
// other member's plane, so the corners are stated beside it.
func mergedTruePlane(in Input, byTag []bool, members, facets []int, donor facetedrecord.Group) *topo.TruePlane {
	tag, ok := donor.Surface.(surfacegeom.Plane)
	if !ok {
		return nil
	}
	var rounded []int
	exact := true
	for _, g := range members {
		group := in.Groups[g]
		if group.TruePlane.Exact() && group.TruePlane.Names(group.Surface) {
			continue
		}
		exact = false
		if byTag[g] {
			rounded = append(rounded, g)
		}
	}
	if exact && donor.TruePlane.Names(tag) {
		return donor.TruePlane
	}
	var held []topo.TrueCorner
	for _, t := range facets {
		for _, v := range in.Tris[t] {
			held = append(held, topo.TrueCorner{At: in.Verts[v]})
		}
	}
	corners, ok := facetedrecord.CornersApart(held)
	if !ok {
		return topo.NoTruePlane(tag)
	}
	for _, g := range rounded {
		plane, ok := memberPlane(in, g)
		if !ok {
			return topo.NoTruePlane(tag)
		}
		for k := range corners {
			off, ok := plane.Off(corners[k].At)
			if !ok || proofbound.IsNonFinite(off) {
				return topo.NoTruePlane(tag)
			}
			corners[k].Bound = max(corners[k].Bound, off)
		}
	}
	return facetedrecord.CornersTruePlane(tag, corners[:])
}

// memberPlane encloses the true plane of group g, from the TruePlane it carries and otherwise from its own vertices and
// their bounds.
func memberPlane(in Input, g int) (anasurf.Enclosed, bool) {
	group := in.Groups[g]
	tag, ok := group.Surface.(surfacegeom.Plane)
	if !ok {
		return anasurf.Enclosed{}, false
	}
	corners, noted := group.TruePlane.Corners()
	if !noted || !group.TruePlane.Names(tag) {
		var own []topo.TrueCorner
		for t, tri := range in.Tris {
			if in.Src[t] != g {
				continue
			}
			for _, v := range tri {
				own = append(own, topo.TrueCorner{At: in.Verts[v], Bound: in.VertexBound[v]})
			}
		}
		if corners, ok = facetedrecord.CornersApart(own); !ok {
			return anasurf.Enclosed{}, false
		}
	}
	side, err := anasurf.PlaneOf(tag, false)
	if err != nil {
		return anasurf.Enclosed{}, false
	}
	plane, err := anasurf.Through(corners, side.N)
	return plane, err == nil
}
