package facemerge

import (
	"github.com/lestrrat-3d/decad/internal/capplane"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// mergedTruePlane states the one true plane of a merged face for the tag of the donor, and topo.NoTruePlane when the members
// are not proven to share one (agent-docs/faceted-source-retention-design.md §3.7). Equal floats prove nothing: a move that
// is too small for them leaves every tag, corner and bound as it was. Three things do. Either every member's true plane is
// the plane the held facets lie in (onHeldPlane), or the members hand on one and the same statement, or their cap records
// denote one plane in exact arithmetic.
func mergedTruePlane(in Input, byTag []bool, members, facets []int, donor int) *topo.TruePlane {
	tag, ok := in.Groups[donor].Surface.(surfacegeom.Plane)
	if !ok {
		return nil
	}
	rounded := make(map[int]struct{})
	for _, t := range facets {
		for _, v := range in.Tris[t] {
			if in.VertexBound[v] != 0 {
				rounded[in.Src[t]] = struct{}{}
			}
		}
	}
	onHeld, handedOn, recorded := true, true, true
	for _, g := range members {
		_, some := rounded[g]
		onHeld = onHeld && onHeldPlane(in.Groups[g], byTag[g], !some)
		handedOn = handedOn && sameStatement(in.Groups[donor], in.Groups[g])
	}
	switch {
	case onHeld:
		return heldPlane(in, facets, tag, in.Groups[donor].TruePlane)
	case handedOn:
		return in.Groups[donor].TruePlane
	}
	for _, g := range members {
		recorded = recorded && sameCapPlane(in.Groups[donor], in.Groups[g])
	}
	if recorded && in.Groups[donor].TruePlane.Names(tag) {
		return in.Groups[donor].TruePlane
	}
	return topo.NoTruePlane(tag)
}

// onHeldPlane reports whether the true plane of a member is the plane its held facets lie in. allExact says that every
// corner of its merged facets is exact, and each facet then shows the plane for itself. A member with a plane tag has one
// true plane, so one facet with three exact corners shows it. A member that only its tag anchors has every vertex in the
// plane of that tag exactly, so a tag that is the true plane shows it too. One facet does not speak for all of a member
// without a tag, which may be joined from several faces, nor for one that was merged without proof.
func onHeldPlane(g facetedrecord.Group, byTag, allExact bool) bool {
	switch {
	case g.TruePlane.Unproven():
		return false
	case allExact:
		return true
	case !g.Retained || !isPlane(g):
		return false
	}
	return !byTag || g.TruePlane.Exact() && g.TruePlane.Names(g.Surface)
}

// sameStatement reports whether a and b carry the very same TruePlane for their tags. It is written once for one operand face
// and handed on by what keeps the face in place, and every move writes a new one. So one record means one face, and one plane.
func sameStatement(a, b facetedrecord.Group) bool {
	return a.TruePlane != nil && a.TruePlane == b.TruePlane && a.TruePlane.Names(a.Surface) && b.TruePlane.Names(b.Surface)
}

// sameCapPlane reports whether the cap records of a and b denote one plane, decided in exact arithmetic.
func sameCapPlane(a, b facetedrecord.Group) bool {
	p, okP := capPlane(a)
	q, okQ := capPlane(b)
	return okP && okQ && p.Same(q)
}

// capPlane reads the plane the cap record of g denotes. The record of a member that was merged without proof speaks for one of
// its parts only.
func capPlane(g facetedrecord.Group) (capplane.Plane, bool) {
	if g.CapRecord == nil || g.TruePlane.Unproven() {
		return capplane.Plane{}, false
	}
	return capplane.OfFace(&topo.Face{CapRecord: g.CapRecord, AxialDelta: g.AxialDelta, HasAxialDelta: g.HasAxialDelta})
}

// heldPlane states the plane the held facets lie in as the true one: the tag when it is that plane, and otherwise three held
// corners with bound 0.
func heldPlane(in Input, facets []int, tag surfacegeom.Plane, stated *topo.TruePlane) *topo.TruePlane {
	if stated.Exact() && stated.Names(tag) {
		return stated
	}
	var held []topo.TrueCorner
	for _, t := range facets {
		for _, v := range in.Tris[t] {
			held = append(held, topo.TrueCorner{At: in.Verts[v]})
		}
	}
	if p := facetedrecord.CornersTruePlane(tag, held); p != nil {
		return p
	}
	return topo.NoTruePlane(tag)
}
