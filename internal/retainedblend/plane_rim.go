package retainedblend

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
)

// facetKey is a facet's three corner positions as bit patterns, rotated to start at the smallest, so two facets of
// one winding compare equal exactly when their corners are bit-identical in order.
type facetKey [9]uint64

func facetKeyOf(a, b, c r3.Vec) facetKey {
	corners := [3][3]uint64{
		{math.Float64bits(a.X), math.Float64bits(a.Y), math.Float64bits(a.Z)},
		{math.Float64bits(b.X), math.Float64bits(b.Y), math.Float64bits(b.Z)},
		{math.Float64bits(c.X), math.Float64bits(c.Y), math.Float64bits(c.Z)},
	}
	first := 0
	for i := 1; i < 3; i++ {
		if lessCorner(corners[i], corners[first]) {
			first = i
		}
	}
	var key facetKey
	for k := range 3 {
		copy(key[3*k:], corners[(first+k)%3][:])
	}
	return key
}

func lessCorner(a, b [3]uint64) bool {
	for i := range a {
		if a[i] != b[i] {
			return a[i] < b[i]
		}
	}
	return false
}

// keepPlaneRims clears the PlaneRim of every group of groups that does not keep it (agent-docs/
// faceted-source-retention-design.md §3.6). A group keeps its record only when every output facet of it is a
// bit-identical copy of an input facet of the same group: an unchanged facet keeps its own true counterpart, so the
// output group's true patch is part of the input group's. A group with a moved, trimmed or split facet drops it, and
// a group the rewrite appended (a blend's own) carries none. old is the payload the rewrite read, verts and facets
// the rewritten mesh, src the group of each facet, and groups the output groups, a slice no other payload shares.
func keepPlaneRims(old facetedrecord.Payload, verts []r3.Vec, facets [][3]int, src []int, groups []facetedrecord.Group) {
	if len(old.Src) != len(old.Tris) || len(src) != len(facets) {
		facetedrecord.DropPlaneRims(groups)
		return
	}
	var input map[int]map[facetKey]struct{}
	for g := range groups {
		if groups[g].PlaneRim == nil {
			continue
		}
		if g >= len(old.Groups) {
			groups[g].PlaneRim = nil
			continue
		}
		if input == nil {
			input = map[int]map[facetKey]struct{}{}
			for i, t := range old.Tris {
				s := old.Src[i]
				if groups[s].PlaneRim == nil {
					continue
				}
				if input[s] == nil {
					input[s] = map[facetKey]struct{}{}
				}
				input[s][facetKeyOf(old.Verts[t[0]], old.Verts[t[1]], old.Verts[t[2]])] = struct{}{}
			}
		}
	}
	for i, t := range facets {
		g := src[i]
		if g >= len(groups) || groups[g].PlaneRim == nil {
			continue
		}
		if _, copied := input[g][facetKeyOf(verts[t[0]], verts[t[1]], verts[t[2]])]; !copied {
			groups[g].PlaneRim = nil
		}
	}
}

func (w *work) carrySectionWalls(out *facetedrecord.Payload) {
	old := w.fp.SectionWallRecord()
	if old == nil || len(old.Edits) < 2 || len(old.Edits) > 3 || len(w.seam) != 0 {
		return
	}
	type key struct {
		group int
		facet facetKey
	}
	keyOf := func(p facetedrecord.Payload, i int) key {
		t := p.Tris[i]
		return key{p.Src[i], facetKeyOf(p.Verts[t[0]], p.Verts[t[1]], p.Verts[t[2]])}
	}
	left, bad := make(map[key]int), make(map[int]bool)
	for i := range w.fp.Tris {
		left[keyOf(w.fp, i)]++
	}
	var edits [][2]r3.Vec
	for i, t := range out.Tris {
		k := keyOf(*out, i)
		if left[k] != 1 || w.scan.rebuilt(i) {
			bad[k.group] = true
			edits = append(edits, facetedrecord.SectionWallBox(meshbool.TriBox(out.Verts, t), out.MeshBound))
		} else {
			left[k]--
		}
	}
	for i := range w.fp.Tris {
		if k := keyOf(w.fp, i); left[k] != 0 {
			bad[k.group] = true
			edits = append(edits, facetedrecord.SectionWallBox(meshbool.TriBox(w.fp.Verts, w.fp.Tris[i]), w.fp.MeshBound))
		}
	}
	next := *old
	next.Faces = make(map[int][][3]r3.Vec)
	for g, fs := range old.Faces {
		if !bad[g] && out.Groups[g].Source != nil && w.fp.Groups[g].Source == out.Groups[g].Source {
			next.Faces[g] = fs
		}
	}
	next.Edits = append(slices.Clone(old.Edits), meshbool.NewBoxTree(edits))
	out.BindSectionWalls(next)
}
