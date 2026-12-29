package topo

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"
)

// FlatRecord is PlanarRecord for a held mesh, with its chords and reaches by source group
// (agent-docs/faceted-vertex-bounds-design.md §3.8). Of digests the vertices and their bounds, so a later change of
// either drops the record.
type FlatRecord struct {
	Own    []float64
	Chords map[int][][2]r3.Vec
	Reach  map[int]float64
	Of     uint64
}

// Holds reports whether r was stated for a mesh of n facets on verts with the bounds bound.
func (r *FlatRecord) Holds(n int, verts []r3.Vec, bound []float64) bool {
	return r != nil && len(r.Own) == n && r.Of == VertexDigest(verts, bound)
}

// SetFlatRecord states rec, if any, by face as m's planar record, facet t lying on source group group[t]. Each face holds
// facets of one group. It states none where m is not the mesh rec was stated for, or where a group with a finite figure
// has no reach.
func (m *Mesh) SetFlatRecord(rec *FlatRecord, group []int) {
	if !rec.Holds(len(m.Triangles), m.Vertices, m.VertexBound) || len(group) != len(m.Source) {
		return
	}
	out := &PlanarRecord{Own: rec.Own, Chords: map[*Face][][2]r3.Vec{}, Reach: map[*Face]float64{}}
	var last *Face
	for t, f := range m.Source {
		if f == last || math.IsInf(rec.Own[t], 1) {
			continue
		}
		last = f
		reach, ok := rec.Reach[group[t]]
		if !ok {
			return
		}
		out.Chords[f], out.Reach[f] = rec.Chords[group[t]], reach
	}
	m.SetPlanarRecord(out)
	m.flat = true
}

// Regroup moves r from the source groups from to the groups to, facet by facet. A new group takes the chords and the
// largest reach of every group it holds facets of.
func (r *FlatRecord) Regroup(from, to []int) {
	if r == nil {
		return
	}
	seen := map[[2]int]struct{}{}
	for t, g := range to {
		p := [2]int{from[t], g}
		reach, ok := r.Reach[p[0]]
		if _, done := seen[p]; done || p[0] == g || !ok {
			continue
		}
		seen[p] = struct{}{}
		r.Chords[g] = slices.Concat(r.Chords[g], r.Chords[p[0]]) // the lists are shared
		r.Reach[g] = max(r.Reach[g], reach)
	}
}

// VertexDigest is FNV-1a over the words of the vertices and their bounds.
func VertexDigest(verts []r3.Vec, bound []float64) uint64 {
	h := uint64(14695981039346656037)
	mix := func(v float64) { h = (h ^ math.Float64bits(v)) * 1099511628211 }
	for _, v := range verts {
		mix(v.X)
		mix(v.Y)
		mix(v.Z)
	}
	for _, b := range bound {
		mix(b)
	}
	return h
}
