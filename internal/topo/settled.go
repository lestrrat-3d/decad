package topo

import (
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Settled is what the stitch that built a held mesh proved of the part of it
// that the stitch's rounding left alone. It names the mesh by its own vertex
// and facet slices, so a copy, a placement or any rebuilt mesh has none.
//
// Exact and Facet are nil when the stitch proved nothing of that kind.
// Exact[v] reports that held vertex v is the exact point the stitch's edge
// scan read: the rounding did not move it and welded nothing into it. Facet[t]
// reports that facet t left that edge scan with its three corners, that all
// three are Exact, and that no later stage of the stitch rewrote it. The edge
// scan ended with no vertex inside any facet edge, so no Exact vertex lies
// inside an edge of a Facet facet of the held mesh read as exact points.
type Settled struct {
	vert  *r3.Vec
	tri   *[3]int
	verts int
	tris  int
	Exact []bool
	Facet []bool
	// Area holds each facet's area term, a function of its three corners, or
	// nil.
	Area []proofbound.AreaTerm
	// Keys holds the canonical key of each vertex read as an exact point, or
	// the empty string, or is nil.
	Keys []string
}

// NewSettled returns the record for the mesh verts, tris. It is nil for an
// empty mesh.
func NewSettled(verts []r3.Vec, tris [][3]int, exact, facet []bool) *Settled {
	if len(verts) == 0 || len(tris) == 0 || len(exact) != len(verts) || len(facet) != len(tris) {
		exact, facet = nil, nil
	}
	if len(verts) == 0 || len(tris) == 0 {
		return nil
	}
	return &Settled{vert: &verts[0], tri: &tris[0], verts: len(verts), tris: len(tris), Exact: exact, Facet: facet}
}

// Of returns s when verts and tris are the slices s was recorded for, and nil
// otherwise.
func (s *Settled) Of(verts []r3.Vec, tris [][3]int) *Settled {
	if s == nil || len(verts) != s.verts || len(tris) != s.tris || &verts[0] != s.vert || &tris[0] != s.tri {
		return nil
	}
	return s
}
