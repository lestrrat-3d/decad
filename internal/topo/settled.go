package topo

import (
	"github.com/lestrrat-3d/decad/internal/proof"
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
	// XVerts holds each vertex as an exact point, a function of its
	// coordinates; an entry with a nil X is not set. Det holds each facet's
	// exact determinant, a function of its three corners in order; DetSet
	// marks the entries that are set, and nil marks them all.
	XVerts []proof.Xpt
	Det    []proof.Dyadic
	DetSet []bool
	// same holds, per facet, the facet of the first operand of the Boolean
	// that built the mesh with the same three corners, bit for bit and in
	// order, or -1. fromVert and fromTri name that operand's slices.
	same      []int32
	fromVert  *r3.Vec
	fromTri   *[3]int
	fromVerts int
	fromTris  int
}

// SetSame records which facet of the operand mesh verts, tris each facet
// copies.
func (s *Settled) SetSame(verts []r3.Vec, tris [][3]int, same []int32) {
	if s == nil || len(same) != s.tris || len(verts) == 0 || len(tris) == 0 {
		return
	}
	s.same, s.fromVert, s.fromTri, s.fromVerts, s.fromTris = same, &verts[0], &tris[0], len(verts), len(tris)
}

// SameOf returns, per facet, the facet of verts, tris it copies or -1, when
// verts and tris are the operand slices SetSame was given, and nil otherwise.
func (s *Settled) SameOf(verts []r3.Vec, tris [][3]int) []int32 {
	if s == nil || s.same == nil || len(verts) != s.fromVerts || len(tris) != s.fromTris ||
		&verts[0] != s.fromVert || &tris[0] != s.fromTri {
		return nil
	}
	return s.same
}

// Release drops the relation to the operand, which holds the operand's
// slices alive.
func (s *Settled) Release() {
	if s != nil {
		s.same, s.fromVert, s.fromTri = nil, nil, nil
	}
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
