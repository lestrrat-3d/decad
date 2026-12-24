package topo

import (
	"github.com/lestrrat-3d/decad/internal/denotation"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Vertex is the data of the root Vertex handle, which holds one by
// value.
// VertexNote is the part of a vertex most meshes leave out.
type VertexNote struct {
	// Level is the LEVEL half of the shared-denotation certificate
	// (internal/denotation): non-zero only for a vertex a builder stamped at one
	// denoted sweep level, and zero ("no certificate") for every vertex no
	// builder in this package mints one for.
	Level denotation.LevelToken
	// Wide is the WideBound of the vertex's body, nil on a proven one.
	Wide *WideBound
}

// LevelNote is the note of a vertex stamped at level, nil for the zero token.
func LevelNote(level denotation.LevelToken) *VertexNote {
	if level == (denotation.LevelToken{}) {
		return nil
	}
	return &VertexNote{Level: level}
}

type Vertex struct {
	// Position is the vertex position in millimetres.
	Position r3.Vec
	// Bound is the proven displacement of Position.
	Bound units.Value
	// Note holds what few vertices carry, nil on the rest: read LevelToken and
	// WideBound.
	Note *VertexNote
	// Denot is the CURVE half of the shared-denotation certificate
	// (internal/denotation): non-zero only for a vertex a builder minted one for —
	// today a straight prism's rim corner (internal/prismrecord/build.go) and a revolve's
	// own internal junction vertex (internal/revolveplan/build.go; a partial revolve's
	// own SEAM — its boundary copy at phi0/phi1 — mints none) — and
	// propagated unchanged,
	// composing xform, by every copier that reproduces the same point
	// (stitchrecord's rebuildTopology, stitchrecord's
	// copyFaceUnder, patchchain's copyFacesUnder). Zero ("no
	// certificate") for every vertex no builder or copier stamps.
	Denot *denotation.CurveToken
	// Owner is the root Vertex handle that holds this node by value. Root
	// sets it when the handle is born and maps a node back to its handle
	// through it; nothing else writes it.
	Owner any
}

// LevelToken is the level certificate, the zero token where none is stamped.
func (v *Vertex) LevelToken() denotation.LevelToken {
	if v.Note == nil {
		return denotation.LevelToken{}
	}
	return v.Note.Level
}

// WideBound is the WideBound of v's body, nil on a proven one.
func (v *Vertex) WideBound() *WideBound {
	if v.Note == nil {
		return nil
	}
	return v.Note.Wide
}

// CurveToken is the curve certificate, the zero token where none is stamped.
func (v *Vertex) CurveToken() denotation.CurveToken {
	if v.Denot == nil {
		return denotation.CurveToken{}
	}
	return *v.Denot
}
