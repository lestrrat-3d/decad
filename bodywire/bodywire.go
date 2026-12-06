// Package bodywire exchanges read-only body geometry in a binary frame.
package bodywire

import (
	"context"
	"io"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/decad/internal/stepwire"
	"github.com/lestrrat-3d/units"
)

// Body holds received geometry. It cannot be used as a modeling operand.
type Body struct {
	source *stepwire.Body
	faces  []*Face // built once at Read; nil when the record carries no face identity
	edges  []*Edge
}

// Write sends analytic STEP geometry when available, or a bounded faceted output.
// verificationTolerance controls the sender's boundary verification, not
// receiver tessellation. Unsupported exports are refused. ctx, w and body
// must not be nil.
func Write(ctx context.Context, w io.Writer, body *decad.Body, verificationTolerance units.Value) error {
	return stepwire.Write(ctx, w, body, verificationTolerance)
}

// WriteDisplay sends a solid body's boundary-verified tessellation at chord.
// WithUnverifiedDisplay also accepts sheets and skips the mesh verification.
// Tessellation can still refuse a body. The display mesh carries a claimed
// source boundary bound and no face identity.
// ctx, w and body must not be nil.
func WriteDisplay(ctx context.Context, w io.Writer, body *decad.Body, chord units.Value, opts ...DisplayOption) error {
	var unverified bool
	for _, opt := range opts {
		unverified = unverified || opt.unverified
	}
	return stepwire.WriteDisplay(ctx, w, body, chord, unverified)
}

// DisplayOption configures WriteDisplay.
type DisplayOption struct{ unverified bool }

// WithUnverifiedDisplay skips mesh verification and marks the resulting frame.
func WithUnverifiedDisplay() DisplayOption { return DisplayOption{unverified: true} }

// IsSheet reports whether the source was a sheet body.
func (b *Body) IsSheet() bool { return b != nil && b.source.IsSheet() }

// IsDisplayMesh reports whether the frame holds a display mesh.
func (b *Body) IsDisplayMesh() bool { return b != nil && b.source.IsDisplayMesh() }

// IsUnverified reports whether the sender skipped display mesh verification.
func (b *Body) IsUnverified() bool { return b != nil && b.source.IsUnverified() }

// Read receives one frame and leaves later frames unread. ctx and r must not be nil. It walks a STEP record's faces
// and edges at once, so a surface or curve the receiver does not read is [decad.ErrUnsupported] and an unresolved
// reference [decad.ErrMalformedMesh] here rather than at Tessellate. A DCS1 record's faces and edges are kept for
// Faces and Edges, and so are the facet groups of a DCS2 record whose faces carry labels and of a DCS4 sheet record;
// Read builds a labelled DCS2 record's facet mesh at once, so the triangle ceiling can refuse it here
// ([decad.ErrMeshTooLarge]).
func Read(ctx context.Context, r io.Reader) (*Body, error) {
	source, err := stepwire.Read(ctx, r)
	if err != nil {
		return nil, err
	}
	return newBody(source), nil
}

// SourceBoundaryBound returns the sender's claimed bound for faceted output.
// It returns false for analytic records; the receiver does not prove it.
func (b *Body) SourceBoundaryBound() (units.Value, bool) {
	if b == nil {
		return units.Millimeters(0), false
	}
	return b.source.SourceBoundaryBound()
}

// Tessellate returns a mesh at the receiver's requested circular chord tolerance.
// The returned MeshBody describes its own polygons and carries no bound to the
// original body. ctx must not be nil.
//
// [decad.WithMaxMeshTriangles] and [decad.WithMaxMeshBytes] bound the mesh as
// they bound [decad.ReadSTEP]. A mesh past either is [decad.ErrMeshTooLarge],
// refused before the sampling that would exceed it. The receiver charges 48
// bytes per STEP triangle, or 24 bytes per vertex and triangle for a sheet or
// display mesh facet record. A triangle limit above the
// 5,000,000 default is clamped to it, so the options only lower the ceiling.
// [decad.WithChordTolerance] is [decad.ErrDegenerate]: tolerance is the chord. A record the
// reader finds malformed is [decad.ErrMalformedMesh].
func (b *Body) Tessellate(ctx context.Context, tolerance units.Value, opts ...decad.MeshImportOption) (*decad.MeshBody, error) {
	if b == nil {
		return nil, decad.ErrDegenerate
	}
	mesh, err := b.source.Tessellate(ctx, tolerance, opts...)
	if err != nil {
		return nil, err
	}
	return decad.NewMeshBody(ctx, mesh.Vertices, mesh.Triangles)
}
