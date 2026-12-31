package bodywire

import (
	"context"
	"io"
	"slices"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/decad/internal/stepwire"
	"github.com/lestrrat-3d/units"
)

// ReadSTEP reads one STEP Part 21 file of the geometry decad.ReadSTEP reads into a read-only Body. An assembly is
// ErrUnsupported. WithMaxMeshBytes bounds the bytes read; the triangle options apply at Tessellate.
//
// A file that is not a decad faceted product exposes its STEP faces and edges through Faces and Edges, and a decad
// faceted solid whose faces carry labels exposes its facet groups; an unlabelled decad faceted product has none. The
// body has no source boundary bound. WithChordTolerance is [decad.ErrDegenerate], as it is for Tessellate. ctx and r
// must not be nil.
func ReadSTEP(ctx context.Context, r io.Reader, opts ...decad.MeshImportOption) (*Body, error) {
	source, err := stepwire.ReadSTEP(ctx, r, opts...)
	if err != nil {
		return nil, err
	}
	return newBody(source), nil
}

// newBody wraps received geometry and builds its face and edge handles once.
func newBody(source *stepwire.Body) *Body {
	b := &Body{source: source}
	view := source.Topology()
	if view == nil {
		return b
	}
	b.faces = make([]*Face, len(view.Faces))
	for i, f := range view.Faces {
		b.faces[i] = &Face{body: b, index: i, kind: f.Kind}
	}
	b.edges = make([]*Edge, len(view.Edges))
	for i, e := range view.Edges {
		b.edges[i] = &Edge{body: b, index: i, seam: e.Seam}
	}
	for i, f := range view.Faces {
		for _, e := range f.Edges {
			b.faces[i].edges = append(b.faces[i].edges, b.edges[e])
		}
	}
	for i, e := range view.Edges {
		for _, f := range e.Faces {
			b.edges[i].faces = append(b.edges[i].faces, b.faces[f])
		}
	}
	return b
}

// Faces returns the received faces, nil when the frame carries no face identity (a legacy sheet or an unlabelled
// faceted record). The order is deterministic and is not a selector.
//
// Every call returns a fresh slice of the same handles, so a face compares with == across calls, with
// Edge.Faces and with Tessellation.TriangleFaces.
func (b *Body) Faces() []*Face {
	if b == nil {
		return nil
	}
	return slices.Clone(b.faces)
}

// Edges returns the received edges, nil when Faces is nil.
func (b *Body) Edges() []*Edge {
	if b == nil {
		return nil
	}
	return slices.Clone(b.edges)
}

// TessellateTopology is Tessellate plus the face of every triangle and the mesh vertices along every edge. Its mesh
// equals Tessellate's at the same arguments.
//
// Its validation, limits and errors are Tessellate's. ctx must not be nil.
func (b *Body) TessellateTopology(ctx context.Context, tolerance units.Value, opts ...decad.MeshImportOption) (*Tessellation, error) {
	if b == nil {
		return nil, decad.ErrDegenerate
	}
	mesh, err := b.source.TessellateTopology(ctx, tolerance, opts...)
	if err != nil {
		return nil, err
	}
	m, err := decad.NewMeshBody(ctx, mesh.Vertices, mesh.Triangles)
	if err != nil {
		return nil, err
	}
	t := &Tessellation{body: b, mesh: m}
	if mesh.FaceOf == nil {
		return t, nil
	}
	t.triangleFaces = make([]*Face, len(mesh.FaceOf))
	for i, f := range mesh.FaceOf {
		t.triangleFaces[i] = b.faces[f]
	}
	t.edgeVertices = mesh.EdgeVertices
	return t, nil
}

// Face is a face of a received body.
type Face struct {
	body  *Body
	index int
	kind  decad.SurfaceKind
	edges []*Edge
}

// Kind reports the face's surface: KindPlane, KindCylinder, KindCone, KindSphere or KindTorus for an analytic face,
// KindFaceted for a group of received facets.
func (f *Face) Kind() decad.SurfaceKind { return f.kind }

// Area measures the received face as agent-docs/format-io-design.md "Received faces and edges" defines it: a closed form
// of its surface over the region its loops bound for an analytic face, the sum of its facets for a faceted face. The
// bound is arithmetic rounding only. It describes the received geometry, not the sender's body. It takes a context,
// unlike decad.Face.Area, because it evaluates interval trigonometry on demand.
//
// A nil context or face is [decad.ErrDegenerate] and a canceled context returns its error. A face whose loops are
// not one of the shapes the reader measures, an unresolved relative angle and a ladder whose arcs' sweeps disagree
// are [decad.ErrUnsupported]. A reading no float holds is [decad.ErrNotFinite]. A planar area at or below zero is
// [decad.ErrMalformedMesh], as is a sphere cap whose circle misses its sphere; a planar area that cannot be told from
// zero is [decad.ErrUnsupported].
func (f *Face) Area(ctx context.Context) (decad.Measurement, error) {
	if f == nil {
		return decad.Measurement{}, decad.ErrDegenerate
	}
	return f.body.source.FaceArea(ctx, f.index)
}

// Edges returns the edges the face's loops use, in loop walk order, each once.
//
// A faceted face's edges are the edges that bound its group of facets, in the order Body.Edges returns them.
func (f *Face) Edges() []*Edge {
	if f == nil {
		return nil
	}
	return slices.Clone(f.edges)
}

// Edge is an edge of a received body.
type Edge struct {
	body  *Body
	index int
	seam  bool
	faces []*Face
}

// Faces returns the faces whose loops or facets use the edge, in face order, each once: one for a seam or free edge,
// two for an ordinary edge, three or more for a non-manifold faceted edge (possible in a DCS4 sheet).
func (e *Edge) Faces() []*Face {
	if e == nil {
		return nil
	}
	return slices.Clone(e.faces)
}

// IsSeam reports an edge whose two uses lie in one face, such as a full cylinder's seam line.
func (e *Edge) IsSeam() bool { return e != nil && e.seam }

// Length measures the received edge (D1, D2): the segment between its vertex points for a line, the arc plus
// connectors for a circle, or the sum of its facet segments. The bound is arithmetic rounding only.
//
// Its errors are Face.Area's.
func (e *Edge) Length(ctx context.Context) (decad.Measurement, error) {
	if e == nil {
		return decad.Measurement{}, decad.ErrDegenerate
	}
	return e.body.source.EdgeLength(ctx, e.index)
}

// Tessellation is a received body's mesh with its face and edge maps.
type Tessellation struct {
	body          *Body
	mesh          *decad.MeshBody
	triangleFaces []*Face
	edgeVertices  [][]int
}

// Mesh returns the tessellated mesh.
func (t *Tessellation) Mesh() *decad.MeshBody { return t.mesh }

// TriangleFaces is parallel to Mesh().Triangles(); nil when the body has no faces.
func (t *Tessellation) TriangleFaces() []*Face { return slices.Clone(t.triangleFaces) }

// EdgeVertices lists Mesh().Vertices() indices along e from start to end. It is nil for an edge of another body, and
// for the seam of a sphere cap, an edge that a face walks out and back and that bounds nothing.
func (t *Tessellation) EdgeVertices(e *Edge) []int {
	if e == nil || t.edgeVertices == nil || e.body != t.body {
		return nil
	}
	return slices.Clone(t.edgeVertices[e.index])
}
