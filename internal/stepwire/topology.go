package stepwire

import (
	"context"
	"errors"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshparse"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stepbrep"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/units"
)

// FaceInfo is one received face: its surface kind and the edges its loops use, in loop walk order, each once, as
// positions in Topology.Edges.
type FaceInfo struct {
	Kind  decad.SurfaceKind
	Edges []int
}

// EdgeInfo is one received edge: the faces whose loops use it, in face order, each once, and whether both its uses
// lie in one face.
type EdgeInfo struct {
	Faces []int
	Seam  bool
}

// Topology is the received face and edge identity of a body (agent-docs/body-wire-design.md "Received topology and
// readings").
type Topology struct {
	Faces []FaceInfo
	Edges []EdgeInfo
}

// surfaceKind maps the reader's surface kinds to the public ones.
var surfaceKind = map[stepbrep.SurfaceKind]decad.SurfaceKind{
	stepbrep.SurfacePlane:    decad.KindPlane,
	stepbrep.SurfaceCylinder: decad.KindCylinder,
	stepbrep.SurfaceCone:     decad.KindCone,
	stepbrep.SurfaceSphere:   decad.KindSphere,
	stepbrep.SurfaceTorus:    decad.KindTorus,
}

// readTopology walks a parsed model's faces and edges, refusing what the reader would refuse at tessellation: an
// assembly or a surface or curve it does not read is ErrUnsupported, an unresolved reference ErrMalformedMesh and
// more faces than the triangle ceiling ErrMeshTooLarge.
func readTopology(model *stepread.Model) (stepbrep.Topology, error) {
	t, err := stepbrep.ReadTopology(model, maxTriangles)
	if err != nil {
		return stepbrep.Topology{}, wireError(err)
	}
	return t, nil
}

// wireError maps the STEP reader's errors onto decad's sentinels, as decad.ReadSTEP does: too large is
// ErrMeshTooLarge and malformed is ErrMalformedMesh.
func wireError(err error) error {
	switch {
	case errors.Is(err, stepbrep.ErrTooLarge):
		return fmt.Errorf("stepwire: %w: %s", decad.ErrMeshTooLarge, err)
	case errors.Is(err, stepbrep.ErrMalformed), errors.Is(err, stepread.ErrMalformed):
		return fmt.Errorf("stepwire: %w: %s", decad.ErrMalformedMesh, err)
	}
	return err
}

// entityTopology builds the public view of an entity topology.
func entityTopology(model *stepread.Model, t stepbrep.Topology) (*Topology, error) {
	view := &Topology{Faces: make([]FaceInfo, len(t.Faces)), Edges: make([]EdgeInfo, len(t.Edges))}
	for i, f := range t.Faces {
		edges, err := stepbrep.FaceEdges(model, t, i)
		if err != nil {
			return nil, wireError(err)
		}
		view.Faces[i] = FaceInfo{Kind: surfaceKind[f.Kind], Edges: edges}
	}
	for i, e := range t.Edges {
		view.Edges[i] = EdgeInfo{Faces: e.Faces, Seam: e.Seam}
	}
	return view, nil
}

// Topology returns the received faces and edges, or nil when the body carries no face identity: a legacy sheet
// frame or a faceted record.
func (b *Body) Topology() *Topology {
	if b == nil {
		return nil
	}
	return b.view
}

// FaceArea measures received face i (agent-docs/format-io-design.md "Received faces and edges"): a closed form of the
// received geometry whose bound is arithmetic rounding only.
func (b *Body) FaceArea(ctx context.Context, i int) (measurement.Measurement, error) {
	if ctx == nil || b == nil || b.view == nil || i < 0 || i >= len(b.view.Faces) {
		return measurement.Measurement{}, fmt.Errorf("stepwire: %w: no such face", decad.ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return measurement.Measurement{}, err
	}
	area, err := stepbrep.FaceArea(ctx, b.model, b.entities, i)
	if err != nil {
		return measurement.Measurement{}, wireError(err)
	}
	return publish(area, units.SquareMillimeter)
}

// EdgeLength measures received edge i (D1, D2): its bound is arithmetic rounding only.
func (b *Body) EdgeLength(ctx context.Context, i int) (measurement.Measurement, error) {
	if ctx == nil || b == nil || b.view == nil || i < 0 || i >= len(b.view.Edges) {
		return measurement.Measurement{}, fmt.Errorf("stepwire: %w: no such edge", decad.ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return measurement.Measurement{}, err
	}
	length, err := stepbrep.EdgeLength(ctx, b.model, b.entities, i)
	if err != nil {
		return measurement.Measurement{}, wireError(err)
	}
	return publish(length, units.Millimeter)
}

// publish rounds an exact enclosure to its nearest midpoint float, with a bound that covers both ends. A value or
// bound that no float holds is ErrNotFinite.
func publish(iv proofbound.RatInterval, unit units.Unit) (measurement.Measurement, error) {
	mid := new(big.Rat).Quo(new(big.Rat).Add(iv.Lo, iv.Hi), big.NewRat(2, 1))
	value, _ := mid.Float64()
	bound := proofbound.IntervalFloatError(iv, value)
	if proofbound.IsNonFinite(value) || proofbound.IsNonFinite(bound) {
		return measurement.Measurement{}, fmt.Errorf("stepwire: %w: the reading has no finite float", decaderr.ErrNotFinite)
	}
	return measurement.Measurement{Value: units.New(value, unit), Bound: units.New(bound, unit),
		Exactness: measurement.ExactnessOf(bound)}, nil
}

// TessellateTopology is Tessellate plus, for a body with entity topology, the face of every triangle and the mesh
// vertices along every edge. Its vertices and triangles are Tessellate's at the same arguments, and so are its
// validation, limits and errors. A body with no face identity returns the mesh with nil maps.
func (b *Body) TessellateTopology(ctx context.Context, tolerance units.Value, opts ...decad.MeshImportOption) (stepbrep.Mesh, error) {
	if b == nil || b.view == nil {
		return b.Tessellate(ctx, tolerance, opts...)
	}
	limits, chord, err := b.tessellationLimits(ctx, tolerance, opts)
	if err != nil {
		return stepbrep.Mesh{}, err
	}
	mesh, err := stepbrep.ReadWithTopology(b.model, b.entities, limits.Triangles, limits.Bytes, chord)
	if err != nil {
		return stepbrep.Mesh{}, wireError(err)
	}
	if err := ctx.Err(); err != nil {
		return stepbrep.Mesh{}, err
	}
	return mesh, nil
}

// tessellationLimits runs Tessellate's checks and returns its limits and chord.
func (b *Body) tessellationLimits(ctx context.Context, tolerance units.Value, opts []decad.MeshImportOption) (meshparse.Limits, float64, error) {
	if ctx == nil || b == nil || (b.model == nil && b.sheet == nil) {
		return meshparse.Limits{}, 0, fmt.Errorf("stepwire: %w: nil argument", decad.ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return meshparse.Limits{}, 0, err
	}
	chord, err := chordMM(tolerance)
	if err != nil {
		return meshparse.Limits{}, 0, err
	}
	if b.hasSourceBound && chord < b.sourceBound {
		return meshparse.Limits{}, 0, fmt.Errorf("stepwire: %w: tolerance below source bound", decad.ErrUnsupported)
	}
	limits, err := meshparse.OptionLimits(opts)
	if err != nil {
		return meshparse.Limits{}, 0, err
	}
	if limits.Chord != 0 {
		return meshparse.Limits{}, 0, fmt.Errorf("stepwire: %w: the chord is Tessellate's tolerance argument", decad.ErrDegenerate)
	}
	limits.Triangles = min(limits.Triangles, maxTriangles)
	return limits, chord, nil
}
