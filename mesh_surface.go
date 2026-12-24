package decad

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/pointquery"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// MeshSurface is a triangle set read as a point set, with a displacement bound,
// for boundary-distance queries (agent-docs/mesh-surface-design.md). It stands
// for an unknown surface whose points all lie within Bound of the triangles,
// and whose triangles' points all lie within Bound of it. A triangle with area
// is its closed triangle; a zero-area triangle is the segment between its two
// farthest corners, or a point when its corners coincide. Winding and closure
// are not read, so open, closed and self-crossing meshes are accepted. It
// answers boundary distance, not region clearance: a surface inside a closed
// one reads its gap to the enclosing boundary, where MeshBody.Clearance reads zero.
//
// A MeshSurface is immutable and safe for concurrent use. It exposes no
// triangles or indices. Calling Bound or Bounds on a nil *MeshSurface panics.
type MeshSurface struct {
	_ noCopy
	s *pointquery.Surface
}

// NewMeshSurface snapshots m's vertices and triangles. Its Bound is m.Bound(),
// which holds at every verification level. A nil context or mesh is
// ErrDegenerate, more triangles than an int32 indexes is ErrUnsupported, and a
// canceled context returns its error.
//
// NewMeshSurface reads m's private node data (m.n.Vertices, m.n.Triangles,
// m.n.Bound), which only this package holds, and passes copies to pointquery.NewSurface.
func NewMeshSurface(ctx context.Context, m *Mesh) (*MeshSurface, error) {
	if ctx == nil || m == nil {
		return nil, fmt.Errorf("%w: mesh surface needs a mesh and a context", ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	surface, err := m.n.SurfaceBound(ctx)
	if err != nil {
		return nil, err
	}
	s, err := pointquery.NewSurface(ctx, append([]r3.Vec(nil), m.n.Vertices...), append([][3]int(nil), m.n.Triangles...), surface)
	if err != nil {
		return nil, err
	}
	return &MeshSurface{s: s}, nil
}

// NewMeshBodySurface snapshots m's vertices and triangles with the caller's
// displacement bound: a claim, which decad does not check, that the surface
// the caller means lies within bound of the triangles and the triangles within
// bound of it. Zero reads the triangles as the surface. bound must be a Length
// (ErrUnitKind), finite (ErrNotFinite) and not negative (ErrNegativeMagnitude).
// A nil context or mesh body is ErrDegenerate, and a canceled context returns its error.
//
// NewMeshBodySurface reads m's private vertices and triangles, which only this
// package holds, and passes copies to pointquery.NewSurface.
func NewMeshBodySurface(ctx context.Context, m *MeshBody, bound units.Value) (*MeshSurface, error) {
	if ctx == nil || m == nil {
		return nil, fmt.Errorf("%w: mesh surface needs a mesh body and a context", ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	b, err := sectionrecord.MagnitudeIn(bound, units.Length, units.Millimeter, "the bound")
	if err != nil {
		return nil, err
	}
	s, err := pointquery.NewSurface(ctx, append([]r3.Vec(nil), m.vertices...), append([][3]int(nil), m.triangles...), b)
	if err != nil {
		return nil, err
	}
	return &MeshSurface{s: s}, nil
}

// Bound returns the displacement bound, in millimetres.
func (s *MeshSurface) Bound() units.Value { return units.Millimeters(s.s.Bound()) }

// Bounds returns the box of the corners the triangles use. Its Bound is the
// displacement bound, so the surface lies within the box widened by Bound on
// every side; it is Exact when the bound is zero.
func (s *MeshSurface) Bounds() Box {
	lo, hi := s.s.Box()
	b := s.s.Bound()
	return Box{Min: lo, Max: hi, Bound: units.Millimeters(b), Exactness: measurement.ExactnessOf(b)}
}

// Transformed returns the surface moved by the rigid motion t: the image under
// the orthogonal polar factor of t's linear part, then t's translation. Every
// vertex is mapped by t.Apply. The new Bound adds rounding and t's departure
// from orthonormal (agent-docs/mesh-surface-design.md T3), so it is at least
// s.Bound(). Triangle order and box-tree shape are kept; only boxes are refit.
// Transform the original with a composed transform instead of chaining calls:
// each call adds rounding to the bound.
//
// An invalid t is ErrDegenerate, a vertex outside the float range is
// ErrNotFinite, a nil context or receiver is ErrDegenerate, and a canceled
// context returns its error.
func (s *MeshSurface) Transformed(ctx context.Context, t r3.Transform) (*MeshSurface, error) {
	if ctx == nil || s == nil {
		return nil, fmt.Errorf("%w: surface transform needs a surface and a context", ErrDegenerate)
	}
	out, err := s.s.Transformed(ctx, t)
	if err != nil {
		return nil, err
	}
	return &MeshSurface{s: out}, nil
}

// Distance returns the least distance between the two surfaces' boundaries.
// MeshDistance is the exact triangle-set distance; Distance charges both bounds.
// A and B are the lexicographically smallest exact pair attaining MeshDistance,
// A on s and B on other. s.Distance(ctx, s) is zero. A nil context, receiver,
// or other is ErrDegenerate. Work beyond the per-call pair ceiling is
// ErrUnsupported carrying the work counts. A canceled context returns its error.
func (s *MeshSurface) Distance(ctx context.Context, other *MeshSurface) (MeshSurfaceDistance, error) {
	if ctx == nil || s == nil || other == nil {
		return MeshSurfaceDistance{}, fmt.Errorf("%w: surface distance needs two surfaces and a context", ErrDegenerate)
	}
	r, err := pointquery.SurfaceDistance(ctx, s.s, other.s)
	return meshSurfaceResult(r, err)
}

// ProveFartherThan reports whether the surfaces are proven farther apart than
// distance: whether the exact distance between triangle sets exceeds distance
// plus both bounds. It decides exactly and stops at the first pair within that
// limit, so it is cheaper than Distance. False is inconclusive: it proves neither
// proximity, contact, nor interference. distance must be a Length (ErrUnitKind), finite (ErrNotFinite)
// and not negative (ErrNegativeMagnitude). Other errors follow Distance.
func (s *MeshSurface) ProveFartherThan(ctx context.Context, other *MeshSurface, distance units.Value) (bool, error) {
	if ctx == nil || s == nil || other == nil {
		return false, fmt.Errorf("%w: surface threshold needs two surfaces and a context", ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return false, err
	}
	c, err := sectionrecord.MagnitudeIn(distance, units.Length, units.Millimeter, "the distance")
	if err != nil {
		return false, err
	}
	return pointquery.SurfaceFartherThan(ctx, s.s, other.s, c)
}

// DistanceToPoint returns the distance from p to the surface. MeshDistance is
// the exact distance to the triangle set and Distance charges the bound. A is p
// and B is the nearest triangle-set point. A nonfinite p is ErrNotFinite;
// other errors follow Distance.
func (s *MeshSurface) DistanceToPoint(ctx context.Context, p r3.Vec) (MeshSurfaceDistance, error) {
	if ctx == nil || s == nil {
		return MeshSurfaceDistance{}, fmt.Errorf("%w: point distance needs a surface and a context", ErrDegenerate)
	}
	r, err := s.s.PointDistance(ctx, p)
	return meshSurfaceResult(r, err)
}

// LeastDistanceToPoints returns the least distance from any of points to the
// surface: the DistanceToPoint reading of the point that attains it, with A
// that point. Among equal distances the lexicographically smallest (A, B)
// wins. No points is ErrDegenerate, more than math.MaxInt32 points is
// ErrUnsupported, and a nonfinite point is ErrNotFinite; other errors follow Distance.
func (s *MeshSurface) LeastDistanceToPoints(ctx context.Context, points []r3.Vec) (MeshSurfaceDistance, error) {
	if ctx == nil || s == nil {
		return MeshSurfaceDistance{}, fmt.Errorf("%w: point distance needs a surface and a context", ErrDegenerate)
	}
	r, err := s.s.LeastPointDistance(ctx, points)
	return meshSurfaceResult(r, err)
}

// MeshSurfaceDistance is a boundary distance read by a MeshSurface query.
type MeshSurfaceDistance struct {
	// Distance encloses the distance between the surfaces: the triangle-set
	// distance widened by both displacement bounds (one bound for a point query)
	// and its rounding.
	Distance Measurement
	// MeshDistance is the exact distance between triangle sets, or from the point
	// to the triangle set, published as the nearest float with its rounding as the bound.
	MeshDistance Measurement
	// A and B attain MeshDistance in millimetres, rounded from exact points: A on
	// the receiver's triangles or the query point, B on the other's triangles.
	// They are triangle-set points, not surface points.
	A, B r3.Vec
	// OffSurface is how far A or B can lie from its exact point: rounding alone.
	OffSurface units.Value
}

// Lower returns Distance less its Bound, rounded down and clamped to zero.
// A gap is certified when Lower is positive. ProveFartherThan decides a threshold
// exactly and can prove a gap that Lower misses by one rounding.
func (d MeshSurfaceDistance) Lower() units.Value {
	lo := new(big.Rat).Sub(proof.FloatRat(d.Distance.Value.Base()), proof.FloatRat(d.Distance.Bound.Base()))
	return units.Millimeters(max(0, proofbound.RatFloatDown(lo)))
}

// meshSurfaceResult maps the internal reading to the root-owned public result type.
func meshSurfaceResult(r pointquery.SurfaceReading, err error) (MeshSurfaceDistance, error) {
	if err != nil {
		return MeshSurfaceDistance{}, err
	}
	return MeshSurfaceDistance{Distance: r.Distance, MeshDistance: r.MeshDistance, A: r.A, B: r.B, OffSurface: units.Millimeters(r.OffSurface)}, nil
}
