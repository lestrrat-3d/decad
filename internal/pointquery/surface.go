package pointquery

import (
	"context"
	"fmt"
	"math"
	"slices"
	"sync"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Surface is an immutable triangle-set snapshot with a displacement bound.
type Surface struct {
	verts     []r3.Vec
	exact     *exactVertices
	tris      [][3]int
	simplices []simplex
	tree      boxTree
	bound     float64
	lo, hi    r3.Vec
	smallest  r3.Vec
	// allUsed reports that every vertex belongs to some triangle, so the box
	// and smallest vertex can come from the vertices alone.
	allUsed bool
}

// exactVertices converts a surface's float vertices to dyadics once. A
// transformed surface converts on first use, so one that only answers
// threshold queries never pays for them.
type exactVertices struct {
	once  sync.Once
	verts []r3.Vec
	dy    []proof.DyV3
}

func newExactVertices(verts []r3.Vec) *exactVertices { return &exactVertices{verts: verts} }

// get returns the dyadic vertices, safe for concurrent use.
func (e *exactVertices) get() []proof.DyV3 {
	e.once.Do(func() {
		e.dy = make([]proof.DyV3, len(e.verts))
		for i, v := range e.verts {
			e.dy[i] = proof.DyVec(v)
		}
	})
	return e.dy
}

// SurfaceReading holds the measurements and witnesses of one surface query.
type SurfaceReading struct {
	Distance     measurement.Measurement
	MeshDistance measurement.Measurement
	A, B         r3.Vec
	OffSurface   float64
}

// NewSurface takes ownership of validated input slices and prepares the triangle boxes.
func NewSurface(ctx context.Context, verts []r3.Vec, tris [][3]int, bound float64) (*Surface, error) {
	if ctx == nil {
		return nil, fmt.Errorf("%w: nil context", decaderr.ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if len(tris) == 0 {
		return nil, fmt.Errorf("%w: surface has no triangles", decaderr.ErrDegenerate)
	}
	if !distanceIndexFits(len(tris)) {
		return nil, fmt.Errorf("%w: too many triangles", decaderr.ErrUnsupported)
	}
	if math.IsNaN(bound) || math.IsInf(bound, 0) || bound < 0 {
		return nil, fmt.Errorf("%w: invalid surface bound", decaderr.ErrDegenerate)
	}
	for i, v := range verts {
		if i%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if !proofbound.FiniteVec(v) {
			return nil, fmt.Errorf("%w: nonfinite surface vertex", decaderr.ErrNotFinite)
		}
	}
	// A constructed surface converts its vertices now, so its point queries
	// never read the float slice again.
	exact := newExactVertices(verts)
	exact.get()
	s := &Surface{verts: verts, exact: exact, tris: tris, bound: bound, simplices: make([]simplex, len(tris))}
	used := make([]bool, len(verts))
	first := true
	for i, tri := range tris {
		if i%4096 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if err := checkTriangleIndices(tri, len(verts)); err != nil {
			return nil, err
		}
		for _, idx := range tri {
			if idx > math.MaxInt32 {
				return nil, fmt.Errorf("%w: surface vertex index exceeds int32", decaderr.ErrUnsupported)
			}
			used[idx] = true
			v := verts[idx]
			if first {
				s.lo, s.hi, s.smallest = v, v, v
				first = false
			}
			s.lo = r3.Vec{X: min(s.lo.X, v.X), Y: min(s.lo.Y, v.Y), Z: min(s.lo.Z, v.Z)}
			s.hi = r3.Vec{X: max(s.hi.X, v.X), Y: max(s.hi.Y, v.Y), Z: max(s.hi.Z, v.Z)}
			if v.X < s.smallest.X || (v.X == s.smallest.X && (v.Y < s.smallest.Y || (v.Y == s.smallest.Y && v.Z < s.smallest.Z))) {
				s.smallest = v
			}
		}
		s.simplices[i] = classify(verts, tri)
	}
	s.allUsed = !slices.Contains(used, false)
	s.tree = buildBoxTree(verts, tris)
	return s, nil
}

// Bound returns the caller's displacement bound in millimetres.
func (s *Surface) Bound() float64 { return s.bound }

// Box returns the box of vertices used by triangles.
func (s *Surface) Box() (lo, hi r3.Vec) { return s.lo, s.hi }
