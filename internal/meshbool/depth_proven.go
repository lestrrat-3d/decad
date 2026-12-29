package meshbool

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/proof"
)

// depthSample names one point facetSamplePoints returns for a facet of a
// mesh: a vertex, the midpoint of an edge or the centroid of a facet. Each
// name stands for one exact point while the mesh's Tris and Xverts stay
// unchanged, whichever facet the point is reached from.
type depthSample struct {
	kind depthSampleKind
	// i and j are the vertex index, the edge's two vertex indices with i <= j,
	// or the facet index. j is zero for a vertex and a facet.
	i, j int
}

type depthSampleKind uint8

const (
	depthSampleVertex depthSampleKind = iota
	depthSampleEdge
	depthSampleFacet
)

// facetSampleAt names entry k of facetSamplePoints for facet fi with corners
// tri: three corners, then the midpoints of edges 01, 12 and 20, then the
// centroid.
func facetSampleAt(tri [3]int, fi, k int) depthSample {
	switch {
	case k < 3:
		return depthSample{kind: depthSampleVertex, i: tri[k]}
	case k < 6:
		u, v := tri[k-3], tri[(k-2)%3]
		return depthSample{kind: depthSampleEdge, i: min(u, v), j: max(u, v)}
	default:
		return depthSample{kind: depthSampleFacet, i: fi}
	}
}

// provenDepths holds what depth searches of one mesh's sample points against
// one other mesh have settled: the largest bound at which depthBeyond answered
// "deeper", and the exact parity of a point that reached it. depthBeyond
// answers !(D <= b) with D fixed by the point and the other mesh, so an answer
// at one bound holds at every bound no larger, and parity depends on those two
// alone (agent-docs/evaluator-design.md §9, "A depth proven once is not
// scanned for again"). It is valid only while both meshes stay unchanged and
// belongs to one goroutine. The zero value is empty and makes its map on the
// first add. A nil *provenDepths holds nothing and takes nothing.
type provenDepths struct {
	points map[depthSample]provenPoint
}

// provenPoint is the record of one sample point.
type provenPoint struct {
	bound  float64
	parity sampleParity
}

// sampleParity is what strictlyInside answered for a sample point.
type sampleParity uint8

const (
	parityUnknown sampleParity = iota
	parityInside
	// parityNoWitness is every other answer: outside, on the boundary, or a
	// ray that no axis could decide.
	parityNoWitness
)

// beyond reports whether the point at is already proven deeper than b. It is
// false for a NaN b.
func (d *provenDepths) beyond(at depthSample, b float64) bool {
	if d == nil {
		return false
	}
	proven, ok := d.points[at]
	return ok && b <= proven.bound
}

// add records that depthBeyond answered "deeper" for the point at and the
// bound b. A NaN b, which every depth exceeds by definition, proves nothing.
func (d *provenDepths) add(at depthSample, b float64) {
	if d == nil || math.IsNaN(b) {
		return
	}
	proven, ok := d.points[at]
	if ok && b <= proven.bound {
		return
	}
	if d.points == nil {
		d.points = make(map[depthSample]provenPoint)
	}
	proven.bound = b
	d.points[at] = proven
}

// strictlyInside is strictlyInside for the point p named at, against the
// record's other mesh. It asks the predicate only where the record holds no
// parity, and keeps the answer only for a point the record already holds. A
// kept answer still polls ctx, and a canceled call keeps nothing.
func (d *provenDepths) strictlyInside(ctx context.Context, at depthSample, p proof.Xpt, other *BoolMesh) (bool, error) {
	if d == nil {
		return strictlyInside(ctx, p, other)
	}
	proven, ok := d.points[at]
	if proven.parity != parityUnknown {
		if err := ctx.Err(); err != nil {
			return false, err
		}
		return proven.parity == parityInside, nil
	}
	inside, err := strictlyInside(ctx, p, other)
	if err != nil || !ok {
		return inside, err
	}
	proven.parity = parityNoWitness
	if inside {
		proven.parity = parityInside
	}
	d.points[at] = proven
	return inside, nil
}
