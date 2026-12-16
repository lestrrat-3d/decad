package meshbool

import "math"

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

// provenDepths holds, for sample points of one mesh, the largest bound at
// which depthBeyond answered "deeper" against one other mesh. depthBeyond
// answers !(D <= b) with D fixed by the point and the other mesh, so an
// answer at one bound holds at every bound no larger
// (agent-docs/evaluator-design.md §9, "A depth proven once is not scanned
// for again"). It is valid only while both meshes stay unchanged and belongs
// to one goroutine. The zero value is empty and makes its map on the first
// add. A nil *provenDepths holds nothing and takes nothing.
type provenDepths struct {
	bounds map[depthSample]float64
}

// beyond reports whether the point at is already proven deeper than b. It is
// false for a NaN b.
func (d *provenDepths) beyond(at depthSample, b float64) bool {
	if d == nil {
		return false
	}
	proven, ok := d.bounds[at]
	return ok && b <= proven
}

// add records that depthBeyond answered "deeper" for the point at and the
// bound b. A NaN b, which every depth exceeds by definition, proves nothing.
func (d *provenDepths) add(at depthSample, b float64) {
	if d == nil || math.IsNaN(b) {
		return
	}
	if proven, ok := d.bounds[at]; ok && b <= proven {
		return
	}
	if d.bounds == nil {
		d.bounds = make(map[depthSample]float64)
	}
	d.bounds[at] = b
}
