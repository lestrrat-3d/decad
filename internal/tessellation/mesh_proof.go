package tessellation

import (
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// StoreMax folds per-vertex store displacements and refuses a sample whose
// recorded point has no finite enclosure.
func StoreMax(store []float64) (float64, error) {
	worst := 0.0
	for _, d := range store {
		if proofbound.IsNonFinite(d) {
			return 0, fmt.Errorf(`%w: a chorded boundary sample states no enclosure of the point its own record denotes, so this mesh can publish no displacement bound for the faces that meet it`, decaderr.ErrUnsupported)
		}
		worst = math.Max(worst, d)
	}
	return worst, nil
}

// FaceBounds composes each source face's trim, store, section and axial
// displacements over the facets that name it.
func FaceBounds[F comparable](triangles [][3]int, source []F, trim, axial map[F]float64,
	store []float64, section float64) (map[F]float64, error) {
	faceStore := map[F]float64{}
	for i, f := range source {
		for _, v := range triangles[i] {
			faceStore[f] = math.Max(faceStore[f], store[v])
		}
	}
	bounds := make(map[F]float64, len(faceStore))
	for f, s := range faceStore {
		bound := proofbound.UpRound(trim[f] + s + section + axial[f])
		if proofbound.IsNonFinite(bound) {
			return nil, fmt.Errorf(`%w: a face's composed displacement is not finite, so this mesh can state no bound for it`, decaderr.ErrUnsupported)
		}
		bounds[f] = bound
	}
	return bounds, nil
}

// StoreAreaAllow sums the coordinate-movement area allowance per facet.
func StoreAreaAllow(vertices []r3.Vec, triangles [][3]int, store []float64) float64 {
	total := 0.0
	for _, tri := range triangles {
		d := math.Max(store[tri[0]], math.Max(store[tri[1]], store[tri[2]]))
		if d <= 0 {
			continue
		}
		a, b, c := vertices[tri[0]], vertices[tri[1]], vertices[tri[2]]
		total = proofbound.AbsSumUpper(total, proofbound.PerturbedTriangleAreaAllow(a, b, c, d))
	}
	return total
}

// UndoCostlySwaps puts back the facets undo holds, by index, unless the swapped mesh keeps all that its area and
// occupied-volume allowances sum over the facets, each read as those allowances read it, no larger than before.
func UndoCostlySwaps[F comparable](vertices []r3.Vec, triangles [][3]int, source []F, store []float64, undo map[int][3]int) {
	if len(undo) == 0 {
		return
	}
	plain := slices.Clone(triangles)
	for i, tri := range undo {
		plain[i] = tri
	}
	storeMax := slices.Max(store)
	grows := StoreAreaAllow(vertices, triangles, store) > StoreAreaAllow(vertices, plain, store) ||
		proofbound.PerturbedAreaUpper(vertices, triangles, storeMax) > proofbound.PerturbedAreaUpper(vertices, plain, storeMax)
	was := FaceAreaUpper(vertices, plain, source, store)
	for face, area := range FaceAreaUpper(vertices, triangles, source, store) {
		grows = grows || area > was[face]
	}
	if grows {
		copy(triangles, plain)
	}
}

// FaceAreaUpper bounds each source face's true patch area using its held
// facets and their per-vertex store displacements. Each facet's float area is
// padded by its own evaluation charge, proofbound.FacetAreaTermSlop, so a
// sliver whose cross product cancels below its exact area still counts in full.
func FaceAreaUpper[F comparable](vertices []r3.Vec, triangles [][3]int, source []F,
	store []float64) map[F]float64 {
	out := map[F]float64{}
	for i, f := range source {
		tri := triangles[i]
		a, b, c := vertices[tri[0]], vertices[tri[1]], vertices[tri[2]]
		d := math.Max(store[tri[0]], math.Max(store[tri[1]], store[tri[2]]))
		held := b.Sub(a).Cross(c.Sub(a)).Len() / 2
		out[f] = proofbound.AbsSumUpper(out[f], held, proofbound.FacetAreaTermSlop(a, b, c),
			proofbound.PerturbedTriangleAreaAllow(a, b, c, d))
	}
	return out
}

// BrepPlanarDisplacement bounds the area moved by one planar BRep face's
// recorded section displacement over its walks.
func BrepPlanarDisplacement(delta float64, walks [][]survey2d.SegmentWalk) float64 {
	if delta == 0 {
		return 0
	}
	count := 0
	perimeter := 0.0
	for _, loop := range walks {
		for _, w := range loop {
			perimeter = proofbound.AbsSumUpper(perimeter, w.Length, w.LengthBound)
			count++
		}
	}
	return proofbound.SectionDisplacementArea(delta, count, perimeter)
}

// SymDiff sums an analytic payload's occupied-volume terms and refuses a
// non-finite proof.
func SymDiff(terms []float64) (float64, error) {
	total := proofbound.AbsSumUpper(terms...)
	if proofbound.IsNonFinite(total) {
		return 0, fmt.Errorf(`%w: this mesh states no finite bound on the volume it and the body it stands for differ by, so no boolean may consume it`, decaderr.ErrUnsupported)
	}
	return total, nil
}

// PatchEdgeSense reports the direction in which the facets named by tris
// traverse the edge a-b: 1 when a facet runs a to b, -1 when it runs b to a,
// and 0 when none of them uses the edge. The first facet that uses the edge
// decides.
func PatchEdgeSense(triangles [][3]int, tris []int, a, b int) int {
	for _, ti := range tris {
		tri := triangles[ti]
		for j := range 3 {
			start, end := tri[j], tri[(j+1)%3]
			if start == a && end == b {
				return 1
			}
			if start == b && end == a {
				return -1
			}
		}
	}
	return 0
}

// OnPlane reports whether f's surface is a plane.
func OnPlane(f *topo.Face) bool {
	_, ok := f.Surface.(surfacegeom.Plane)
	return ok
}

// PlanarFacetRecord builds a mesh's topo.PlanarRecord. A chord of a planar
// face is an edge it shares with a facet of a curved face; the region between
// a chord and its arc lies within the face's trim term of the chord, padded
// here past rounding. A facet of a planar face lies, away from that region,
// within its own corners' store plus the section and axial terms.
func PlanarFacetRecord(vertices []r3.Vec, triangles [][3]int, source []*topo.Face,
	planar func(*topo.Face) bool, trim, axial map[*topo.Face]float64, store []float64, section float64) *topo.PlanarRecord {
	rec := &topo.PlanarRecord{Own: make([]float64, len(triangles)), Chords: map[*topo.Face][][2]r3.Vec{}, Reach: map[*topo.Face]float64{}}
	// Edge k of facet t is slot 3t+k in the list of its start vertex a: head[a]
	// is one past the newest slot, next[slot] is the one before it, and zero ends
	// a list. A planar facet's edge is listed only where it repeats a listed one,
	// so the first match for an edge is the last facet that has it.
	head := make([]int, max(len(vertices), len(store)))
	next := make([]int, 3*len(triangles))
	last := func(a, b int) int {
		if a < 0 || a >= len(head) {
			return -1
		}
		for s := head[a]; s != 0; s = next[s-1] {
			// s-1 is 3t+k, so the edge ends at corner s%3 of facet t.
			if triangles[(s-1)/3][s%3] == b {
				return (s - 1) / 3
			}
		}
		return -1
	}
	for t, tri := range triangles {
		flat := planar(source[t])
		for k, a := range tri {
			if a < 0 || a >= len(head) || flat && last(a, tri[(k+1)%3]) < 0 {
				continue
			}
			next[3*t+k], head[a] = head[a], 3*t+k+1
		}
	}
	for t, tri := range triangles {
		f := source[t]
		if !planar(f) {
			rec.Own[t] = math.Inf(1)
			continue
		}
		rec.Own[t] = proofbound.AbsSumUpper(max(store[tri[0]], store[tri[1]], store[tri[2]]), section, axial[f])
		rec.Reach[f] = proofbound.AbsSumUpper(proofbound.ProductUpper(trim[f], 1+1e-6), 1e-9)
		if trim[f] == 0 {
			continue // no trim of f is curved: the wall beyond a shared edge runs straight along it
		}
		for k := range 3 {
			a, b := tri[k], tri[(k+1)%3]
			if o := last(b, a); o >= 0 && !planar(source[o]) {
				rec.Chords[f] = append(rec.Chords[f], [2]r3.Vec{vertices[a], vertices[b]})
			}
		}
	}
	return rec
}
