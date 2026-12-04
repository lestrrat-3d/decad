package orthoshell

import (
	"math"
	"slices"
	"sort"

	"github.com/lestrrat-3d/decad/internal/pair/box"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// MaxSourceBoxes bounds the number of plane levels in a source grid.
const MaxSourceBoxes = 6

// SourceBoundary is the held image of a grid on exact source planes. Bound
// bounds the displacement of the whole boundary. ReachUsed records a level
// held outside its two enclosing floats. A Union also records the supporting
// source box faces for each triangle.
type SourceBoundary struct {
	Part
	Bound      float64
	ReachUsed  bool
	FacetFaces [][]BoxFace
}

// BoxFace identifies one signed axis face of an operand.
type BoxFace struct {
	Operand, Axis, Side int
}

// CutSourceBoxes subtracts the cutters from stock on their exact source planes.
// The last cutter must remove material left by the earlier cutters. A level
// outside its enclosing floats requires the boundary displacement to fit reach.
func CutSourceBoxes(stock box.AxisBox, cutters []box.AxisBox, reach float64) (SourceBoundary, bool) {
	if len(cutters) >= MaxSourceBoxes {
		return SourceBoundary{}, false
	}
	return combineSourceBoxes(append([]box.AxisBox{stock}, cutters...), Cut, reach)
}

// UnionSourceBoxes joins exact boxes on their source planes.
func UnionSourceBoxes(boxes []box.AxisBox, reach float64) (SourceBoundary, bool) {
	return combineSourceBoxes(boxes, Union, reach)
}

func combineSourceBoxes(boxes []box.AxisBox, op Op, reach float64) (SourceBoundary, bool) {
	if len(boxes) < 2 || len(boxes) > MaxSourceBoxes {
		return SourceBoundary{}, false
	}
	var axes [3][]proof.Dyadic
	var ranks grid
	for axis := range axes {
		for _, b := range boxes {
			axes[axis] = append(axes[axis], b.Lo[axis], b.Hi[axis])
		}
		slices.SortFunc(axes[axis], proof.DyCmp)
		axes[axis] = slices.CompactFunc(axes[axis], func(a, b proof.Dyadic) bool { return proof.DyCmp(a, b) == 0 })
		for i := range axes[axis] {
			ranks.c[axis] = append(ranks.c[axis], float64(i))
		}
	}
	bounds := make([][3][2]int, len(boxes))
	for i, b := range boxes {
		for axis, levels := range axes {
			find := func(x proof.Dyadic) int {
				return sort.Search(len(levels), func(j int) bool { return proof.DyCmp(levels[j], x) >= 0 })
			}
			bounds[i][axis] = [2]int{find(b.Lo[axis]), find(b.Hi[axis])}
		}
	}
	dims := ranks.dims()
	cells := make([]bool, dims[0]*dims[1]*dims[2])
	removed, kept := false, false
	for z := range dims[2] {
		for y := range dims[1] {
			for x := range dims[0] {
				cell := [3]int{x, y, z}
				index := (z*dims[1]+y)*dims[0] + x
				if op == Union {
					cells[index] = slices.ContainsFunc(bounds, func(b [3][2]int) bool { return containsCell(b, cell) })
					kept = kept || cells[index]
					continue
				}
				if !containsCell(bounds[0], cell) || slices.ContainsFunc(bounds[1:len(bounds)-1], func(b [3][2]int) bool {
					return containsCell(b, cell)
				}) {
					continue
				}
				if containsCell(bounds[len(bounds)-1], cell) {
					removed = true
					continue
				}
				cells[index] = true
				kept = true
			}
		}
	}
	if !kept || op == Cut && !removed {
		return SourceBoundary{}, false
	}
	verts, tris, err := boundary(ranks, dims, cells)
	if err != nil {
		return SourceBoundary{}, false
	}
	var held [3][]float64
	var displacement [3]proof.Dyadic
	reachUsed := false
	for axis, levels := range axes {
		held[axis] = make([]float64, len(levels))
		for i, level := range levels {
			value, _ := level.Float64()
			if i > 0 {
				interior := math.Nextafter(held[axis][i-1], math.Inf(1))
				value = max(value, math.Nextafter(interior, math.Inf(1)))
			}
			if math.IsInf(value, 0) {
				return SourceBoundary{}, false
			}
			reachUsed = reachUsed || value > proof.DyFloatUp(level)
			delta := proof.DyAbs(proof.DySubScalar(proof.DyOfFinite(value), level))
			displacement[axis] = proof.DyMax(displacement[axis], delta)
			held[axis][i] = value
		}
	}
	bound := proof.DyL1Upper(displacement[:]...)
	if math.IsInf(bound, 0) || (reachUsed && bound > reach) {
		return SourceBoundary{}, false
	}
	var facetFaces [][]BoxFace
	if op == Union {
		facetFaces = sourceBoxFaces(verts, tris, bounds)
	}
	// Each cell's coordinate map is affine and strictly increasing along
	// every axis. A held fan vertex placed inside its quad corresponds to
	// the inverse image of that point, even if interpolation rounded.
	for i, vert := range verts {
		var coord [3]float64
		for axis, rank := range [3]float64{vert.X, vert.Y, vert.Z} {
			index := int(rank)
			lo := held[axis][index]
			coord[axis] = lo
			if rank != float64(index) {
				hi := held[axis][index+1]
				value := lo + (rank-float64(index))*(hi-lo)
				coord[axis] = min(max(value, math.Nextafter(lo, hi)), math.Nextafter(hi, lo))
			}
		}
		verts[i] = r3.NewVec(coord[0], coord[1], coord[2])
	}
	part := Part{Verts: verts, Tris: tris}
	return SourceBoundary{Part: part, Bound: bound, ReachUsed: reachUsed, FacetFaces: facetFaces}, true
}

// sourceBoxFaces reads each boundary tile on the integer rank grid before
// coordinate publication. A contributing box ends at that plane and covers
// the tile's two in-plane cell intervals.
func sourceBoxFaces(verts []r3.Vec, tris [][3]int, bounds [][3][2]int) [][]BoxFace {
	faces := make([][]BoxFace, len(tris))
	for i, tri := range tris {
		a, b, c := verts[tri[0]], verts[tri[1]], verts[tri[2]]
		axis, sign, _ := triAxis(a, b, c)
		side := 0
		if sign > 0 {
			side = 1
		}
		u, v := other(axis)
		cellU := int(min(comp(a, u), comp(b, u), comp(c, u)))
		cellV := int(min(comp(a, v), comp(b, v), comp(c, v)))
		level := int(comp(a, axis))
		for operand, box := range bounds {
			if box[axis][side] == level && box[u][0] <= cellU && cellU < box[u][1] &&
				box[v][0] <= cellV && cellV < box[v][1] {
				faces[i] = append(faces[i], BoxFace{Operand: operand, Axis: axis, Side: side})
			}
		}
	}
	return faces
}

func containsCell(bounds [3][2]int, cell [3]int) bool {
	for axis, coordinate := range cell {
		if coordinate < bounds[axis][0] || coordinate >= bounds[axis][1] {
			return false
		}
	}
	return true
}
