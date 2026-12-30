package loftcylinder

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// chamferClipStrips clips a side of one or more stacked strips, with either
// cap sharp, at the exact band levels. Side rings alternate each source ruling
// with its old triangle diagonal: the exact horizontal section of the old
// two-triangle strip before each point is rounded into the result mesh. It keeps the pieces between the two band
// levels: whole cells stay, a cell a level crosses is clipped there, and cells
// beyond a level are dropped. A chamfered cap's side ring is the 2n crossing
// points of the strip its level lies in, or the n corners of a ring lying
// exactly at that level.
func chamferClipStrips(ctx context.Context, mesh *facetedrecord.JoinedMesh,
	vertexBound *[]float64, fp facetedrecord.Payload, source ChamferSideSource,
	setback float64) (ChamferSideResult, error) {
	var result ChamferSideResult
	rings := append([][]int{source.Outer[0]}, source.Between...)
	rings = append(rings, source.Outer[1])
	groups, err := chamferStripGroups(fp, source, rings)
	if err != nil {
		return result, err
	}
	n := len(source.Outer[0])
	result.Groups = groups[0]
	levels := chamferBandLevels(source.Z0, source.Z1, setback, source.Sharp)
	held := [2]float64{source.Z0 + setback, source.Z1 - setback}
	sideRing := func(endCap int, ring []int) {
		result.Rings[endCap] = ring
		result.Exact[endCap] = make([]proofarith.Xpt, len(ring))
		for i, v := range ring {
			result.Exact[endCap][i] = proofarith.XptOf(mesh.Verts[v])
		}
	}
	for s := range len(rings) - 1 {
		if err := ctx.Err(); err != nil {
			return result, err
		}
		lo, hi := rings[s], rings[s+1]
		zlo := proofarith.FloatRat(fp.Verts[lo[0]].Z)
		zhi := proofarith.FloatRat(fp.Verts[hi[0]].Z)
		if zhi.Cmp(levels[0]) <= 0 || zlo.Cmp(levels[1]) >= 0 {
			continue
		}
		cut := [2]bool{zlo.Cmp(levels[0]) < 0, zhi.Cmp(levels[1]) > 0}
		var points [2][]int
		for endCap := range 2 {
			if !cut[endCap] {
				continue
			}
			ring := make([]int, 2*n)
			exact := make([]proofarith.Xpt, 2*n)
			for i := range n {
				for k, end := range [2]int{hi[i], hi[(i+1)%n]} {
					p, x, round, err := ChamferLerp(fp.Verts[lo[i]], fp.Verts[end], levels[endCap], held[endCap])
					if err != nil {
						return result, err
					}
					result.ClipBound = max(result.ClipBound, round)
					ring[2*i+k], exact[2*i+k] = len(mesh.Verts), x
					mesh.Verts = append(mesh.Verts, p)
					*vertexBound = append(*vertexBound, proofbound.AbsSumUpper(fp.MeshBound, round))
				}
			}
			points[endCap] = ring
			result.Rings[endCap], result.Exact[endCap] = ring, exact
		}
		if !source.Sharp[0] && zlo.Cmp(levels[0]) == 0 {
			sideRing(0, lo)
		}
		if !source.Sharp[1] && zhi.Cmp(levels[1]) == 0 {
			sideRing(1, hi)
		}
		chamferStripCells(mesh, lo, hi, points, groups[s])
	}
	return result, nil
}

// chamferStripCells adds one strip's cells, clipped at the crossing rings that
// are present. A cell's two triangles are [lo_i,lo_j,hi_j] and [lo_i,hi_j,hi_i].
func chamferStripCells(mesh *facetedrecord.JoinedMesh, lo, hi []int, points [2][]int, groups [][2]int) {
	n := len(groups)
	bottom, top := points[0], points[1]
	for i, group := range groups {
		j := (i + 1) % n
		switch {
		case bottom != nil && top != nil:
			mesh.Add([3]int{bottom[2*i+1], bottom[2*j], top[2*j]}, group[0])
			mesh.Add([3]int{bottom[2*i+1], top[2*j], top[2*i+1]}, group[0])
			mesh.Add([3]int{bottom[2*i], bottom[2*i+1], top[2*i+1]}, group[1])
			mesh.Add([3]int{bottom[2*i], top[2*i+1], top[2*i]}, group[1])
		case bottom != nil:
			mesh.Add([3]int{bottom[2*i+1], bottom[2*j], hi[j]}, group[0])
			mesh.Add([3]int{bottom[2*i], bottom[2*i+1], hi[j]}, group[1])
			mesh.Add([3]int{bottom[2*i], hi[j], hi[i]}, group[1])
		case top != nil:
			mesh.Add([3]int{lo[i], lo[j], top[2*j]}, group[0])
			mesh.Add([3]int{lo[i], top[2*j], top[2*i+1]}, group[0])
			mesh.Add([3]int{lo[i], top[2*i+1], top[2*i]}, group[1])
		default:
			mesh.Add([3]int{lo[i], lo[j], hi[j]}, group[0])
			mesh.Add([3]int{lo[i], hi[j], hi[i]}, group[1])
		}
	}
}

// chamferStripGroups reads each cell's two face groups and proves the side is
// exactly the stacked strips of rings, every ring at one level above the last.
func chamferStripGroups(fp facetedrecord.Payload, source ChamferSideSource, rings [][]int) ([][][2]int, error) {
	n := len(rings[0])
	if n < 3 || len(fp.Src) != len(fp.Tris) {
		return nil, fmt.Errorf("%w: loft side lacks paired cap rings", decaderr.ErrUnsupported)
	}
	for s, ring := range rings {
		if len(ring) != n {
			return nil, fmt.Errorf("%w: loft side rings differ in size", decaderr.ErrUnsupported)
		}
		for _, v := range ring {
			if v < 0 || v >= len(fp.Verts) || fp.Verts[v].Z != fp.Verts[ring[0]].Z {
				return nil, fmt.Errorf("%w: loft side ring is not level", decaderr.ErrUnsupported)
			}
		}
		if s > 0 && fp.Verts[ring[0]].Z <= fp.Verts[rings[s-1][0]].Z {
			return nil, fmt.Errorf("%w: loft side rings do not ascend", decaderr.ErrUnsupported)
		}
	}
	lookup := make(map[[3]int]int, len(fp.Tris))
	for i, tri := range fp.Tris {
		group := fp.Src[i]
		if group == source.CapGroups[0] || group == source.CapGroups[1] || group == source.BoreGroup {
			continue
		}
		key := chamferTriangleKey(tri)
		if _, duplicate := lookup[key]; duplicate {
			return nil, fmt.Errorf("%w: loft side repeats a triangle", decaderr.ErrUnsupported)
		}
		lookup[key] = group
	}
	groups := make([][][2]int, len(rings)-1)
	for s := range groups {
		lo, hi := rings[s], rings[s+1]
		groups[s] = make([][2]int, n)
		for i := range n {
			j := (i + 1) % n
			first := chamferTriangleKey([3]int{lo[i], lo[j], hi[j]})
			second := chamferTriangleKey([3]int{lo[i], hi[j], hi[i]})
			g0, ok0 := lookup[first]
			g1, ok1 := lookup[second]
			if !ok0 || !ok1 {
				return nil, fmt.Errorf("%w: loft side lost its two-triangle strip", decaderr.ErrUnsupported)
			}
			groups[s][i] = [2]int{g0, g1}
			delete(lookup, first)
			delete(lookup, second)
		}
	}
	if len(lookup) != 0 {
		return nil, fmt.Errorf("%w: loft side has an unmatched facet", decaderr.ErrUnsupported)
	}
	return groups, nil
}
