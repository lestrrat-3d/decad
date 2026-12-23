package boundaryaudit

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/cellkey"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// MeshPinched reports whether a closed held mesh meets itself along an edge or
// at a point once every two vertices no farther apart than the sum of their
// position bounds are read as one point. Two parts a gap-tolerance shift joined
// by less than its own displacement read true: the held mesh is closed, but
// nothing proves the parts are joined over an area.
//
// The reading only withholds: true says the join is not proven, never that the
// body is invalid, and false proves nothing. verts, bounds and tris are one held
// mesh, already audited closed; bounds has one entry per vertex.
func MeshPinched(ctx context.Context, verts []r3.Vec, bounds []float64, tris [][3]int) (bool, error) {
	if len(bounds) != len(verts) {
		return false, nil
	}
	point, merged, err := mergeUnseparatedVertices(ctx, verts, bounds)
	if err != nil || len(merged) == 0 {
		return false, err
	}

	// A triangle with two corners at one point has no area left. Two triangles on
	// the same three points with opposite winding bound no volume between them.
	faces := make([][3]int, 0, len(tris))
	index := map[[3]int]int{}
	dropped := map[int]struct{}{}
	for i, t := range tris {
		if i%proofbound.WorkPollInterval == 0 && ctx.Err() != nil {
			return false, ctx.Err()
		}
		f := [3]int{point[t[0]], point[t[1]], point[t[2]]}
		if f[0] == f[1] || f[1] == f[2] || f[2] == f[0] {
			continue
		}
		for f[0] > f[1] || f[0] > f[2] {
			f = [3]int{f[1], f[2], f[0]}
		}
		opposite := [3]int{f[0], f[2], f[1]}
		if j, ok := index[opposite]; ok {
			dropped[j] = struct{}{}
			delete(index, opposite)
			continue
		}
		index[f] = len(faces)
		faces = append(faces, f)
	}

	// Each merged point's triangles, and each edge at it, in the merged mesh.
	fans := map[int][]int{}
	edges := map[[2]int][]int{}
	for i, f := range faces {
		if i%proofbound.WorkPollInterval == 0 && ctx.Err() != nil {
			return false, ctx.Err()
		}
		if _, ok := dropped[i]; ok {
			continue
		}
		for k, v := range f {
			w := f[(k+1)%3]
			_, mergedV := merged[v]
			_, mergedW := merged[w]
			if mergedV {
				fans[v] = append(fans[v], i)
			}
			if mergedV || mergedW {
				key := [2]int{min(v, w), max(v, w)}
				edges[key] = append(edges[key], i)
			}
		}
	}
	for _, users := range edges {
		if len(users) > 2 {
			return true, nil
		}
	}
	// One point of a surface has one fan: its triangles all reach each other
	// across the edges that meet at it.
	link := unionFind{}
	for v, fan := range fans {
		if ctx.Err() != nil {
			return false, ctx.Err()
		}
		clear(link)
		for _, i := range fan {
			for _, w := range faces[i] {
				if w == v {
					continue
				}
				for _, j := range edges[[2]int{min(v, w), max(v, w)}] {
					link.join(i, j)
				}
			}
		}
		for _, i := range fan[1:] {
			if link.find(i) != link.find(fan[0]) {
				return true, nil
			}
		}
	}
	return false, nil
}

// mergeUnseparatedVertices joins every two vertices no farther apart than the
// sum of their bounds. It returns each vertex's point and the points that hold
// more than one vertex.
func mergeUnseparatedVertices(ctx context.Context, verts []r3.Vec, bounds []float64) ([]int, map[int]struct{}, error) {
	var widest float64
	for _, b := range bounds {
		widest = max(widest, b)
	}
	// Two vertices within 2*widest lie in neighbouring cells of that size. With
	// every bound zero only equal positions merge, and any cell size finds them.
	cell := 2 * widest
	if cell == 0 {
		cell = 1
	}
	link := unionFind{}
	cells := make(map[cellkey.Key][]int, len(verts))
	for i, v := range verts {
		if i%proofbound.WorkPollInterval == 0 && ctx.Err() != nil {
			return nil, nil, ctx.Err()
		}
		key := cellkey.Of(v, cell)
		for dx := int64(-1); dx <= 1; dx++ {
			for dy := int64(-1); dy <= 1; dy++ {
				for dz := int64(-1); dz <= 1; dz++ {
					near, ok := key.Neighbor([3]int64{dx, dy, dz})
					if !ok {
						continue
					}
					for _, j := range cells[near] {
						if v.Sub(verts[j]).Len() <= bounds[i]+bounds[j] {
							link.join(i, j)
						}
					}
				}
			}
		}
		cells[key] = append(cells[key], i)
	}
	point := make([]int, len(verts))
	merged := map[int]struct{}{}
	for i := range verts {
		point[i] = link.find(i)
		if point[i] != i {
			merged[point[i]] = struct{}{}
		}
	}
	return point, merged, nil
}

// unionFind is a disjoint set over the indices named to it.
type unionFind map[int]int

func (u unionFind) find(i int) int {
	for {
		p, ok := u[i]
		if !ok {
			return i
		}
		if g, ok := u[p]; ok {
			u[i] = g
		}
		i = p
	}
}

func (u unionFind) join(i, j int) {
	a, b := u.find(i), u.find(j)
	if a != b {
		u[a] = b
	}
}
