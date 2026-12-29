package export

import (
	"fmt"
	"sort"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// triangleNormals returns each triangle's unit normal. A nonzero exact cross product supplies the direction
// when the float cross product is too small or points against the exact cross product; a float bound that
// proves the two agree skips the exact one. An exactly collinear triangle takes the normal of a neighbour
// across its longest edge that has one.
func triangleNormals(vertices []r3.Vec, triangles [][3]int) ([]r3.Vec, error) {
	normals := make([]r3.Vec, len(triangles))
	known := make([]bool, len(triangles))
	pending := 0
	for i, t := range triangles {
		a, c, d := vertices[t[0]], vertices[t[1]], vertices[t[2]]
		normals[i], known[i] = c.Sub(a).Cross(d.Sub(a)).Normalize()
		if known[i] && proof.CrossDotPositive(normals[i], a, c, d) {
			continue
		}
		origin := proof.DyVec(a)
		cross := proof.DvCross(proof.DvSub(proof.DyVec(c), origin), proof.DvSub(proof.DyVec(d), origin))
		if !known[i] || proof.DvDot(cross, proof.DyVec(normals[i])).Sign() <= 0 {
			normals[i], known[i] = exactTriangleNormal(cross)
		}
		if !known[i] {
			pending++
		}
	}
	if pending == 0 {
		return normals, nil
	}
	byEdge := trianglesByEdge(triangles)
	for pending > 0 {
		progress := false
		for i, t := range triangles {
			if known[i] {
				continue
			}
			order := [3]int{0, 1, 2}
			sort.Slice(order[:], func(p, q int) bool {
				return edgeLength(vertices, t, order[p]) > edgeLength(vertices, t, order[q])
			})
			for _, j := range order {
				for _, n := range byEdge[orderedEdge(t[j], t[(j+1)%3])] {
					if n != i && known[n] {
						normals[i], known[i] = normals[n], true
						break
					}
				}
				if known[i] {
					break
				}
			}
			if known[i] {
				pending--
				progress = true
			}
		}
		if !progress {
			return nil, fmt.Errorf("%w: a run of triangles has no plane", decad.ErrDegenerate)
		}
	}
	return normals, nil
}

// trianglesByEdge lists for every edge the triangles that use it, in triangle order.
func trianglesByEdge(triangles [][3]int) map[edgeKey][]int {
	byEdge := make(map[edgeKey][]int, len(triangles)*3/2)
	for i, t := range triangles {
		for j := range 3 {
			k := orderedEdge(t[j], t[(j+1)%3])
			byEdge[k] = append(byEdge[k], i)
		}
	}
	return byEdge
}

// exactTriangleNormal scales the exact cross product before converting it to
// floats, so even an extremely small nonzero facet keeps its own direction.
// addTriangle also gives it the exact difference of a side's ends.
func exactTriangleNormal(cross proof.DyV3) (r3.Vec, bool) {
	largest := proof.DyAbs(cross[0])
	for i := 1; i < 3; i++ {
		if v := proof.DyAbs(cross[i]); proof.DyCmp(v, largest) > 0 {
			largest = v
		}
	}
	if largest.Sign() == 0 {
		return r3.Vec{}, false
	}
	v := r3.Vec{X: proof.DyQuoFloat64(cross[0], largest), Y: proof.DyQuoFloat64(cross[1], largest),
		Z: proof.DyQuoFloat64(cross[2], largest)}
	return v.Normalize()
}
