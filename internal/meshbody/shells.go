package meshbody

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// ShellRepresentatives returns, per triangle-connected shell (zero-area triangles excluded, as Analyze), the smallest
// vertex index the shell uses. Order: ascending, each index once. Shells join across shared undirected edges, as
// Analyze joins them. Every index must be in range and every vertex a triangle names finite; anything else is
// ErrUnsupported. A canceled context returns its error.
func ShellRepresentatives(ctx context.Context, verts []r3.Vec, tris [][3]int) ([]int, error) {
	budget := proofbound.NewWorkBudget(ctx)
	parent := make([]int, len(tris))
	find := func(x int) int {
		for parent[x] != x {
			parent[x] = parent[parent[x]]
			x = parent[x]
		}
		return x
	}
	live := make([]bool, len(tris))
	edges := make(map[edge]int, len(tris)+len(tris)/2)
	for ti, tri := range tris {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		parent[ti] = ti
		for _, index := range tri {
			if index < 0 || index >= len(verts) {
				return nil, fmt.Errorf(`%w: triangle %d names vertex %d of %d`, decaderr.ErrUnsupported, ti, index, len(verts))
			}
			if !proofbound.FiniteVec(verts[index]) {
				return nil, fmt.Errorf(`%w: vertex %d is not finite`, decaderr.ErrUnsupported, index)
			}
		}
		a, b, c := proofarith.DyVec(verts[tri[0]]), proofarith.DyVec(verts[tri[1]]), proofarith.DyVec(verts[tri[2]])
		if IsDegenerate(tri, proofarith.DvCross(proofarith.DvSub(b, a), proofarith.DvSub(c, a))) {
			continue
		}
		live[ti] = true
		for k := range tri {
			key := edge{min(tri[k], tri[(k+1)%3]), max(tri[k], tri[(k+1)%3])}
			first, seen := edges[key]
			if !seen {
				edges[key] = ti
				continue
			}
			if left, right := find(ti), find(first); left != right {
				parent[left] = right
			}
		}
	}
	// The budget polls the context only every so many steps; poll it once more so a canceled call never answers.
	if err := budget.Err(); err != nil {
		return nil, err
	}
	smallest := make(map[int]int)
	for ti, tri := range tris {
		if !live[ti] {
			continue
		}
		root := find(ti)
		low := min(tri[0], tri[1], tri[2])
		if current, ok := smallest[root]; !ok || low < current {
			smallest[root] = low
		}
	}
	out := make([]int, 0, len(smallest))
	for _, v := range smallest {
		out = append(out, v)
	}
	slices.Sort(out)
	return slices.Compact(out), nil
}
