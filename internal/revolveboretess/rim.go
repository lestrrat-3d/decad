// Package revolveboretess assembles verification meshes for axial Revolve bores.
package revolveboretess

import (
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// capRim returns the one directed boundary of a cap's triangle patch.
func capRim(mesh *topo.Mesh, face *topo.Face) ([]int, error) {
	rims, err := capRims(mesh, face)
	if err != nil {
		return nil, err
	}
	if len(rims) != 1 {
		return nil, fmt.Errorf("%w: cap mesh has more than one rim", decaderr.ErrUnsupported)
	}
	return rims[0], nil
}

// capRims returns every directed boundary of a cap's triangle patch, each from its lowest vertex.
func capRims(mesh *topo.Mesh, face *topo.Face) ([][]int, error) {
	return patchRims(mesh, func(f *topo.Face) bool { return f == face })
}

// patchRims returns every directed boundary of the triangles of the faces that in names, each from its lowest vertex.
func patchRims(mesh *topo.Mesh, in func(*topo.Face) bool) ([][]int, error) {
	type edge struct{ a, b int }
	counts := make(map[edge]int)
	uses := make(map[edge]edge)
	for i, tri := range mesh.Triangles {
		if !in(mesh.Source[i]) {
			continue
		}
		for j, a := range tri {
			b := tri[(j+1)%3]
			key := edge{min(a, b), max(a, b)}
			counts[key]++
			uses[key] = edge{a, b}
		}
	}
	next := map[int]int{}
	for key, count := range counts {
		if count == 2 {
			continue
		}
		if count != 1 {
			return nil, fmt.Errorf("%w: cap mesh has a nonmanifold edge", decaderr.ErrUnsupported)
		}
		e := uses[key]
		if _, exists := next[e.a]; exists {
			return nil, fmt.Errorf("%w: cap mesh rim branches", decaderr.ErrUnsupported)
		}
		next[e.a] = e.b
	}
	if len(next) < 3 {
		return nil, fmt.Errorf("%w: cap mesh has no rim", decaderr.ErrUnsupported)
	}
	keys := make([]int, 0, len(next))
	for v := range next {
		keys = append(keys, v)
	}
	slices.Sort(keys)
	var rims [][]int
	for _, start := range keys {
		if _, ok := next[start]; !ok {
			continue
		}
		var rim []int
		for v := start; ; {
			end, ok := next[v]
			if !ok {
				return nil, fmt.Errorf("%w: cap mesh rim does not close", decaderr.ErrUnsupported)
			}
			rim = append(rim, v)
			delete(next, v)
			if end == start {
				break
			}
			v = end
		}
		rims = append(rims, rim)
	}
	return rims, nil
}
