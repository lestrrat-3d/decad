package exactcut

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/meshbool"
)

// triangleComponents reads connected shells from already paired edges.
func triangleComponents(ctx context.Context, triangles [][3]int) ([]int, []int, error) {
	adj, err := meshbool.FacetAdjacencyContext(ctx, triangles)
	if err != nil {
		return nil, nil, err
	}
	ids := make([]int, len(triangles))
	for i := range ids {
		ids[i] = -1
	}
	var first []int
	for start := range triangles {
		if err := ctx.Err(); err != nil {
			return nil, nil, err
		}
		if ids[start] >= 0 {
			continue
		}
		id := len(first)
		first = append(first, start)
		ids[start] = id
		queue := []int{start}
		for at := 0; at < len(queue); at++ {
			if at%256 == 0 {
				if err := ctx.Err(); err != nil {
					return nil, nil, err
				}
			}
			for _, next := range adj[queue[at]] {
				if ids[next] < 0 {
					ids[next] = id
					queue = append(queue, next)
				}
			}
		}
	}
	return ids, first, ctx.Err()
}

// verifyHeldComponents matches every exact shell to one held shell, then
// compares their exact containment relations. The held contact audit and the
// exact shell audit must already have excluded touching or intersecting shells.
func verifyHeldComponents(ctx context.Context, shell Shell, result *HeldCandidate) ([]int, error) {
	exactIDs, exactFirst, err := triangleComponents(ctx, shell.Triangles)
	if err != nil {
		return nil, err
	}
	heldIDs, heldFirst, err := triangleComponents(ctx, result.Mesh.Tris)
	if err != nil {
		return nil, err
	}
	if len(exactFirst) != len(heldFirst) || len(exactFirst) > 4096 {
		return nil, fmt.Errorf("%w: held shell component count", decaderr.ErrUnsupported)
	}
	heldAudit, err := facetproof.AuditFacetedMesh(ctx, result.Mesh.Verts, result.Mesh.Tris)
	if err != nil {
		return nil, err
	}
	// AuditFacetedMesh and triangleComponents both enumerate components by the
	// first triangle, but compare their maps rather than assuming that order.
	heldAuditIDs := make([]int, len(heldFirst))
	for i := range heldAuditIDs {
		heldAuditIDs[i] = -1
	}
	for i, id := range heldIDs {
		auditID := heldAudit.Comp[i]
		if heldAuditIDs[id] < 0 {
			heldAuditIDs[id] = auditID
		} else if heldAuditIDs[id] != auditID {
			return nil, fmt.Errorf("%w: held component mismatch", decaderr.ErrUnsupported)
		}
	}
	byTriangle := make(map[heldTriangle]int, len(result.Mesh.Tris))
	for i, t := range result.Mesh.Tris {
		key := heldTriangleKey(t)
		if _, ok := byTriangle[key]; ok {
			return nil, fmt.Errorf("%w: duplicate held triangle", decaderr.ErrUnsupported)
		}
		byTriangle[key] = i
	}
	mapping := make([]int, len(exactFirst))
	for i := range mapping {
		mapping[i] = -1
	}
	reverse := make([]int, len(heldFirst))
	for i := range reverse {
		reverse[i] = -1
	}
	for i, t := range shell.Triangles {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if result.Collapsed[i] {
			continue
		}
		key := heldTriangleKey([3]int{result.ExactToHeld[t[0]], result.ExactToHeld[t[1]], result.ExactToHeld[t[2]]})
		held, ok := byTriangle[key]
		if !ok {
			return nil, fmt.Errorf("%w: missing held component triangle", decaderr.ErrUnsupported)
		}
		a, b := exactIDs[i], heldIDs[held]
		if mapping[a] >= 0 && mapping[a] != b || reverse[b] >= 0 && reverse[b] != a {
			return nil, fmt.Errorf("%w: changed shell component correspondence", decaderr.ErrUnsupported)
		}
		mapping[a], reverse[b] = b, a
	}
	for _, id := range mapping {
		if id < 0 {
			return nil, fmt.Errorf("%w: lost exact shell component", decaderr.ErrUnsupported)
		}
	}
	if len(mapping) == 1 {
		return mapping, ctx.Err()
	}
	groups := make([][][3]int, len(exactFirst))
	for i, t := range shell.Triangles {
		groups[exactIDs[i]] = append(groups[exactIDs[i]], t)
	}
	classifiers := make([]*PointClassifier, len(groups))
	for i, group := range groups {
		ids := map[int]int{}
		local := Shell{}
		for _, t := range group {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
			var mapped [3]int
			for j, id := range t {
				n, ok := ids[id]
				if !ok {
					n = len(local.Vertices)
					ids[id] = n
					local.Vertices = append(local.Vertices, shell.Vertices[id])
				}
				mapped[j] = n
			}
			local.Triangles = append(local.Triangles, mapped)
		}
		facets, err := prepareLimit(ctx, local, 500000)
		if err != nil {
			return nil, err
		}
		classifiers[i] = &PointClassifier{facets: facets}
	}
	for inner, start := range exactFirst {
		point := shell.Vertices[shell.Triangles[start][0]]
		for outer := range exactFirst {
			if inner == outer {
				continue
			}
			inside, boundary, err := classifiers[outer].Classify(ctx, point)
			if err != nil {
				return nil, err
			}
			if boundary || inside != heldAudit.Contains[heldAuditIDs[mapping[outer]]][heldAuditIDs[mapping[inner]]] {
				return nil, fmt.Errorf("%w: changed shell nesting", decaderr.ErrUnsupported)
			}
		}
	}
	return mapping, ctx.Err()
}
