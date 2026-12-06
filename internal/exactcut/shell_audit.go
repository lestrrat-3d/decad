package exactcut

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/tessellation"
)

// AuditCandidateShell checks exact closure, vertex links, facet contacts,
// component nesting and orientations. The caller keeps candidate stable and
// separately authenticates its sources, cell selection and occupied set.
func AuditCandidateShell(ctx context.Context, candidate *Candidate) error {
	if ctx == nil || candidate == nil || len(candidate.Triangles) == 0 {
		return fmt.Errorf("%w: invalid candidate shell", decaderr.ErrUnsupported)
	}
	shell, err := copyShellLimit(ctx, Shell{Vertices: candidate.Vertices, Triangles: candidate.Triangles}, 500000)
	if err != nil {
		return err
	}
	if _, err = prepareLimit(ctx, shell, 500000); err != nil {
		return err
	}
	if err = auditCandidateEdges(ctx, shell.Triangles); err != nil {
		return err
	}
	if err = tessellation.RequireVertexLinks(ctx, len(shell.Vertices), shell.Triangles); err != nil {
		return err
	}
	if err = AuditCandidateContacts(ctx, &Candidate{Vertices: shell.Vertices, Triangles: shell.Triangles}); err != nil {
		return err
	}
	adj, err := meshbool.FacetAdjacencyContext(ctx, shell.Triangles)
	if err != nil {
		return err
	}
	seen := make([]bool, len(shell.Triangles))
	type component struct {
		triangles  [][3]int
		witness    proof.Xpt
		volume     *big.Rat
		classifier *PointClassifier
	}
	var components []component
	for start := range shell.Triangles {
		if err := ctx.Err(); err != nil {
			return err
		}
		if seen[start] {
			continue
		}
		seen[start] = true
		queue := []int{start}
		c := component{witness: shell.Vertices[shell.Triangles[start][0]], volume: new(big.Rat)}
		for at := 0; at < len(queue); at++ {
			if at%256 == 0 {
				if err := ctx.Err(); err != nil {
					return err
				}
			}
			i := queue[at]
			tri := shell.Triangles[i]
			c.triangles = append(c.triangles, tri)
			term := proof.XdotRat(shell.Vertices[tri[0]], proof.Xcross(shell.Vertices[tri[1]], shell.Vertices[tri[2]]))
			c.volume.Add(c.volume, term)
			if c.volume.Num().BitLen() > 65536 || c.volume.Denom().BitLen() > 65536 {
				return fmt.Errorf("%w: exact shell volume width", decaderr.ErrUnsupported)
			}
			for _, next := range adj[i] {
				if !seen[next] {
					seen[next] = true
					queue = append(queue, next)
				}
			}
		}
		if c.volume.Sign() == 0 {
			return fmt.Errorf("%w: zero exact shell component volume", decaderr.ErrUnsupported)
		}
		components = append(components, c)
	}
	for i := range components {
		ids := map[int]int{}
		local := Shell{}
		for _, tri := range components[i].triangles {
			if err := ctx.Err(); err != nil {
				return err
			}
			var mapped [3]int
			for j, id := range tri {
				next, ok := ids[id]
				if !ok {
					next = len(local.Vertices)
					ids[id] = next
					local.Vertices = append(local.Vertices, shell.Vertices[id])
				}
				mapped[j] = next
			}
			local.Triangles = append(local.Triangles, mapped)
		}
		facets, err := prepareLimit(ctx, local, 500000)
		if err != nil {
			return err
		}
		components[i].classifier = &PointClassifier{facets: facets}
	}
	var comparisons uint64
	for i, c := range components {
		depth := 0
		for j, other := range components {
			if i == j {
				continue
			}
			comparisons++
			if comparisons > 256000000 {
				return fmt.Errorf("%w: exact shell component limit", decaderr.ErrUnsupported)
			}
			inside, boundary, err := other.classifier.Classify(ctx, c.witness)
			if err != nil {
				return err
			}
			if boundary {
				return fmt.Errorf("%w: touching exact shell components", decaderr.ErrUnsupported)
			}
			if inside {
				depth++
			}
		}
		if depth%2 == 0 && c.volume.Sign() < 0 || depth%2 == 1 && c.volume.Sign() > 0 {
			return fmt.Errorf("%w: reversed exact shell component", decaderr.ErrUnsupported)
		}
	}
	return ctx.Err()
}
