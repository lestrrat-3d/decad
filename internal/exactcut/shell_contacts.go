package exactcut

import (
	"cmp"
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// AuditCandidateContacts independently scans the candidate's exact triangle
// pairs. Adjacent facets may meet only at their indexed common vertex or edge;
// all other contacts refuse. It does not prove shell orientation, nesting,
// source identity or that the boundary denotes the requested occupied set.
func AuditCandidateContacts(ctx context.Context, candidate *Candidate) error {
	if ctx == nil || candidate == nil || len(candidate.Triangles) == 0 {
		return fmt.Errorf("%w: invalid candidate shell", decaderr.ErrUnsupported)
	}
	shell, err := copyShellLimit(ctx, Shell{Vertices: candidate.Vertices, Triangles: candidate.Triangles}, 500000)
	if err != nil {
		return err
	}
	facets, err := prepareLimit(ctx, shell, 500000)
	if err != nil {
		return err
	}
	keys := make(map[string]struct{}, len(shell.Vertices))
	for i, p := range shell.Vertices {
		if i%256 == 0 {
			if err := ctx.Err(); err != nil {
				return err
			}
		}
		key := p.Key()
		if _, ok := keys[key]; ok {
			return fmt.Errorf("%w: duplicate exact candidate vertex", decaderr.ErrUnsupported)
		}
		keys[key] = struct{}{}
	}
	order := make([]int, len(facets))
	for i := range order {
		order[i] = i
	}
	slices.SortFunc(order, func(i, j int) int { return cmp.Compare(facets[i].lo[0], facets[j].lo[0]) })
	var scans uint64
	for at, i := range order {
		if at%256 == 0 {
			if err := ctx.Err(); err != nil {
				return err
			}
		}
		a := facets[i]
		for _, j := range order[at+1:] {
			b := facets[j]
			if b.lo[0] > a.hi[0] {
				break
			}
			scans++
			if scans%1024 == 0 {
				if err := ctx.Err(); err != nil {
					return err
				}
			}
			if scans > 256000000 {
				return fmt.Errorf("%w: exact candidate pair limit", decaderr.ErrUnsupported)
			}
			if a.hi[1] < b.lo[1] || b.hi[1] < a.lo[1] || a.hi[2] < b.lo[2] || b.hi[2] < a.lo[2] {
				continue
			}
			if err := auditExactFacetPair(shell, facets, i, j); err != nil {
				return err
			}
		}
	}
	return ctx.Err()
}

func auditExactFacetPair(shell Shell, facets []facet, i, j int) error {
	a, b := facets[i], facets[j]
	ta, tb := shell.Triangles[i], shell.Triangles[j]
	var shared []int
	for _, x := range ta {
		for _, y := range tb {
			if x == y {
				shared = append(shared, x)
			}
		}
	}
	if len(shared) >= 3 {
		return fmt.Errorf("%w: duplicate exact candidate triangle", decaderr.ErrUnsupported)
	}
	if len(shared) == 2 {
		// Two noncoplanar triangles containing this edge meet exactly on it.
		// Coplanar triangles must place their third vertices on opposite sides.
		var otherA, otherB int
		for _, id := range ta {
			if id != shared[0] && id != shared[1] {
				otherA = id
			}
		}
		for _, id := range tb {
			if id != shared[0] && id != shared[1] {
				otherB = id
			}
		}
		origin := shell.Vertices[shared[0]]
		if proof.XdotDiffSign(a.n, shell.Vertices[otherB], origin) == 0 {
			edge := proof.Xsub(shell.Vertices[shared[1]], origin)
			x := proof.XdotSign(proof.Xcross(edge, proof.Xsub(shell.Vertices[otherA], origin)), a.n)
			y := proof.XdotSign(proof.Xcross(edge, proof.Xsub(shell.Vertices[otherB], origin)), a.n)
			if x == 0 || y == 0 || x == y {
				return fmt.Errorf("%w: overlapping exact adjacent facets", decaderr.ErrUnsupported)
			}
		}
		return nil
	}
	var sa, sb [3]int
	for k := range 3 {
		sa[k] = proof.XdotDiffSign(b.n, a.x[k], b.x[0])
		sb[k] = proof.XdotDiffSign(a.n, b.x[k], a.x[0])
	}
	span, err := meshbool.TriTriContactSpanCore([3]r3.Vec{}, [3]r3.Vec{}, a.x, b.x, a.n, b.n,
		nil, nil, &sa, &sb, false, r3.Vec{}, r3.Vec{}, false)
	if err != nil {
		return err
	}
	if len(shared) == 0 {
		if span.Kind != meshbool.ContactNone {
			return fmt.Errorf("%w: nonadjacent exact facet contact", decaderr.ErrUnsupported)
		}
		return nil
	}
	if span.Kind != meshbool.ContactPoint || span.P0.Key() != shell.Vertices[shared[0]].Key() {
		return fmt.Errorf("%w: invalid exact vertex contact", decaderr.ErrUnsupported)
	}
	return nil
}
