package exactunion

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
)

type slabBoundary struct {
	prisms []Prism
	levels []*big.Rat
	faces  []face
	edges  []edge
}

// The Sketch subdivision splits the plane at all source boundaries. The
// source levels split the axis, so occupancy is constant in the product of
// each open face and open slab. The union boundary has a cap where the
// occupancies of the slabs on either side of a face differ. It has a wall
// where the occupancies of the faces across an edge differ within a slab.
// The closure of those oriented cells gives the boundary of the regularized
// union. The separate shell audit checks its manifoldness and embedding.
//
// The face triangulator audits each cap's directed boundary and positive
// coverage, including holes. The two wall triangles split the rectangle
// spanned by an edge and a slab along its diagonal. Matching every directed
// triangle to these exact graph vertices fixes the cell and direction it
// covers and checks for missing and extra cells.
func (b slabBoundary) audit(ctx context.Context, point func(vertexKey) (proof.Xpt, error), candidate *Candidate) error {
	check := unionFacetAudit{candidate: candidate, point: point, vertices: make(map[vertexKey]int)}
	below, above := make([]bool, len(b.faces)), make([]bool, len(b.faces))
	active := make([]bool, len(b.prisms))
	for level, low := range b.levels {
		if err := ctx.Err(); err != nil {
			return err
		}
		clear(above)
		hasSlab := level+1 < len(b.levels)
		if hasSlab {
			high := b.levels[level+1]
			for i, prism := range b.prisms {
				active[i] = prism.Low.Cmp(low) <= 0 && high.Cmp(prism.High) <= 0
			}
			for i, f := range b.faces {
				for j, member := range f.members {
					if member && active[j] {
						above[i] = true
						break
					}
				}
			}
		}
		for i, f := range b.faces {
			if f.exterior || below[i] == above[i] {
				continue
			}
			for _, tri := range f.triangles {
				first := vertexKey{f.vertices[tri[0]], level}
				second := vertexKey{f.vertices[tri[1]], level}
				third := vertexKey{f.vertices[tri[2]], level}
				if above[i] {
					second, third = third, second
				}
				if err := check.facet(ctx, first, second, third); err != nil {
					return err
				}
			}
		}
		if hasSlab {
			for _, e := range b.edges {
				if above[e.left] == above[e.right] {
					continue
				}
				start, end := e.a, e.b
				if above[e.right] {
					start, end = end, start
				}
				startLow, endLow := vertexKey{start, level}, vertexKey{end, level}
				startHigh, endHigh := vertexKey{start, level + 1}, vertexKey{end, level + 1}
				if err := check.facet(ctx, startLow, endLow, endHigh); err != nil {
					return err
				}
				if err := check.facet(ctx, startLow, endHigh, startHigh); err != nil {
					return err
				}
			}
		}
		below, above = above, below
	}
	if check.next != len(candidate.Triangles) || len(check.vertices) != len(candidate.Vertices) {
		return fmt.Errorf("%w: extra union boundary geometry", decaderr.ErrUnsupported)
	}
	return ctx.Err()
}

type unionFacetAudit struct {
	candidate *Candidate
	point     func(vertexKey) (proof.Xpt, error)
	vertices  map[vertexKey]int
	next      int
}

func (a *unionFacetAudit) facet(ctx context.Context, p, q, r vertexKey) error {
	if a.next%256 == 0 {
		if err := ctx.Err(); err != nil {
			return err
		}
	}
	if a.next >= len(a.candidate.Triangles) {
		return fmt.Errorf("%w: missing union boundary facet", decaderr.ErrUnsupported)
	}
	tri := a.candidate.Triangles[a.next]
	for i, key := range [3]vertexKey{p, q, r} {
		id := tri[i]
		if id < 0 || id >= len(a.candidate.Vertices) {
			return fmt.Errorf("%w: invalid union boundary vertex index", decaderr.ErrUnsupported)
		}
		if previous, ok := a.vertices[key]; ok {
			if previous != id {
				return fmt.Errorf("%w: disconnected union boundary vertex", decaderr.ErrUnsupported)
			}
			continue
		}
		want, err := a.point(key)
		if err != nil {
			return err
		}
		got := a.candidate.Vertices[id]
		for _, n := range [4]*big.Int{got.X, got.Y, got.Z, got.W} {
			if n == nil || n.BitLen() > 4096 {
				return fmt.Errorf("%w: invalid exact union boundary vertex", decaderr.ErrUnsupported)
			}
		}
		if got.W.Sign() <= 0 || got.Key() != want.Key() {
			return fmt.Errorf("%w: changed union boundary facet %d", decaderr.ErrUnsupported, a.next)
		}
		a.vertices[key] = id
	}
	a.next++
	return nil
}
