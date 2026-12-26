package triangulation

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// swapMargin is how far below zero the cotangent sum of an edge's two opposite
// angles must fall before SwapEdges replaces the edge. It keeps rounding from
// swapping the edge of four nearly concyclic points back and forth.
const swapMargin = 1e-9

// edgeOwners finds the triangle that walks an edge in a direction.
type edgeOwners map[[2]int]edgeOwner

type edgeOwner struct{ tri, at int }

func newEdgeOwners(tris [][3]int) edgeOwners {
	owners := make(edgeOwners, 3*len(tris))
	for t := range tris {
		owners.record(tris, t)
	}
	return owners
}

func (o edgeOwners) record(tris [][3]int, t int) {
	for k := range 3 {
		o[[2]int{tris[t][k], tris[t][(k+1)%3]}] = edgeOwner{tri: t, at: k}
	}
}

// SwapEdges improves a triangulation of a simple polygon in place, all of whose
// triangles turn counter-clockwise. It replaces an interior edge by the other
// diagonal of its two triangles while the angles opposite the edge add up to
// more than a half turn, so a long thin triangle stays only where the boundary
// forces it. An edge is replaced only when both new triangles strictly keep the
// orientation, by a proven sign, so the result covers the same polygon.
// Boundary edges and vertices never change. The work is at most one pass over
// the edges per triangle; a triangulation left short of the best is still valid.
func SwapEdges(ctx context.Context, pts []Point2, tris [][3]int) error {
	return SwapEdgesWhere(ctx, pts, tris, func(a, b, c, d Point2) bool {
		return cotangent(c, a, b)+cotangent(d, b, a) < -swapMargin
	})
}

// SwapEdgesWhere is SwapEdges with another choice of the edges to replace: better reports that the diagonal from c to d is
// better than the edge from a to b. It must never call each of two diagonals better than the other.
func SwapEdgesWhere(ctx context.Context, pts []Point2, tris [][3]int, better func(a, b, c, d Point2) bool) error {
	owner := newEdgeOwners(tris)
	budget := proofbound.NewWorkBudget(ctx)
	for range tris {
		swapped := false
		for t := range tris {
			for k := range 3 {
				if err := budget.Step(); err != nil {
					return err
				}
				a, b, c := tris[t][k], tris[t][(k+1)%3], tris[t][(k+2)%3]
				other, ok := owner[[2]int{b, a}]
				if !ok {
					continue
				}
				d := tris[other.tri][(other.at+2)%3]
				if !better(pts[a], pts[b], pts[c], pts[d]) ||
					!turnsLeft(pts[a], pts[d], pts[c]) || !turnsLeft(pts[d], pts[b], pts[c]) {
					continue
				}
				delete(owner, [2]int{a, b})
				delete(owner, [2]int{b, a})
				tris[t], tris[other.tri] = [3]int{a, d, c}, [3]int{d, b, c}
				owner.record(tris, t)
				owner.record(tris, other.tri)
				swapped = true
				break
			}
		}
		if !swapped {
			break
		}
	}
	return budget.Err()
}

// cotangent is the cotangent of the angle at p from a to b, which turns left.
func cotangent(p, a, b Point2) float64 {
	au, av, bu, bv := a.U-p.U, a.V-p.V, b.U-p.U, b.V-p.V
	cross := float64(au*bv) - float64(av*bu)
	if !(cross > 0) {
		// A flat triangle has its widest angle, or none, at p.
		return math.Copysign(math.Inf(1), float64(au*bu)+float64(av*bv))
	}
	return (float64(au*bu) + float64(av*bv)) / cross
}

// turnsLeft reports whether a, b, c are proven to turn strictly left.
func turnsLeft(a, b, c Point2) bool {
	return meshbool.Orient2Float([2]float64{a.U, a.V}, [2]float64{b.U, b.V}, [2]float64{c.U, c.V}) > 0
}
