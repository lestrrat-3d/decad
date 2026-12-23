package meshbool

import (
	"cmp"
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// This file checks the facets a float rounding dropped because two of their
// corners became one held vertex. The stitch (mesh_stitch.go) and RebuildRounded
// (mesh_collapse.go) list them, and only verification reads the list.

// DroppedFacetError says that a held mesh lacks a thin part of the exact one:
// the rounding dropped its facets, and no facet that is left covers them. It
// wraps decaderr.ErrUnsupported.
type DroppedFacetError struct{}

func (*DroppedFacetError) Error() string {
	return decaderr.ErrUnsupported.Error() + `: float rounding dropped a thin part of the body, so the held boundary may end farther from the true one than its bound states`
}

func (*DroppedFacetError) Unwrap() error { return decaderr.ErrUnsupported }

// CheckHeldRounding is the check a rounding leaves to verification: that it
// folded no facet of h through another (EnforceHeldEmbedding), and that the
// facets it dropped are covered by the ones it kept. dropped holds each dropped
// facet's held corners, at least two of them equal.
func CheckHeldRounding(ctx context.Context, h HeldRounding, dropped [][3]int) error {
	if _, err := EnforceHeldEmbedding(ctx, h); err != nil {
		return err
	}
	covered, err := droppedFacetsCovered(ctx, h, dropped)
	if err != nil {
		return err
	}
	if !covered {
		return &DroppedFacetError{}
	}
	return nil
}

// droppedFacetsCovered reports whether the facets of h cover every dropped one.
//
// A dropped facet is held as the segment between its two distinct corners, or as
// one point. Each of its exact points lies within the rounding bound of a point
// there, so the bound covers the facet when kept facets hold that segment along
// their edges, or that point as a corner. Otherwise the rounding flattened a
// spike or fin, whose tip may be any distance from the surface that is left.
func droppedFacetsCovered(ctx context.Context, h HeldRounding, dropped [][3]int) (bool, error) {
	if len(dropped) == 0 {
		return true, nil
	}
	// Each key holds the segment's ends, lower first, equal for a point.
	bare := make(map[[2]int]struct{}, len(dropped))
	for _, tri := range dropped {
		bare[[2]int{min(tri[0], tri[1], tri[2]), max(tri[0], tri[1], tri[2])}] = struct{}{}
	}
	for t, tri := range h.Tris {
		if t%256 == 0 {
			if err := ctx.Err(); err != nil {
				return false, err
			}
		}
		if len(bare) == 0 {
			return true, nil
		}
		for k, a := range tri {
			b := tri[(k+1)%3]
			delete(bare, [2]int{a, a})
			delete(bare, [2]int{min(a, b), max(a, b)})
		}
	}
	if len(bare) == 0 {
		return true, nil
	}
	return splitEdgesCover(ctx, h, bare)
}

// splitEdgesCover reports whether each segment of bare, none of which is an edge
// of h, is a chain of edges of h. splitCollapsed leaves such a chain where it
// split the segment at a corner on it, and it marks every such corner moved.
func splitEdgesCover(ctx context.Context, h HeldRounding, bare map[[2]int]struct{}) (bool, error) {
	edges := make(map[[2]int]struct{}, 3*len(h.Tris)/2)
	for t, tri := range h.Tris {
		if t%256 == 0 {
			if err := ctx.Err(); err != nil {
				return false, err
			}
		}
		for k, a := range tri {
			b := tri[(k+1)%3]
			edges[[2]int{min(a, b), max(a, b)}] = struct{}{}
		}
	}
	for seg := range bare {
		if seg[0] == seg[1] {
			return false, nil
		}
		chain := []int{seg[0], seg[1]}
		for v, moved := range h.Moved {
			if v%256 == 0 {
				if err := ctx.Err(); err != nil {
					return false, err
				}
			}
			if moved && strictlyBetween(h.Verts[v], h.Verts[seg[0]], h.Verts[seg[1]]) {
				chain = append(chain, v)
			}
		}
		// Along one line the points order as their coordinates do, on every axis.
		from, to := h.Verts[seg[0]], h.Verts[seg[1]]
		slices.SortFunc(chain, func(a, b int) int {
			p, q := h.Verts[a], h.Verts[b]
			switch {
			case from.X != to.X:
				return cmp.Compare(p.X, q.X)
			case from.Y != to.Y:
				return cmp.Compare(p.Y, q.Y)
			}
			return cmp.Compare(p.Z, q.Z)
		})
		for i := range len(chain) - 1 {
			a, b := chain[i], chain[i+1]
			if _, ok := edges[[2]int{min(a, b), max(a, b)}]; !ok {
				return false, nil
			}
		}
	}
	return true, nil
}

// strictlyBetween reports whether p lies on the segment from a to b, at neither
// end. It decides collinearity exactly.
func strictlyBetween(p, a, b r3.Vec) bool {
	in := func(p, a, b float64) bool { return min(a, b) <= p && p <= max(a, b) }
	if p == a || p == b || !in(p.X, a.X, b.X) || !in(p.Y, a.Y, b.Y) || !in(p.Z, a.Z, b.Z) {
		return false
	}
	return zeroXpt(proof.XtriangleNormal(proof.XptOf(a), proof.XptOf(b), proof.XptOf(p)))
}
