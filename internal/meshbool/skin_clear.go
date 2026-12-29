package meshbool

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Skin is the held boundary of a solid, prepared for ClearOf. The true piece of facet j lies within bound[j] of it.
type Skin struct {
	mesh    *BoolMesh
	bound   []float64
	widest  float64
	scan    *facetCoverScan
	regions []*closeRegion
	parity  *ParityMesh
	near    []int
}

// NewSkin prepares bm, whose facets carry bound.
func NewSkin(ctx context.Context, bm *BoolMesh, bound []float64) (*Skin, error) {
	index, err := bm.pairCover(ctx)
	if err != nil {
		return nil, err
	}
	s := &Skin{mesh: bm, bound: bound, scan: newFacetCoverScan(index), regions: make([]*closeRegion, len(bm.Tris)),
		parity: NewParityMesh(bm.Verts, bm.Tris)}
	for _, b := range bound {
		s.widest = max(s.widest, b)
	}
	return s, nil
}

// clears reports whether every point of t lies farther than move and the bound of facet j from each facet j of s.
func (s *Skin) clears(ctx context.Context, t [3]r3.Vec, own *closeRegion, move float64) (bool, error) {
	box := [2]r3.Vec{
		{X: min(t[0].X, t[1].X, t[2].X), Y: min(t[0].Y, t[1].Y, t[2].Y), Z: min(t[0].Z, t[1].Z, t[2].Z)},
		{X: max(t[0].X, t[1].X, t[2].X), Y: max(t[0].Y, t[1].Y, t[2].Y), Z: max(t[0].Z, t[1].Z, t[2].Z)},
	}
	var err error
	if s.near, err = s.scan.appendNear(s.near[:0], t, box, proofbound.AbsSumUpper(move, s.widest), ctx.Err); err != nil {
		return false, err
	}
	for _, j := range s.near {
		reach := proofbound.AbsSumUpper(move, s.bound[j])
		if !BoxesWithin(box, s.mesh.Boxes[j], reach*(1+0x1p-20)) {
			continue
		}
		if s.regions[j] == nil {
			region := newCloseRegion(TriCorners(s.mesh, j))
			s.regions[j] = &region
		}
		if !s.regions[j].misses(t[:], reach) && !own.misses(s.regions[j].tri[:], reach) {
			return false, nil
		}
	}
	return true, nil
}

// maxClearPieces is how many pieces ClearOf cuts the facets of one call into before it gives up.
const maxClearPieces = 1 << 16

// ClearOf reports whether the true piece of every facet of bm that pick marks lies outside the true solid of body or
// inside the true solid of one of covers. Each point of such a facet moves to its true one by at most move. It answers
// false where it proves neither.
//
// Move every held boundary to its true one along straight lines. A point farther from every facet of a solid than its
// own move and that facet's bound never meets the boundary on the way, so it ends on the side it starts on, which the
// exact parity of the held mesh gives. A piece of a facet that is not so far from body, or that starts inside it, has
// to be that far from a cover's boundary and start inside the cover. A piece that is neither is cut in two.
func ClearOf(ctx context.Context, bm *BoolMesh, pick func(facet int) bool, move float64, body *Skin, covers []*Skin) (bool, error) {
	var stack [][3]r3.Vec
	pieces := 0
	for f := range bm.Tris {
		if !pick(f) {
			continue
		}
		stack = append(stack[:0], TriCorners(bm, f))
		// A cut rounds the middle of an edge by less than 2⁻⁵² of its coordinates. Fewer than maxClearPieces = 2¹⁶ cuts
		// lead to any corner, so the corner lies within 2⁻³⁶ of its coordinates from the facet.
		size := 0.0
		for _, v := range stack[0] {
			size = max(size, math.Abs(v.X)+math.Abs(v.Y)+math.Abs(v.Z))
		}
		reach := proofbound.AbsSumUpper(move, size*0x1p-36)
		if proofbound.IsNonFinite(reach) {
			return false, nil
		}
		for len(stack) > 0 {
			t := stack[len(stack)-1]
			stack = stack[:len(stack)-1]
			if pieces++; pieces > maxClearPieces {
				return false, ctx.Err()
			}
			ok, err := placed(ctx, t, reach, body, covers)
			if err != nil {
				return false, err
			}
			if ok {
				continue
			}
			k := longestEdge(t)
			a, b, c := t[k], t[(k+1)%3], t[(k+2)%3]
			mid := a.Add(b).Scale(0.5)
			if mid == a || mid == b {
				return false, nil
			}
			stack = append(stack, [3]r3.Vec{a, mid, c}, [3]r3.Vec{mid, b, c})
		}
	}
	return true, nil
}

// placed reports whether the piece t is proven outside body or inside one of covers.
func placed(ctx context.Context, t [3]r3.Vec, reach float64, body *Skin, covers []*Skin) (bool, error) {
	own := newCloseRegion(t)
	for k := -1; k < len(covers); k++ {
		s := body
		if k >= 0 {
			s = covers[k]
		}
		apart, err := s.clears(ctx, t, &own, reach)
		if err != nil {
			return false, err
		}
		if !apart {
			continue
		}
		inside, on, err := MeshParityAllContext(ctx, proof.XptOf(t[0]), s.parity)
		if err != nil {
			return false, ctx.Err() // An undecided parity proves nothing.
		}
		if !on && inside == (k >= 0) {
			return true, nil
		}
	}
	return false, nil
}

func longestEdge(t [3]r3.Vec) int {
	at, most := 0, -1.0
	for k := range t {
		if l := t[(k+1)%3].Sub(t[k]).Len(); l > most {
			at, most = k, l
		}
	}
	return at
}
