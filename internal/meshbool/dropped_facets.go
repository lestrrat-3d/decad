package meshbool

import (
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// This file checks the facets a float rounding dropped because two of their
// corners became one held vertex. The stitch (mesh_stitch.go) and RebuildRounded
// (mesh_collapse.go) keep what they held of them, and only verification lists and
// reads them.

// DroppedFacets is what a rounding held of the facets it dropped, each on its
// held corners, at least two of them equal. The zero value holds none.
type DroppedFacets struct {
	// Tris holds the dropped facets. When Mask is not nil, Tris holds every
	// facet and Mask marks the dropped ones.
	Tris [][3]int
	Mask []bool
	// splits are the splits made after the weld, in the order made.
	splits []facetSplit
}

// list returns the dropped facets, with the splits followed (followSplits).
func (d DroppedFacets) list() [][3]int {
	tris := d.Tris
	if d.Mask != nil {
		tris = nil
		for t, dropped := range d.Mask {
			if dropped {
				tris = append(tris, d.Tris[t])
			}
		}
	}
	return followSplits(tris, d.splits)
}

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
// facets it dropped are covered by the ones it kept. bound is the held bound of
// each vertex, read only when a facet was dropped.
func CheckHeldRounding(ctx context.Context, h HeldRounding, bound []float64, dropped DroppedFacets) error {
	if _, err := EnforceHeldEmbedding(ctx, h); err != nil {
		return err
	}
	covered, err := droppedFacetsCovered(ctx, h, bound, dropped.list())
	if err != nil {
		return err
	}
	if !covered {
		return &DroppedFacetError{}
	}
	return nil
}

// followSplits returns dropped with each segment a split divided replaced by
// its two parts. splitCollapsed also splits at a corner a float step off the
// segment, where no facet holds the segment itself any more. The corner's bound
// takes the split's lift on top of the ends' bounds (chargeSplits), so every
// point the segment stood for lies within it of the two parts. splits are in the
// order made, so a part divided again is followed too.
func followSplits(dropped [][3]int, splits []facetSplit) [][3]int {
	if len(dropped) == 0 || len(splits) == 0 {
		return dropped
	}
	key := func(a, b int) [2]int { return [2]int{min(a, b), max(a, b)} }
	segs := make(map[[2]int]struct{}, len(dropped))
	for _, tri := range dropped {
		segs[[2]int{min(tri[0], tri[1], tri[2]), max(tri[0], tri[1], tri[2])}] = struct{}{}
	}
	for _, s := range splits {
		u, w := s.around[0], s.around[1]
		if _, ok := segs[key(u, w)]; !ok {
			continue
		}
		delete(segs, key(u, w))
		segs[key(u, s.middle)] = struct{}{}
		segs[key(s.middle, w)] = struct{}{}
	}
	out := make([][3]int, 0, len(segs))
	for seg := range segs {
		out = append(out, [3]int{seg[0], seg[1], seg[1]})
	}
	return out
}

// droppedFacetsCovered reports whether the facets of h cover every dropped one.
//
// A dropped facet is held as the segment between its two distinct corners, or as
// one point. Each of its exact points lies within the corners' bounds of a point
// there, so the held bounds cover the facet when kept facets that state at least
// that bound hold the whole segment. Otherwise the rounding flattened a spike or
// fin, whose tip may be any distance from the surface that is left.
func droppedFacetsCovered(ctx context.Context, h HeldRounding, bound []float64, dropped [][3]int) (bool, error) {
	if len(dropped) == 0 {
		return true, nil
	}
	// Each key holds the segment's ends, lower first, equal for a point.
	bare := make(map[[2]int]struct{}, len(dropped))
	for _, tri := range dropped {
		bare[[2]int{min(tri[0], tri[1], tri[2]), max(tri[0], tri[1], tri[2])}] = struct{}{}
	}
	// Most segments are an edge or a corner of a kept facet, which needs no
	// arithmetic: that facet's bound is at least its corners'.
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
	for seg := range bare {
		covered, err := facetsCoverSegment(ctx, h, bound, seg)
		if err != nil || !covered {
			return false, err
		}
	}
	return true, nil
}

// segmentSpan is the part of a segment from parameter lo to hi, 0 at its first
// end and 1 at its second.
type segmentSpan struct{ lo, hi *big.Rat }

// facetsCoverSegment reports whether the facets of h that state at least the
// bound of seg's ends hold every point of seg together. The ends may be one
// vertex. Every comparison is exact.
func facetsCoverSegment(ctx context.Context, h HeldRounding, bound []float64, seg [2]int) (bool, error) {
	a, b := h.Verts[seg[0]], h.Verts[seg[1]]
	need := max(bound[seg[0]], bound[seg[1]])
	apart := func(a, b, p, q, r float64) bool { return max(p, q, r) < min(a, b) || max(a, b) < min(p, q, r) }
	var spans []segmentSpan
	for t, tri := range h.Tris {
		if t%256 == 0 {
			if err := ctx.Err(); err != nil {
				return false, err
			}
		}
		p, q, r := h.Verts[tri[0]], h.Verts[tri[1]], h.Verts[tri[2]]
		if apart(a.X, b.X, p.X, q.X, r.X) || apart(a.Y, b.Y, p.Y, q.Y, r.Y) || apart(a.Z, b.Z, p.Z, q.Z, r.Z) ||
			max(bound[tri[0]], bound[tri[1]], bound[tri[2]]) < need ||
			proof.OrientSign(p, q, r, a) != 0 || proof.OrientSign(p, q, r, b) != 0 {
			continue
		}
		if span, ok := spanInFacet(a, b, [3]r3.Vec{p, q, r}); ok {
			spans = append(spans, span)
		}
	}
	slices.SortFunc(spans, func(x, y segmentSpan) int { return x.lo.Cmp(y.lo) })
	if len(spans) == 0 {
		return false, nil
	}
	reach := new(big.Rat)
	for _, s := range spans {
		if s.lo.Cmp(reach) > 0 {
			return false, nil
		}
		if s.hi.Cmp(reach) > 0 {
			reach = s.hi
		}
	}
	return reach.Cmp(big.NewRat(1, 1)) >= 0, nil
}

// spanInFacet returns the part of the segment from a to b in the closed facet
// tri, whose plane holds both ends. ok is false when there is none, or when the
// facet has no plane.
func spanInFacet(a, b r3.Vec, tri [3]r3.Vec) (segmentSpan, bool) {
	var corner [3]proof.Xpt
	for i, v := range tri {
		corner[i] = proof.XptOf(v)
	}
	normal := proof.XtriangleNormal(corner[0], corner[1], corner[2])
	if zeroXpt(normal) {
		return segmentSpan{}, false
	}
	u, v := ProjAxes(normal)
	var flat [3]Xp2
	for i, p := range corner {
		flat[i] = NewXP2FromXpt(p, u, v)
	}
	from, to := NewXP2FromXpt(proof.XptOf(a), u, v), NewXP2FromXpt(proof.XptOf(b), u, v)
	inner := Cross2xSign(flat[0], flat[1], flat[2])
	span := segmentSpan{lo: new(big.Rat), hi: big.NewRat(1, 1)}
	for i := range 3 {
		// The side of edge i is linear along the segment, from fa to fb.
		fa, fb := Cross2x(flat[i], flat[(i+1)%3], from), Cross2x(flat[i], flat[(i+1)%3], to)
		sa, sb := fa.Sign()*inner, fb.Sign()*inner
		if sa >= 0 && sb >= 0 {
			continue
		}
		if sa < 0 && sb < 0 {
			return segmentSpan{}, false
		}
		at := new(big.Rat).Sub(fa, fb)
		at.Quo(fa, at)
		if sa < 0 && at.Cmp(span.lo) > 0 {
			span.lo = at
		}
		if sb < 0 && at.Cmp(span.hi) < 0 {
			span.hi = at
		}
	}
	return span, span.lo.Cmp(span.hi) <= 0
}
