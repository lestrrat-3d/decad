package booleaneval

import (
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// This file proves two sets of facets apart by one function of space (agent-docs/shared-cone-join-design.md §3). With
// a, c and s the tag's held axis, cosine and sine, each read as the exact number its floats state, and w = p − apex:
//
//	F(p) = c·|w − (w·a)·a| − s·(w·a)
//
// F is the signed distance from the cone when a has length one. Nothing below needs that: F is a norm of a linear map
// of w plus a linear term, so it is convex for every a while c > 0. Two sets over which F takes separate ranges share
// no point, whatever F means. Every reading below carries its own rounding bound.

// coneRange encloses the values that F takes over some facets.
type coneRange struct {
	lo, hi float64
}

// conePiece is a part of a facet. It names each of its corners by weights over the facet's corners, which add up to one
// and are exact. parts are its four halvings, or none for the smallest pieces.
type conePiece struct {
	corners [3][3]float64
	parts   []conePiece
}

// wholeFacet is a facet halved twice.
var wholeFacet = halvePiece([3][3]float64{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, 2)

func halvePiece(p [3][3]float64, times int) conePiece {
	out := conePiece{corners: p}
	if times == 0 {
		return out
	}
	mid := func(a, b [3]float64) [3]float64 {
		return [3]float64{(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2}
	}
	ab, bc, ca := mid(p[0], p[1]), mid(p[1], p[2]), mid(p[2], p[0])
	for _, q := range [4][3][3]float64{{p[0], ab, ca}, {ab, p[1], bc}, {ca, bc, p[2]}, {ab, bc, ca}} {
		out.parts = append(out.parts, halvePiece(q, times-1))
	}
	return out
}

// coneVertex is a vertex read against the cone: w − (w·a)·a, s·(w·a), and an upper bound of F.
type coneVertex struct {
	radial [3]proofbound.BoundedScalar
	fall   proofbound.BoundedScalar
	hi     float64
}

func (c tagCone) vertex(v r3.Vec) coneVertex {
	exact := proofbound.ExactScalar
	axis := [3]proofbound.BoundedScalar{exact(c.axis.X), exact(c.axis.Y), exact(c.axis.Z)}
	w := [3]proofbound.BoundedScalar{
		proofbound.BoundedSub(exact(v.X), exact(c.apex.X)),
		proofbound.BoundedSub(exact(v.Y), exact(c.apex.Y)),
		proofbound.BoundedSub(exact(v.Z), exact(c.apex.Z)),
	}
	h := boundedDot(w, axis)
	var out coneVertex
	for i := range w {
		out.radial[i] = proofbound.BoundedSub(w[i], proofbound.BoundedMul(h, axis[i]))
	}
	out.fall = proofbound.BoundedMul(exact(c.sin), h)
	// The square root is correctly rounded, so one step up is above the true root.
	_, sq := proofbound.BoundedEnds(boundedDot(out.radial, out.radial))
	rho := proof.NextUp(math.Sqrt(sq))
	_, out.hi = proofbound.BoundedEnds(proofbound.BoundedSub(proofbound.BoundedMul(exact(c.cos), exact(rho)), out.fall))
	return out
}

func boundedDot(a, b [3]proofbound.BoundedScalar) proofbound.BoundedScalar {
	return proofbound.BoundedAdd(proofbound.BoundedAdd(
		proofbound.BoundedMul(a[0], b[0]), proofbound.BoundedMul(a[1], b[1])), proofbound.BoundedMul(a[2], b[2]))
}

// lower returns the smaller of lo and a lower bound of F over the piece of the facet with corners p. A piece whose own
// bound is below lo is read again in its parts, which gives a closer bound.
func (c tagCone) lower(p [3]coneVertex, piece conePiece, lo float64) float64 {
	least := c.tangentLower(p, piece.corners)
	if least >= lo {
		return lo
	}
	if len(piece.parts) == 0 {
		return least
	}
	for _, part := range piece.parts {
		lo = c.lower(p, part, lo)
	}
	return lo
}

// tangentLower is a lower bound of F over one piece of the facet with corners p. There |r| ≥ e·r for every e no longer
// than one, so F is at least c·(e·r) − s·(w·a), which is linear in the point. That form's least value over the piece
// is at a corner of it, and its value there is the weighted mean of its values at p. e points along r at the piece's
// centre, where the two agree. The bound is −∞ when no such e is found.
func (c tagCone) tangentLower(p [3]coneVertex, corners [3][3]float64) float64 {
	var r r3.Vec
	for _, weights := range corners {
		for k, weight := range weights {
			q := p[k].radial
			r = r.Add(r3.Vec{X: q[0].Value, Y: q[1].Value, Z: q[2].Value}.Scale(weight))
		}
	}
	var e [3]proofbound.BoundedScalar
	if l := r.Len(); l > 0 {
		// The shrink keeps e no longer than one after rounding, which the next check proves.
		r = r.Scale((1 - 0x1p-48) / l)
		e = [3]proofbound.BoundedScalar{{Value: r.X}, {Value: r.Y}, {Value: r.Z}}
	}
	if _, long := proofbound.BoundedEnds(boundedDot(e, e)); !(long <= 1) {
		return math.Inf(-1)
	}
	var at [3]proofbound.BoundedScalar
	for k := range at {
		at[k] = proofbound.BoundedSub(
			proofbound.BoundedMul(proofbound.ExactScalar(c.cos), boundedDot(e, p[k].radial)), p[k].fall)
	}
	lo := math.Inf(1)
	for _, weights := range corners {
		least, _ := proofbound.BoundedEnds(boundedDot(at, [3]proofbound.BoundedScalar{
			{Value: weights[0]}, {Value: weights[1]}, {Value: weights[2]}}))
		lo = min(lo, least)
	}
	return lo
}

// coneRangeOf encloses F over the named facets. F is convex, so its largest value on a facet is at a corner.
func coneRangeOf(budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int, facets []int, c tagCone) (coneRange, error) {
	out := coneRange{lo: math.Inf(1), hi: math.Inf(-1)}
	read := make(map[int]coneVertex, len(facets))
	for _, t := range facets {
		if err := budget.Step(); err != nil {
			return coneRange{}, err
		}
		var p [3]coneVertex
		for k, v := range tris[t] {
			q, ok := read[v]
			if !ok {
				q = c.vertex(verts[v])
				read[v] = q
			}
			p[k] = q
			out.hi = max(out.hi, q.hi)
		}
		out.lo = c.lower(p, wholeFacet, out.lo)
	}
	return out, nil
}
