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
		boundedSub(exact(v.X), exact(c.apex.X)),
		boundedSub(exact(v.Y), exact(c.apex.Y)),
		boundedSub(exact(v.Z), exact(c.apex.Z)),
	}
	h := boundedDot(w, axis)
	var out coneVertex
	for i := range w {
		out.radial[i] = boundedSub(w[i], boundedMul(h, axis[i]))
	}
	out.fall = boundedMul(exact(c.sin), h)
	// The square root is correctly rounded, so one step up is above the true root.
	_, sq := boundedEnds(boundedDot(out.radial, out.radial))
	rho := proof.NextUp(math.Sqrt(sq))
	_, out.hi = boundedEnds(boundedSub(boundedMul(exact(c.cos), exact(rho)), out.fall))
	return out
}

func boundedDot(a, b [3]proofbound.BoundedScalar) proofbound.BoundedScalar {
	return boundedAdd(boundedAdd(
		boundedMul(a[0], b[0]), boundedMul(a[1], b[1])), boundedMul(a[2], b[2]))
}

// lower returns the smaller of lo and a lower bound of F over the piece of the facet with corners p. A piece whose own
// bound is below lo is read again in its parts, which gives a closer bound.
func (c tagCone) lower(p *[3]coneVertex, piece *conePiece, lo float64) float64 {
	least := c.tangentLower(p, &piece.corners)
	if least >= lo {
		return lo
	}
	if len(piece.parts) == 0 {
		return least
	}
	for i := range piece.parts {
		lo = c.lower(p, &piece.parts[i], lo)
	}
	return lo
}

// tangentLower is a lower bound of F over one piece of the facet with corners p. There |r| ≥ e·r for every e no longer
// than one, so F is at least c·(e·r) − s·(w·a), which is linear in the point. That form's least value over the piece
// is at a corner of it, and its value there is the weighted mean of its values at p. e points along r at the piece's
// centre, where the two agree. The bound is −∞ when no such e is found.
func (c tagCone) tangentLower(p *[3]coneVertex, corners *[3][3]float64) float64 {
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
	if _, long := boundedEnds(boundedDot(e, e)); !(long <= 1) {
		return math.Inf(-1)
	}
	var at [3]proofbound.BoundedScalar
	for k := range at {
		at[k] = boundedSub(
			boundedMul(proofbound.ExactScalar(c.cos), boundedDot(e, p[k].radial)), p[k].fall)
	}
	lo := math.Inf(1)
	for _, weights := range corners {
		least, _ := boundedEnds(boundedDot(at, [3]proofbound.BoundedScalar{
			{Value: weights[0]}, {Value: weights[1]}, {Value: weights[2]}}))
		lo = min(lo, least)
	}
	return lo
}

// coneRangeOf encloses F over the named facets. F is convex, so its largest value on a facet is at a corner. The lower
// end costs far more to read than the upper one, so a caller that needs only the upper end passes a false wantLo, and
// the range then has no lower end.
func coneRangeOf(budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int, facets []int, c tagCone,
	wantLo bool) (coneRange, error) {
	out := coneRange{lo: math.Inf(-1), hi: math.Inf(-1)}
	if wantLo {
		out.lo = math.Inf(1)
	}
	// at is one more than a vertex's place in read, and zero for a vertex not read yet.
	at := make([]int32, len(verts))
	read := make([]coneVertex, 0, len(facets))
	for _, t := range facets {
		if err := budget.Step(); err != nil {
			return coneRange{}, err
		}
		var p [3]coneVertex
		for k, v := range tris[t] {
			if at[v] == 0 {
				read = append(read, c.vertex(verts[v]))
				at[v] = int32(len(read))
			}
			p[k] = read[at[v]-1]
			out.hi = max(out.hi, p[k].hi)
		}
		if wantLo {
			out.lo = c.lower(&p, &wholeFacet, out.lo)
		}
	}
	return out, nil
}
