package meshbool

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// This file reads the neighbour faces whose rulings make a curved neighbour's outline edge readable in a flush plane
// (agent-docs/flush-contact-design.md §4.9).

// rulingAxis returns the exact direction every ruling of face g's true surface runs along when g is a cylinder of
// proven zero tilt: a Denoted revolve wall whose meridian runs all hold dρ exactly zero, along its axis leaf when that
// leaf is a point, or the Cylinder tag of an unplaced analytic body that states no retained tag, departure or
// displacement, whose tag is its surface (agent-docs/coplanar-contact-design.md §16.1), or the retained Cylinder tag
// of an unplaced mesh Boolean result that states no departure or displacement and no denoted patch, whose tag is
// likewise its true surface (agent-docs/faceted-source-retention-design.md E12).
func rulingAxis(g *topo.Face) ([3]*big.Rat, bool) {
	if g == nil {
		return [3]*big.Rat{}, false
	}
	if r := g.Denoted; r != nil {
		if !r.Valid || r.Circular || r.Cap || len(r.Runs) == 0 {
			return [3]*big.Rat{}, false
		}
		for _, run := range r.Runs {
			if !pointLeaf(run[1]) || run[1].Lo.Sign() != 0 {
				return [3]*big.Rat{}, false
			}
		}
		return pointVec(r.Basis[2])
	}
	tag, ok := g.Surface.(surfacegeom.Cylinder)
	if !ok || !analyticUnplaced(g) && !exactRetainedUnplaced(g) {
		return [3]*big.Rat{}, false
	}
	return nonZero(ratVec(tag.Axis))
}

// exactRetainedUnplaced reports whether face g is a retained face of an unplaced mesh Boolean result whose tag is its
// true surface: no tag departure, no axial or extent displacement, no denoted record. Its NormalBound then charges
// only the held facets' displacement, which says nothing about the true surface.
func exactRetainedUnplaced(g *topo.Face) bool {
	if !g.RetainedTag || g.Body == nil || g.Body.Payload == nil || g.Body.Payload.Transform() != r3.Identity() {
		return false
	}
	return g.TagDeparture == 0 && g.AxialDelta == 0 && g.ExtentDelta == 0 && g.Denoted == nil
}

// monotoneAxis returns the exact axis of face g when g is a Denoted revolve wall of one straight meridian run whose
// radius moves strictly one way (dρ excludes zero) and whose axis leaf is a point. A line parallel to that axis keeps
// the meridian radius fixed, so it meets the wall at most once.
func monotoneAxis(g *topo.Face) (r3.Vec, bool) {
	if g == nil || g.Denoted == nil {
		return r3.Vec{}, false
	}
	r := g.Denoted
	if !r.Valid || r.Circular || r.Cap || len(r.Runs) != 1 {
		return r3.Vec{}, false
	}
	drho := r.Runs[0][1]
	if drho.Lo == nil || drho.Hi == nil || drho.Lo.Sign()*drho.Hi.Sign() <= 0 {
		return r3.Vec{}, false
	}
	axis, ok := pointVec(r.Basis[2])
	if !ok {
		return r3.Vec{}, false
	}
	return ratVecFloat(axis)
}

// analyticUnplaced reports whether face g is an analytic face of an unplaced body whose tag is its surface: no retained
// tag, no stated departure or displacement, no denoted record.
func analyticUnplaced(g *topo.Face) bool {
	if g.Body == nil || g.Body.Payload == nil || g.Body.Payload.Transform() != r3.Identity() {
		return false
	}
	return !g.RetainedTag && g.TagDeparture == 0 && g.NormalBound == 0 && g.AxialDelta == 0 && g.Denoted == nil
}

// pointLeaf reports whether iv encloses exactly one rational.
func pointLeaf(iv proofbound.RatInterval) bool {
	return iv.Lo != nil && iv.Hi != nil && iv.Lo.Cmp(iv.Hi) == 0
}

// pointVec returns the vector iv encloses when every coordinate is a point and the vector is not zero.
func pointVec(iv proofbound.IvVec3) ([3]*big.Rat, bool) {
	var out [3]*big.Rat
	for i := range 3 {
		if !pointLeaf(iv[i]) {
			return out, false
		}
		out[i] = new(big.Rat).Set(iv[i].Lo)
	}
	return nonZero(out)
}

func nonZero(v [3]*big.Rat) ([3]*big.Rat, bool) {
	return v, v[0].Sign() != 0 || v[1].Sign() != 0 || v[2].Sign() != 0
}

// planeNormal is the exact normal of facet plane pl, the cross product of its edges.
func planeNormal(pl facetPlane) [3]*big.Rat {
	a := ratVec(pl.a)
	return ratCross(ratSub(ratVec(pl.b), a), ratSub(ratVec(pl.c), a))
}

// ratVecFloat returns v as floats when every coordinate is exactly one.
func ratVecFloat(v [3]*big.Rat) (r3.Vec, bool) {
	var out [3]float64
	for i, c := range v {
		f, exact := c.Float64()
		if !exact {
			return r3.Vec{}, false
		}
		out[i] = f
	}
	return r3.Vec{X: out[0], Y: out[1], Z: out[2]}, true
}
