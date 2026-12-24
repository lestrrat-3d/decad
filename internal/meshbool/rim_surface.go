package meshbool

import (
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

const (
	// maxGraphSteps bounds the search for the direction graphBound reads the two operands along.
	maxGraphSteps = 256
	// maxGraphReads is how many times graphBound widens the window it reads before it gives up.
	maxGraphReads = 4
)

// CornerSurface is what the mesh pass found about the surface near the corners of the rim. A corner's own bound says how
// far the true corner may lie from it. Where that corner only slid along a crease, the two surfaces are much closer.
type CornerSurface struct {
	// Bound is how far apart the held and the true boundary lie at most along the rim.
	Bound float64
	// Rims holds the bound of each rim point settleRimCorners raised, as it was before, by its key.
	Rims map[string]float64
}

// before records the bound a rim point had before settleRimCorners raised it.
func (c *CornerSurface) before(key string, rim float64) {
	if c.Rims == nil {
		c.Rims = map[string]float64{}
	}
	if _, ok := c.Rims[key]; !ok {
		c.Rims[key] = rim
	}
}

// surfaceNear bounds how far apart the held and the true boundary lie along the rim, where worst is the largest bound of
// a segment's own line and raised the largest bound raisePassed gave a point. Away from the corners worst covers it. A true corner lies within its bound of the held one, so
// graphBound around each corner covers the rest.
func surfaceNear(pair [2]*cornerMesh, points []rimPoint, worst, raised float64) float64 {
	bound := worst
	for i := range points {
		p := &points[i]
		if !p.corner || p.rim <= worst {
			continue
		}
		slack := cornerSlack * largestCoordinate(p.at)
		around := proofbound.AbsSumUpper(p.moved, worst, 2*slack)
		near, ok := graphBound(pair, p.at, around, worst)
		if !ok {
			// raisePassed gives no point more than either of these for the corner.
			near = min(raised, proofbound.AbsSumUpper(around, p.moved))
		}
		bound = max(bound, near)
	}
	return bound
}

// graphBound bounds how far apart the boundaries of the held and the true result lie within around of at. It reads the
// facets as far out as a bound of guess needs, and farther where the bound comes out larger.
func graphBound(pair [2]*cornerMesh, at r3.Vec, around, guess float64) (float64, bool) {
	for range maxGraphReads {
		bound, ok := graphWithin(pair, at, proofbound.AbsSumUpper(around, guess, guess))
		if !ok {
			return 0, false
		}
		if bound <= guess {
			return bound, true
		}
		guess = bound
	}
	return 0, false
}

// graphWithin is graphBound for the facets within reach of at. Its bound holds as far from at as reach leaves twice the
// bound (agent-docs/faceted-vertex-bounds-design.md §3.2.3).
//
// Let u be a direction that every facet near at faces with n·u ≥ µ > 0, for the normals n that point out of the result.
// On a line along u each held operand then fills everything below one height, or for the tool of a Cut everything above
// it, and so does the result: its height is the larger of the two in a Union and the smaller in an Intersect or a Cut. A
// point more than δ/µ above or below an operand's height is more than δ from that operand's boundary, for δ the bound of
// its facets or of its whole surface (BoolMesh.Surface), so the true operand holds it exactly when the held one does. The result's true boundary therefore crosses
// the line within the larger of the two δ/µ of the held one, and nowhere else.
func graphWithin(pair [2]*cornerMesh, at r3.Vec, reach float64) (float64, bool) {
	var out [2][]r3.Vec
	var delta [2]float64
	for k, m := range pair {
		for _, f := range m.near(at, reach) {
			n, ok := m.bm.Norms[f].Vec().Normalize()
			if !ok {
				return 0, false
			}
			if k == 1 && m.op == OpCut {
				n = n.Scale(-1)
			}
			out[k] = append(out[k], n)
			delta[k] = max(delta[k], m.bm.FacetBound[f])
		}
		if own := m.bm.Surface; own > 0 {
			delta[k] = min(delta[k], own)
		}
	}
	if len(out[0]) == 0 || len(out[1]) == 0 {
		return 0, false
	}
	pair[0].spend(rimCornerWork * (len(out[0]) + len(out[1])))
	u, ok := graphDirection(out, delta)
	if !ok {
		return 0, false
	}
	bound := 0.0
	for k, normals := range out {
		least := math.Inf(1)
		for _, n := range normals {
			least = min(least, n.Dot(u))
		}
		if least -= cornerSlack; least <= 0 {
			return 0, false
		}
		bound = max(bound, proofbound.DivUpper(delta[k], least))
	}
	return proofbound.AbsSumUpper(bound, cornerSlack*largestCoordinate(at)), true
}

// graphDirection looks for the direction u that makes the larger of the two delta[k]/min(n·u) over the normals of out[k]
// small. It is the direction of the point nearest the origin in the hull of the vectors n/delta[k]. graphBound reads what
// the direction gives, so a poor one only costs tightness.
func graphDirection(out [2][]r3.Vec, delta [2]float64) (r3.Vec, bool) {
	largest := max(delta[0], delta[1])
	if !(largest > 0) {
		return r3.Vec{}, false
	}
	var weight [2]float64
	for k, d := range delta {
		// The normals of a much more exact operand only have to stay on the right side.
		weight[k] = largest / max(d, largest*0x1p-4)
	}
	x := out[0][0].Scale(weight[0])
	for range maxGraphSteps {
		var low r3.Vec
		least := math.Inf(1)
		for k, normals := range out {
			for _, n := range normals {
				if d := n.Dot(x) * weight[k]; d < least {
					least, low = d, n.Scale(weight[k])
				}
			}
		}
		way := x.Sub(low)
		if gap := x.Dot(way); !(gap > 0x1p-20*x.Dot(x)) {
			break
		}
		x = x.Sub(way.Scale(min(1, x.Dot(way)/way.Dot(way))))
	}
	return x.Normalize()
}

// surfaceBound bounds how far apart the boundary of the kept facets and the true boundary of the result lie, where the
// vertex bounds overstate it: at the corners of the rim, and on an operand that states a surface bound of its own
// (BoolMesh.Surface). It is 0 where neither applies. A vertex takes its bound of the kept facets otherwise.
func (bm *BoolMesh) surfaceBound(other *BoolMesh, kept []KeptFacet, rims map[string]float64) float64 {
	raised := bm.Corners.Rims
	own := [2]float64{bm.Surface, other.Surface}
	if len(raised) == 0 && (rims == nil || own == [2]float64{}) {
		return 0
	}
	bound := bm.Corners.Bound
	for i := range kept {
		f := &kept[i]
		side := own[0]
		if f.Second {
			side = own[1]
		}
		for k, beta := range f.Beta {
			if key := f.Keys[k]; key != "" {
				if rim, ok := raised[key]; ok {
					beta = rim
				} else if _, ok := rims[key]; rims != nil && !ok && side > 0 {
					beta = min(beta, side)
				}
			}
			bound = max(bound, beta)
		}
	}
	return bound
}
