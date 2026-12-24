package meshbool

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
)

type cornerChargeKey struct{}

// ThreadWalls names the exact surface of each wall of a thread's groove by the role the wall was built under. The role
// stays with every piece of the wall that a Boolean keeps.
type ThreadWalls map[provenance.Ref]surfacegeom.Screw

// WithCornerCharge asks the mesh Booleans under ctx to charge a corner of the rim for how far it can slide along the
// crossing line (agent-docs/thread-design.md §1.1), reading walls for the groove's own surfaces. Without it a corner states
// its segments' own bound.
func WithCornerCharge(ctx context.Context, walls ThreadWalls) context.Context {
	return context.WithValue(ctx, cornerChargeKey{}, walls)
}

// ChargedCorners returns the walls WithCornerCharge gave ctx, and false for a context without it.
func ChargedCorners(ctx context.Context) (ThreadWalls, bool) {
	walls, ok := ctx.Value(cornerChargeKey{}).(ThreadWalls)
	return walls, ok
}

const (
	// cornerSlack covers the rounding of float directions and distances, relative to 1 and to the largest coordinate.
	cornerSlack = 0x1p-44
	// minCornerDet is the least volume the normals of three facets may span for floats to place the point they share.
	minCornerDet = 0x1p-40
)

// rimCorner is a point where rim segments end, with the facets of each operand that cross there.
type rimCorner struct {
	at     r3.Vec
	facets [2][]int
}

func (c *rimCorner) add(at proof.Xpt, i, j int) {
	c.at = at.Vec()
	for k, f := range [2]int{i, j} {
		if !slices.Contains(c.facets[k], f) {
			c.facets[k] = append(c.facets[k], f)
		}
	}
}

// bound is how far from the corner the true pieces of three of its facets can meet: two on different source faces of one
// operand and one of the other. Each true piece lies within its slab of its facet's plane, so the three meet in the box
// their slabs cut out, and on their true surfaces where those are known. It is 0 where the rim runs on between the same two
// source faces. A bound of enough or less is not made
// smaller.
func (c *rimCorner) bound(ma, mb *BoolMesh, enough float64) float64 {
	far := 0.0
	bms := [2]*BoolMesh{ma, mb}
	for k, m := range bms {
		other := bms[1-k]
		for i, f := range c.facets[k] {
			for _, g := range c.facets[k][i+1:] {
				if m.Src[f] == m.Src[g] {
					continue
				}
				for _, z := range c.facets[1-k] {
					far = max(far, slabsMeet(c.at, [3]*BoolMesh{m, m, other}, [3]int{f, g, z}, max(far, enough)))
				}
			}
		}
	}
	return far
}

// maxCornerRounds bounds how often slabsMeet takes thinner slabs for a smaller reach.
const maxCornerRounds = 8

// slabsMeet is how far from at a point on the true pieces of three facets can lie. The pieces
// lie within their facets' bounds of the facets, which bounds the reach, and within the slabs of the facets' planes, which
// bounds it closely unless the planes are nearly parallel. Within a small reach a true surface lies
// in a much thinner slab about its tangent plane (tangentSlab), so the same step is taken again until it gains little.
func slabsMeet(at r3.Vec, bms [3]*BoolMesh, facets [3]int, enough float64) float64 {
	var held [3]slab
	slack := 4 * cornerSlack * coordinateSize(at)
	reach := math.Inf(1)
	for k, f := range facets {
		extent := 0.0
		for _, v := range TriCorners(bms[k], f) {
			extent = max(extent, v.Sub(at).Len())
		}
		reach = min(reach, proofbound.AbsSumUpper(extent, bms[k].FacetBound[f], slack))
	}
	for k, f := range facets {
		unit, ok := bms[k].Norms[f].Vec().Normalize()
		if !ok {
			return reach
		}
		// The held corner lies on the facet, so its height over the facet's plane is rounding.
		held[k] = slab{normal: unit, half: proofbound.AbsSumUpper(bms[k].Slab(f), slack, math.Abs(unit.Dot(TriCorners(bms[k], f)[0].Sub(at))))}
	}
	if within, ok := slabReach(held); ok {
		reach = min(reach, within)
	}
	for range maxCornerRounds {
		if !(reach > enough) || proofbound.IsNonFinite(reach) {
			break
		}
		thin := held
		for k, f := range facets {
			if s, ok := bms[k].tangentSlab(f, at, reach); ok && s.half < thin[k].half {
				thin[k] = s
			}
		}
		next, ok := slabReach(thin)
		if !ok || !(next < reach*(1-0x1p-4)) {
			break
		}
		reach = next
	}
	return reach
}

// slabReach is how far from the origin a point in all three slabs can lie. It reports false where their normals span too
// little volume for floats to place such a point.
func slabReach(s [3]slab) (float64, bool) {
	cross := [3]r3.Vec{s[1].normal.Cross(s[2].normal), s[2].normal.Cross(s[0].normal), s[0].normal.Cross(s[1].normal)}
	signed := s[0].normal.Dot(cross[0])
	det := math.Abs(signed) - cornerSlack
	if det <= minCornerDet {
		return math.Inf(1), false
	}
	var center r3.Vec
	sum := 0.0
	for k := range s {
		center = center.Add(cross[k].Scale(math.Copysign(1, signed) * s[k].height))
		sum = proofbound.AbsSumUpper(sum, s[k].half, s[k].height)
	}
	far := 0.0
	for _, x := range [2]float64{1, -1} {
		for _, y := range [2]float64{1, -1} {
			for _, z := range [2]float64{1, -1} {
				far = max(far, center.Add(cross[0].Scale(x*s[0].half)).Add(cross[1].Scale(y*s[1].half)).Add(cross[2].Scale(z*s[2].half)).Len())
			}
		}
	}
	return proofbound.DivUpper(proofbound.AbsSumUpper(far, proofbound.ProductUpper(4*cornerSlack, sum)), det), true
}
