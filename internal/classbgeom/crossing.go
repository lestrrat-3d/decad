package classbgeom

import (
	"math"
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/units"
)

// CrossingOffsetUpper is a proven upper bound on the distance from a keyed
// vertex to the exact crossing it names (agent-docs/prism-boolean-design.md Part G §5,
// §10): the crossing of a cylinder, whose section is seg, with a plane along
// its axis. Read in the plane across the axis, the vertex sits on the plane's
// trace at its exact level along, at the free coordinate free; the crossing
// on the vertex's side of the centre sits at
// centerFree ± √(R² − (along − centerAlong)²) on that trace. The vertex is
// that far from the crossing:
//
//	| |free − centerFree| − √b |  =  |a² − b| / (a + √b),
//
// with a = |free − centerFree| and b = R² − (along − centerAlong)², both
// exact rationals over the recorded floats, and √b replaced by its value
// rounded down (proofbound.RatSqrtDown), which only enlarges the quotient. R²
// is a circle's recorded radius squared, or an arc's squared distance from
// its centre to its Start, the radius it denotes.
//
// The scene that cut the trace placed the vertex through a recorded cut
// parameter, and that parameter is no closer to the crossing than the float
// arithmetic of the coordinates allows, so far from the plane origin the
// vertex sits about ulp(|free|) away whatever the trace's length. Every face
// pinned at the vertex inherits that distance, so it is the vertex's
// displacement. A trace that misses the cylinder (b < 0) or a bound that
// cannot be stated answers +Inf, which the caller refuses on.
func CrossingOffsetUpper(seg sectionrecord.CurveSegment, free, centerFree, along, centerAlong float64) float64 {
	r2, ok := radiusSquared(seg)
	if !ok {
		return math.Inf(1)
	}
	a := exactDelta(free, centerFree)
	h := exactDelta(along, centerAlong)
	if a == nil || h == nil {
		return math.Inf(1)
	}
	a.Abs(a)
	b := new(big.Rat).Sub(r2, new(big.Rat).Mul(h, h))
	if b.Sign() < 0 {
		return math.Inf(1)
	}
	num := new(big.Rat).Sub(new(big.Rat).Mul(a, a), b)
	if num.Sign() == 0 {
		return 0
	}
	num.Abs(num)
	root := proofarith.FloatRat(proofbound.RatSqrtDown(b))
	if root == nil {
		return math.Inf(1)
	}
	den := new(big.Rat).Add(a, root)
	if den.Sign() <= 0 {
		return math.Inf(1)
	}
	up := proofbound.RatFloatUp(num.Quo(num, den))
	if proofbound.IsNonFinite(up) {
		return math.Inf(1)
	}
	return up
}

// movedCrossingUpper bounds how far the crossing CrossingOffsetUpper reads may
// lie from the crossing of the same plane with a cylinder whose every point is
// within moved of the matching point of this one
// (agent-docs/prism-boolean-design.md Part G §3 "Revolved shaft as a prism"). The
// moved crossing is the image of a point whose level along is within moved of
// the plane's. That point is on the circle, so with h = |along − centerAlong| and
// b = R² − h² its free coordinate is within moved·(2h + moved)/√b of the
// recorded crossing's, and the image adds one moved. Along the plane's normal
// the two crossings agree. A sum that reaches √b does not prove that the moved
// cylinder still crosses the plane, and answers +Inf.
func movedCrossingUpper(seg sectionrecord.CurveSegment, along, centerAlong, moved float64) float64 {
	if moved == 0 {
		return 0
	}
	r2, ok := radiusSquared(seg)
	h, d := exactDelta(along, centerAlong), proofarith.FloatRat(moved)
	if !ok || h == nil || d == nil {
		return math.Inf(1)
	}
	b := new(big.Rat).Sub(r2, new(big.Rat).Mul(h, h))
	if b.Sign() <= 0 {
		return math.Inf(1)
	}
	root := proofarith.FloatRat(proofbound.RatSqrtDown(b))
	if root == nil || root.Sign() <= 0 {
		return math.Inf(1)
	}
	h.Abs(h)
	sum := new(big.Rat).Add(h, h)
	sum.Mul(sum.Add(sum, d), d)
	sum.Add(sum.Quo(sum, root), d)
	if sum.Cmp(root) >= 0 {
		return math.Inf(1)
	}
	return proofbound.RatFloatUp(sum)
}

// radiusSquared is the exact squared radius a circular section segment
// denotes.
func radiusSquared(seg sectionrecord.CurveSegment) (*big.Rat, bool) {
	switch s := seg.(type) {
	case sectionrecord.CircleSeg:
		r, err := s.Radius.In(units.Millimeter)
		if err != nil {
			return nil, false
		}
		rr := proofarith.FloatRat(r)
		if rr == nil {
			return nil, false
		}
		return rr.Mul(rr, rr), true
	case sectionrecord.ArcSeg:
		du := exactDelta(s.Start.U, s.Center.U)
		dv := exactDelta(s.Start.V, s.Center.V)
		if du == nil || dv == nil {
			return nil, false
		}
		return du.Add(du.Mul(du, du), new(big.Rat).Mul(dv, dv)), true
	default:
		return nil, false
	}
}

// exactDelta is a − b over exact rationals, or nil where either is not
// finite.
func exactDelta(a, b float64) *big.Rat {
	ra, rb := proofarith.FloatRat(a), proofarith.FloatRat(b)
	if ra == nil || rb == nil {
		return nil
	}
	return ra.Sub(ra, rb)
}
