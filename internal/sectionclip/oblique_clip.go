package sectionclip

import (
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
)

// SectionRatPoint is an exact rational point or vector in plane-local
// coordinates.
type SectionRatPoint struct {
	U, V *big.Rat
}

// SectionRatAdd returns a+b as a new value.
func SectionRatAdd(a, b *big.Rat) *big.Rat { return new(big.Rat).Add(a, b) }

// SectionRatSub returns a-b as a new value.
func SectionRatSub(a, b *big.Rat) *big.Rat { return new(big.Rat).Sub(a, b) }

// SectionRatMul returns a*b as a new value.
func SectionRatMul(a, b *big.Rat) *big.Rat { return new(big.Rat).Mul(a, b) }

// SectionRatQuo returns a/b as a new value.
func SectionRatQuo(a, b *big.Rat) *big.Rat { return new(big.Rat).Quo(a, b) }

// SectionRatCross returns the 2D cross product a.U*b.V-a.V*b.U.
func SectionRatCross(a, b SectionRatPoint) *big.Rat {
	return SectionRatSub(SectionRatMul(a.U, b.V), SectionRatMul(a.V, b.U))
}

// SectionRatVector returns b-a.
func SectionRatVector(a, b SectionRatPoint) SectionRatPoint {
	return SectionRatPoint{SectionRatSub(b.U, a.U), SectionRatSub(b.V, a.V)}
}

// SectionMatchedConvex reports whether the rounded loop has the same vertex
// count as the exact source polygon and every loop on the straight way from the
// source to the rounded loop, both included, is strictly convex and runs
// counter-clockwise. It reads each corner once. A loop is such a polygon where it
// turns left at every corner and its edges go round once. On the way the cross
// product of the edges at a corner is (1-s)²A + s(1-s)M + s²B, with A and B those
// of the two loops and M their mixed term, so it stays positive where the three
// are. No edge then vanishes and no corner turns by a half turn, so the number of
// rounds stays that of the source.
func SectionMatchedConvex(source []SectionRatPoint, rounded []planePoint) bool {
	n := len(source)
	if n < 3 || n != len(rounded) {
		return false
	}
	edges, moved := make([]SectionRatPoint, n), make([]SectionRatPoint, n)
	proxy := make([]SectionRatPoint, n)
	for i, point := range rounded {
		proxy[i] = SectionRatPoint{proofarith.FloatRat(point.U), proofarith.FloatRat(point.V)}
	}
	for i := range source {
		next := (i + 1) % n
		edges[i], moved[i] = SectionRatVector(source[i], source[next]), SectionRatVector(proxy[i], proxy[next])
	}
	rounds := 0
	for i, a0 := range edges {
		next := (i + 1) % n
		a1, b0, b1 := moved[i], edges[next], moved[next]
		if SectionRatCross(a0, b0).Sign() <= 0 || SectionRatCross(a1, b1).Sign() <= 0 ||
			SectionRatAdd(SectionRatCross(a0, b1), SectionRatCross(a1, b0)).Sign() <= 0 {
			return false
		}
		// Each turn is left and below a half turn, so one round passes the direction of +U once.
		if !sectionPointsUp(a0) && sectionPointsUp(b0) {
			rounds++
		}
	}
	return rounds == 1
}

// sectionPointsUp reports whether v's angle from +U lies in [0, π).
func sectionPointsUp(v SectionRatPoint) bool {
	return v.V.Sign() > 0 || v.V.Sign() == 0 && v.U.Sign() > 0
}
