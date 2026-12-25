package proof

import (
	"math"

	"github.com/lestrrat-3d/r3"
)

// CellHeightAtMost reads limits between these two. No product in its
// comparison then underflows or overflows.
const (
	cellHeightFloor = 0x1p-400
	cellHeightCeil  = 0x1p400
)

// CellHeightAtMost reports true only when the height bound of the cell with
// boundary a → b → c → d (proofbound.CellHeightOffsetUpper) is stated and is
// at most limit. False decides nothing, and the caller reads the bound itself.
// The error terms are proven in agent-docs/modify-design.md Part L §7.1
// "Height filter".
func CellHeightAtMost(limit float64, a, b, c, d r3.Vec) bool {
	if !(limit >= cellHeightFloor && limit <= cellHeightCeil) {
		return false
	}
	e, okE := exactEdge(b, a)
	f, okF := exactEdge(c, d)
	p, okP := exactEdge(d, a)
	q, okQ := exactEdge(c, b)
	m, okM := exactEdge(c, a)
	if !okE || !okF || !okP || !okQ || !okM {
		return false
	}
	size := max(maxAbs(e), maxAbs(f), maxAbs(p), maxAbs(q), maxAbs(m))
	size2 := size * size
	n := floatCross(e, p)
	turn := 0x1p-45 * size2 * size2
	if !(floatDot(n, floatCross(e, q)) > turn) || !(floatDot(n, floatCross(f, q)) > turn) ||
		!(floatDot(n, floatCross(f, p)) > turn) {
		return false
	}
	normal := math.Sqrt(floatDot(n, n)) - 0x1p-48*size2
	if !(normal > 0) {
		return false
	}
	return tripleAbsUpper(e, p, m) <= limit*normal*(1-0x1p-40)
}

// exactEdge is p − q, and whether every component is exact and in
// exactDifference's range.
func exactEdge(p, q r3.Vec) (r3.Vec, bool) {
	v := p.Sub(q)
	return v, exactDifference(p.X, q.X, v.X) && exactDifference(p.Y, q.Y, v.Y) && exactDifference(p.Z, q.Z, v.Z)
}

func maxAbs(v r3.Vec) float64 { return max(Abs(v.X), Abs(v.Y), Abs(v.Z)) }

// floatCross and floatDot round every product by itself, so no compiler fuses
// one into the addition that follows.
func floatCross(x, y r3.Vec) r3.Vec {
	return r3.Vec{
		X: float64(x.Y*y.Z) - float64(x.Z*y.Y),
		Y: float64(x.Z*y.X) - float64(x.X*y.Z),
		Z: float64(x.X*y.Y) - float64(x.Y*y.X),
	}
}

func floatDot(x, y r3.Vec) float64 {
	return float64(x.X*y.X) + float64(x.Y*y.Y) + float64(x.Z*y.Z)
}

// tripleAbsUpper is |det[x, y, z]| from orientSignSum2's compensated sum plus
// that sum's error term, for differences exactEdge admitted. It lies below the
// exact magnitude by a relative 2^-50 at most.
func tripleAbsUpper(x, y, z r3.Vec) float64 {
	var pi, sigma, mag float64
	for _, term := range [...][3]float64{
		{x.X, y.Y, z.Z}, {x.Y, y.Z, z.X}, {x.Z, y.X, z.Y},
		{-x.X, y.Z, z.Y}, {-x.Y, y.X, z.Z}, {-x.Z, y.Y, z.X},
	} {
		hi, lo, tailHi, tailLo := tripleComponents(term[0], term[1], term[2])
		pi, sigma = sum2Step(pi, sigma, hi)
		pi, sigma = sum2Step(pi, sigma, lo)
		pi, sigma = sum2Step(pi, sigma, tailHi)
		pi, sigma = sum2Step(pi, sigma, tailLo)
		mag += Abs(hi)
	}
	return Abs(pi+sigma) + 0x1p-96*mag
}
