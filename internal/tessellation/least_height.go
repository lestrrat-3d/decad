package tessellation

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proof"
)

// heightRound bounds the rounding of one triangle's cross product, relative to the sum of its two products' sizes.
const heightRound = 0x1p-50

// LeastHeight returns a lower bound on the height of every triangle, each read counter-clockwise. It is zero or less
// where a triangle is not proven to turn that way, and +Inf for no triangle. Coordinates and edge lengths must be of
// ordinary size, so that no product underflows or overflows.
func LeastHeight(pts []SectionPoint, tris [][3]int) float64 {
	least := math.Inf(1)
	for _, t := range tris {
		a, b, c := pts[t[0]], pts[t[1]], pts[t[2]]
		au, av := b.U-a.U, b.V-a.V
		bu, bv := c.U-a.U, c.V-a.V
		left, right := float64(au*bv), float64(av*bu)
		area := proof.NextDown(float64(left-right) - float64(heightRound*(math.Abs(left)+math.Abs(right))))
		longest := max(lengthAbove(a, b), lengthAbove(a, c), lengthAbove(b, c))
		height := proof.NextDown(area / longest)
		if !(height > 0) {
			return 0
		}
		least = min(least, height)
	}
	return least
}

// lengthAbove returns an upper bound on the distance from a to b. Every step is rounded up: math.Sqrt is correctly
// rounded, and math.Hypot states no bound.
func lengthAbove(a, b SectionPoint) float64 {
	u, v := proof.NextUp(math.Abs(b.U-a.U)), proof.NextUp(math.Abs(b.V-a.V))
	square := proof.NextUp(proof.NextUp(float64(u*u)) + proof.NextUp(float64(v*v)))
	return proof.NextUp(math.Sqrt(square))
}
