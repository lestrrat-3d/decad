package tessellation

import "math"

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
		left, right := au*bv, av*bu
		area := float64(left) - float64(right) - heightRound*(math.Abs(left)+math.Abs(right))
		longest := max(math.Hypot(au, av), math.Hypot(bu, bv), math.Hypot(c.U-b.U, c.V-b.V))
		height := area / longest * (1 - heightRound)
		if !(height > 0) {
			return 0
		}
		least = min(least, height)
	}
	return least
}
