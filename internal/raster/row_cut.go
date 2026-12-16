package raster

import "math"

// minCutPixels is the least number of pixels a row must have to test before a
// rowCut pays: finding the ends of the row takes about as long as testing nine
// to fifteen pixels.
const minCutPixels = 33

// rowCut finds for one row of a triangle's box the pixels that can lie in the
// triangle. A pixel it leaves out is one that the test of fillWide,
// markWide and blendWide rejects; the pixels it keeps still need that test.
//
// The test rejects a pixel when one of three weights, calculated in floats, is
// negative. Along a row the differences of the rows (b.y - py and the like) and
// the area do not change, so over these floats each weight is an exact straight
// line. Take X and Y as the sides of a box round the triangle and its pixels, at
// least 1. Times the area, the first two float weights are within 9u X Y of their
// lines and the third, 1 - wa - wb, within 23u X Y + 3u area, with u = 2^-53.
// rowCut calculates the lines at single pixels, with errors no larger. With
// clear = 64u (X Y + area) a value of at most -clear proves the line itself at
// or under -clear/2. A line that low at two pixels is so at each one between
// them, and there the test's own weight, its error being smaller than that, is
// negative. Fused products round once less, so this holds for them as well.
type rowCut struct {
	a, b, c screenVertex
	area    float64
	sign    float64 // of area
	clear   float64
	x0, x1  int
	usable  bool
}

// newRowCut prepares the cut for the triangle with the given area, as the pixel
// test calculates it, in the columns x0 to x1 and the rows y0 to y1. It is not
// usable where a value is not finite, or where a product could overflow or an
// area is so small that underflow counts.
func newRowCut(a, b, c screenVertex, area float64, x0, x1, y0, y1 int) rowCut {
	width := max(a.x, b.x, c.x, float64(x1)+0.5) - min(a.x, b.x, c.x, float64(x0)+0.5)
	height := max(a.y, b.y, c.y, float64(y1)+0.5) - min(a.y, b.y, c.y, float64(y0)+0.5)
	size := max(width, 1) * max(height, 1)
	cut := rowCut{a: a, b: b, c: c, area: area, sign: math.Copysign(1, area), x0: x0, x1: x1}
	cut.clear = 0x1p-47 * (size + math.Abs(area))
	cut.usable = size <= 0x1p1000 && size <= 0x1p40*math.Abs(area) && math.Abs(area) <= 0x1p1000
	return cut
}

// lines are the values of the three weights, times the size of the area, in
// column x of a row that lies ay, by and cy above the vertices.
func (r *rowCut) lines(x int, ay, by, cy float64) [3]float64 {
	px := float64(x) + 0.5
	ax, bx, cx := r.a.x-px, r.b.x-px, r.c.x-px
	wa := bx*cy - by*cx
	wb := cx*ay - cy*ax
	return [3]float64{r.sign * wa, r.sign * wb, r.sign * (r.area - wa - wb)}
}

// row returns the first and the last column of row y that can lie in the
// triangle. The last is before the first where none can.
//
// Where one end is clear and the other just is not, both can be below zero and
// nearly equal. The line then crosses zero far outside the row, farther than an
// int can hold. So the distance to the crossing, which is never negative, is held
// to the row's length before it becomes an int. With that, and with first and last
// in the row, the column asked is always one from x0 to x1. It must be, because the
// errors clear allows for are proven only there.
func (r *rowCut) row(y int) (first, last int) {
	py := float64(y) + 0.5
	ay, by, cy := r.a.y-py, r.b.y-py, r.c.y-py
	left, right := r.lines(r.x0, ay, by, cy), r.lines(r.x1, ay, by, cy)
	first, last = r.x0, r.x1
	steps := float64(r.x1 - r.x0)
	for k := range left {
		outLeft, outRight := left[k] <= -r.clear, right[k] <= -r.clear
		switch {
		case outLeft && outRight:
			return r.x0, r.x0 - 1
		case outLeft:
			// The line crosses zero about here. One pixel back it should be clear; where it
			// is not, or the guess is wrong, nothing is cut.
			x := r.x0 + int(min(left[k]/(left[k]-right[k])*steps, steps)) - 1
			if x >= first && r.lines(x, ay, by, cy)[k] <= -r.clear {
				first = x + 1
			}
		case outRight:
			x := r.x1 - int(min(right[k]/(right[k]-left[k])*steps, steps)) + 1
			if x <= last && r.lines(x, ay, by, cy)[k] <= -r.clear {
				last = x - 1
			}
		}
	}
	return first, last
}
