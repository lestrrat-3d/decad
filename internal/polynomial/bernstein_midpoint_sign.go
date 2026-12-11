package polynomial

import "math/big"

// BernsteinNoInteriorZero proves by midpoint subdivision that the polynomial
// has no zero on the open interval, with specified endpoint zeros allowed.
func BernsteinNoInteriorZero(row []*big.Rat, allowStart, allowEnd bool, remaining int) bool {
	if verdict, done := bernsteinZeroVerdict(row, allowStart, allowEnd, remaining); done {
		return verdict
	}
	nums, _ := bernsteinIntegerRow(row)
	return splitBernsteinZeroProof(nums, allowStart, allowEnd, remaining)
}

func bernsteinZeroVerdict[T interface{ Sign() int }](row []T, allowStart, allowEnd bool, remaining int) (bool, bool) {
	if row[0].Sign() == 0 && !allowStart || row[len(row)-1].Sign() == 0 && !allowEnd {
		return false, true
	}
	var positive, negative bool
	for _, coefficient := range row {
		sign := coefficient.Sign()
		positive = positive || sign > 0
		negative = negative || sign < 0
	}
	if positive != negative {
		return true, true
	}
	return false, remaining <= 0
}

func proveIntegerBernsteinNonzero(row []*big.Int, allowStart, allowEnd bool, remaining int) bool {
	if verdict, done := bernsteinZeroVerdict(row, allowStart, allowEnd, remaining); done {
		return verdict
	}
	return splitBernsteinZeroProof(row, allowStart, allowEnd, remaining)
}

func splitBernsteinZeroProof(work []*big.Int, allowStart, allowEnd bool, remaining int) bool {
	degree := len(work) - 1
	left, right := make([]*big.Int, len(work)), make([]*big.Int, len(work))
	// The integer triangle adds adjacent entries. A level's entries are
	// scaled by 2^level, so shifting each child entry to 2^degree puts the
	// whole child over one positive scale and preserves every sign.
	for level := 0; level <= degree; level++ {
		width := degree - level
		left[level] = new(big.Int).Lsh(work[0], uint(width))
		right[width] = new(big.Int).Lsh(work[width], uint(width))
		for i := range width {
			work[i].Add(work[i], work[i+1])
		}
	}
	return proveIntegerBernsteinNonzero(left, allowStart, false, remaining-1) &&
		proveIntegerBernsteinNonzero(right, false, allowEnd, remaining-1)
}
