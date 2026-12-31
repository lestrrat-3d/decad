package boredshaft

import (
	"math"
	"sync"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// mouthLength encloses the length of one mouth of c in a shaft whose radius R encloses; both mouths have it. With
// x = r·cos t a mouth's point is x along Normal, y = ±sqrt(r² − x²) across and (±chord + y·Cos)/Sin along the bore,
// chord = sqrt(R² − (e + x)²). Those directions are orthonormal, so its speed over x is
// sqrt(r² + ((±(e + x)·y/chord + x·Cos)/Sin)²)/|y|, summed over both signs of y.
//
// The enclosure holds both errors: the quadrature's Taylor remainder, and the widths of R, Radius, Offset, Sin and Cos,
// which place widened by the held centres, the frames' defects and the arithmetic's rounding. ok is false where it
// comes out unbounded.
func mouthLength(R iv, c Cut) (iv, bool) {
	inverse, ok := intervaljet.Point(1).Div(c.Sin)
	if !ok {
		return iv{}, false
	}
	square, offset := seriesConst(c.Radius.Sq()), seriesConst(c.Offset)
	proven := true
	// hypot is sqrt(r² + a²). The square of a's value is read as a square, which is never below zero.
	hypot := func(a series) series {
		aa := a.Mul(a)
		aa[0] = a[0].Sq()
		out, ok := square.Add(aa).Sqrt()
		proven = proven && ok
		return out
	}
	sums, ok := c.sum(R, func(q quad) [4]series {
		across, ok := offset.Add(q.x).Mul(q.half).Div(q.chord)
		proven = proven && ok
		lean := q.x.Scale(c.Cos)
		up, down := across.Add(lean).Scale(inverse), across.Sub(lean).Scale(inverse)
		return [4]series{q.angle.Mul(hypot(up).Add(hypot(down)))}
	})
	length := sums[0]
	return length, ok && proven && length.Lo > 0 && !math.IsInf(length.Hi, 1)
}

// laterLength is mouthLength computed at its first reading: it costs far more than the rest of a mouth's edge.
func laterLength(R iv, c Cut) func() (proofbound.BoundedScalar, bool) {
	read := sync.OnceValues(func() (iv, bool) { return mouthLength(R, c) })
	return func() (proofbound.BoundedScalar, bool) {
		length, ok := read()
		if !ok {
			return proofbound.BoundedScalar{}, false
		}
		return proofbound.MeasuredScalar(state(length)), true
	}
}
