package freeform

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// axisMomentCells is about how many cells AxisMomentBracket first reads over a
// whole chain, and axisMomentMinDepth the fewest halvings it gives one span.
// Where the enclosure is wider than axisMomentWidth of its value, it reads the
// chain again in cells of a quarter the size, at most axisMomentFiner times.
const (
	axisMomentCells    = 64
	axisMomentMinDepth = 2
	axisMomentWidth    = 0x1p-11
	axisMomentFiner    = 2
)

// axisCell is one Bézier piece: its control points, their distance from the
// axis, and bounds on how far each held number is from the exact one.
type axisCell struct {
	u, v, rho       []float64
	bound, rhoBound float64
}

// AxisMomentBracket encloses the integral of the distance from an axis over
// the arc length of a converted chain (agent-docs/spline-design.md §6.1.1). rho
// returns that distance at a plane-local point with its proven bound, and
// slope bounds its change for a unit step in both coordinates; the distance is
// affine in the point, and the chain lies on its non-negative side. It reports
// false where work cannot cover the first cells or float64 holds no enclosure.
func AxisMomentBracket(spans []BezierSpan, rho func(u, v float64) (float64, float64), slope float64, work *FreeformWork) (float64, float64, bool) {
	depth := axisMomentMinDepth
	for depth < 30 && len(spans)<<depth < axisMomentCells {
		depth++
	}
	lo, hi, ok := axisMomentAt(depth, spans, rho, slope, work)
	for range axisMomentFiner {
		if !ok || hi-lo <= axisMomentWidth*hi {
			break
		}
		depth += 2
		finerLo, finerHi, held := axisMomentAt(depth, spans, rho, slope, work)
		if !held {
			break
		}
		// Both enclose the integral, and so does what they share.
		lo, hi = math.Max(lo, finerLo), math.Min(hi, finerHi)
	}
	return lo, hi, ok
}

// axisMomentAt is AxisMomentBracket over 2^depth cells of each span.
func axisMomentAt(depth int, spans []BezierSpan, rho func(u, v float64) (float64, float64), slope float64, work *FreeformWork) (float64, float64, bool) {
	var frames [][2]axisCell
	lo, hi := 0.0, 0.0
	for _, span := range spans {
		n := len(span)
		if n < 2 || work.Step(CostMul(uint64(1)<<depth, CostMul(uint64(n), uint64(n)))) != nil {
			return 0, 0, false
		}
		cell := newAxisCell(n)
		for i, point := range span {
			cell.u[i], _ = point.U.Float64()
			cell.v[i], _ = point.V.Float64()
			cell.bound = math.Max(cell.bound, proofbound.AbsSumUpper(roundingOf(cell.u[i]), roundingOf(cell.v[i])))
			value, bound := rho(cell.u[i], cell.v[i])
			cell.rho[i], cell.rhoBound = value, math.Max(cell.rhoBound, bound)
		}
		cell.rhoBound = proofbound.AbsSumUpper(cell.rhoBound, proofbound.ProductUpper(cell.bound, slope))
		if len(frames) == 0 || len(frames[0][0].u) != n {
			frames = make([][2]axisCell, depth)
			for i := range frames {
				frames[i] = [2]axisCell{newAxisCell(n), newAxisCell(n)}
			}
		}
		spanLo, spanHi := cell.bracket(frames)
		lo, hi = below(lo+spanLo), above(hi+spanHi)
	}
	if proofbound.IsNonFinite(lo) || proofbound.IsNonFinite(hi) || lo < 0 || hi < lo {
		return 0, 0, false
	}
	return lo, hi, true
}

// roundingOf bounds the error of rounding a number to the held float x.
func roundingOf(x float64) float64 {
	return math.Nextafter(math.Abs(x)*proofbound.UnitRoundoff, math.Inf(1))
}

func below(x float64) float64 { return math.Nextafter(x, math.Inf(-1)) }
func above(x float64) float64 { return math.Nextafter(x, math.Inf(1)) }

// bracket sums the enclosures of the cell's 2^len(frames) pieces. frames holds
// the two halves of each level, which sibling pieces reuse.
func (c *axisCell) bracket(frames [][2]axisCell) (float64, float64) {
	if len(frames) == 0 {
		return c.moment()
	}
	left, right := &frames[0][0], &frames[0][1]
	c.halve(left, right)
	leftLo, leftHi := left.bracket(frames[1:])
	rightLo, rightHi := right.bracket(frames[1:])
	return below(leftLo + rightLo), above(leftHi + rightHi)
}

// halve splits the cell at t = 1/2 into left and right. Every new number is the
// mean of two held ones, taken at most len(u)-1 times over, and each mean adds
// one rounding of a number no larger than the largest control value.
func (c *axisCell) halve(left, right *axisCell) {
	left.bound = proofbound.AbsSumUpper(c.bound, halveValues(c.u, left.u, right.u), halveValues(c.v, left.v, right.v))
	left.rhoBound = proofbound.AbsSumUpper(c.rhoBound, halveValues(c.rho, left.rho, right.rho))
	right.bound, right.rhoBound = left.bound, left.rhoBound
}

// halveValues writes the control values of the two halves of in and returns a
// bound on the roundings any of them carries.
func halveValues(in, left, right []float64) float64 {
	largest := 0.0
	for i, value := range in {
		right[i] = value
		largest = math.Max(largest, math.Abs(value))
	}
	n := len(in)
	for round := range n {
		left[round] = right[0]
		for i := range n - 1 - round {
			right[i] = (right[i] + right[i+1]) / 2
		}
	}
	return proofbound.ProductUpper(2*float64(n), roundingOf(largest))
}

func newAxisCell(n int) axisCell {
	values := make([]float64, 3*n)
	return axisCell{u: values[:n:n], v: values[n : 2*n : 2*n], rho: values[2*n:]}
}

// moment encloses the integral over one cell P(t), 0 <= t <= 1, with chord
// vector D and degree n. The distance is the line between its end values plus
// a rest no larger than e, the largest distance of a control value from that
// line. The speed is |D| plus a rest no larger than d, the largest distance of
// a control vector of P' from D. The line's mean times the length, which lies
// between the chord and the control polygon, is then off by at most
// e·length + |rho(1)-rho(0)|·d/4, since the integral of |t-1/2| is 1/4.
//
// bound covers the sum of both coordinates' errors, so a distance of two held
// points is off by at most 2·bound besides its own rounding.
func (c *axisCell) moment() (float64, float64) {
	const unit = proofbound.UnitRoundoff
	last := len(c.u) - 1
	degree := float64(last)
	du, dv := c.u[last]-c.u[0], c.v[last]-c.v[0]
	chord := math.Hypot(du, dv)
	polygon, rest, bend, largest := 0.0, 0.0, 0.0, math.Abs(c.rho[last])
	step := (c.rho[last] - c.rho[0]) / degree
	for i := range last {
		legU, legV := c.u[i+1]-c.u[i], c.v[i+1]-c.v[i]
		polygon += math.Hypot(legU, legV)
		rest = math.Max(rest, math.Hypot(degree*legU-du, degree*legV-dv))
		bend = math.Max(bend, math.Abs(c.rho[i]-(c.rho[0]+float64(i)*step)))
		largest = math.Max(largest, math.Abs(c.rho[i]))
	}
	// Each allowance counts the operations above it with room to spare.
	chordLower := below(chord - proofbound.AbsSumUpper(4*c.bound, 8*unit*chord))
	lengthUpper := proofbound.AbsSumUpper(polygon, 4*degree*c.bound, (16+2*degree)*unit*polygon)
	rest = proofbound.AbsSumUpper(rest, 4*(degree+1)*c.bound, 32*unit*(degree*polygon+chord))
	bend = proofbound.AbsSumUpper(bend, 4*c.rhoBound, 32*unit*largest)
	rise := proofbound.AbsSumUpper(c.rho[last]-c.rho[0], 2*c.rhoBound, 4*unit*largest)
	mean := (c.rho[0] + c.rho[last]) / 2
	meanBound := proofbound.AbsSumUpper(c.rhoBound, 4*unit*largest)
	off := proofbound.AbsSumUpper(proofbound.ProductUpper(bend, lengthUpper), proofbound.ProductUpper(rise, rest)/4)
	lower := 0.0
	if meanLower := below(mean - meanBound); meanLower > 0 && chordLower > 0 {
		lower = below(meanLower * chordLower)
	}
	return below(lower - off), above(above(above(mean+meanBound)*lengthUpper) + off)
}
