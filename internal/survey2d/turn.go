package survey2d

import "math"

// JunctionTol is the sine of the largest turn a junction of two walks reads as
// tangent. A walk's tangents carry the rounding of its trigonometry and of its
// recorded ends, so the sign of a smaller turn says nothing about the profile.
const JunctionTol = 1e-9

// LeftTurn reads a junction from the cross and dot of its incoming and outgoing
// tangents and the product of their lengths (agent-docs/evaluator-design.md §3).
// convex reports a left turn and tangent a junction that turns neither way,
// where convex is false. It is a selector reading and admits nothing.
func LeftTurn(cross, dot, scale float64) (convex, tangent bool) {
	if dot > 0 && math.Abs(cross) <= JunctionTol*scale {
		return false, true
	}
	return cross > 0, false
}

// TurnsLeft is LeftTurn of the tangent (au, av) coming into a junction and the
// tangent (bu, bv) leaving it.
func TurnsLeft(au, av, bu, bv float64) (convex, tangent bool) {
	return LeftTurn(au*bv-av*bu, au*bu+av*bv, math.Hypot(au, av)*math.Hypot(bu, bv))
}
