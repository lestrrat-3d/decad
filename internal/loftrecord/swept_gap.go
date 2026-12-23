package loftrecord

import (
	"maps"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// sweptWallGap reports whether a loft fillet's walls are one section curve swept
// along a translation, and if so bounds the difference between the areas of the
// ideal and recorded walls (agent-docs/loft-design.md §17).
//
// ConstructionPathGap says both ideal sections are one curve, and the recorded
// sections and the frame axes are compared here. Each wall of a section curve c
// is then swept along the placed offset d between the two origins, and its area
// is ∫|d × L c'| for the placed section map L, on any parameter. The integrand
// is a seminorm of c' that is at most sweepFactor·|c'|, so sweepFactor times the
// path gap bounds the difference, also where L stretches one direction more than
// another.
func sweptWallGap(pl Payload) (float64, bool) {
	if len(pl.ConstructionPathGap) == 0 || pl.RetainTwistAreaCells ||
		pl.Frame0.U() != pl.Frame1.U() || pl.Frame0.V() != pl.Frame1.V() ||
		!sectionrecord.IdenticalRecord(pl.Profile0, pl.Profile1) {
		return 0, false
	}
	for _, changed := range []map[int]float64{pl.ConstructionArcUpper, pl.ConstructionLengthExtra} {
		for segment := range changed {
			if _, ok := pl.ConstructionPathGap[segment]; !ok {
				return 0, false
			}
		}
	}
	total := 0.0
	for _, segment := range slices.Sorted(maps.Keys(pl.ConstructionPathGap)) {
		total = proofbound.AbsSumUpper(total, pl.ConstructionPathGap[segment])
	}
	factor, ok := sweepFactor(pl.Frame0, pl.Frame1.Origin(), pl.Xform)
	if !ok {
		return 0, false
	}
	gap := proofbound.ProductUpper(factor, total)
	if proofbound.IsNonFinite(gap) {
		return 0, false
	}
	return gap, true
}

// sweepFactor bounds |d × L v| / |v| over plane vectors v, where L is the section
// map of frame under xform and d is xform's image of end minus frame's origin.
func sweepFactor(frame r3.Frame, end r3.Vec, xform r3.Transform) (float64, bool) {
	l, err := massmoment.PlaneMap(frame, xform)
	if err != nil {
		return 0, false
	}
	basis, err := massmoment.PlacementRotation(xform)
	if err != nil {
		return 0, false
	}
	from, okFrom := massmoment.ExactVec(frame.Origin())
	to, okTo := massmoment.ExactVec(end)
	if !okFrom || !okTo {
		return 0, false
	}
	var d, u, v [3]*big.Rat
	for i := range 3 {
		d[i] = new(big.Rat)
		for k := range 3 {
			d[i].Add(d[i], proofbound.RatMul(basis[i][k], new(big.Rat).Sub(to[k], from[k])))
		}
		u[i], v[i] = l[i][0], l[i][1]
	}
	factor := crossFactor(d, u, v)
	return factor, !proofbound.IsNonFinite(factor)
}

// crossFactor bounds |d × (x·u + y·v)| / |(x, y)| over every (x, y). Its square
// is the larger eigenvalue of the matrix [p q; q r] with p = |d × u|²,
// q = (d × u)·(d × v) and r = |d × v|², at most max(p, r) + |q|.
func crossFactor(d, u, v [3]*big.Rat) float64 {
	dot := func(a, b [3]*big.Rat) *big.Rat {
		return proofbound.RatAdd(proofbound.RatMul(a[0], b[0]), proofbound.RatMul(a[1], b[1]), proofbound.RatMul(a[2], b[2]))
	}
	dd := dot(d, d)
	// (d × a)·(d × b) = (d·d)(a·b) − (d·a)(d·b).
	product := func(a, b [3]*big.Rat) *big.Rat {
		return new(big.Rat).Sub(proofbound.RatMul(dd, dot(a, b)), proofbound.RatMul(dot(d, a), dot(d, b)))
	}
	q := product(u, v)
	return proofbound.RatSqrtUp(new(big.Rat).Add(proofbound.RatMax(product(u, u), product(v, v)), q.Abs(q)))
}
