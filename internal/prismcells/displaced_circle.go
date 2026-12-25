package prismcells

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// CircleClear reports whether circle keeps clear of every segment of loop by
// more than displaced plus farHoleGap of their size, on whichever side of the
// loop it lies (agent-docs/prism-boolean-design.md Part G §3 "Displaced round
// prisms"). An arc counts as its whole circle. true is proven: separate boxes
// decide at a margin far above their rounding, and everything else is compared
// in exact fractions. false may be a near miss.
func CircleClear(budget *proofbound.WorkBudget, circle momentinput.CircleSeg, loop momentinput.LoopRecord, displaced float64) (bool, error) {
	box, ok, err := loopBox(budget, momentinput.LoopRecord{Segments: []momentinput.CurveSegment{circle}})
	if err != nil || !ok {
		return false, err
	}
	for _, segment := range loop.Segments {
		own, ok, err := loopBox(budget, momentinput.LoopRecord{Segments: []momentinput.CurveSegment{segment}})
		if err != nil || !ok {
			return false, err
		}
		if boxesApart(own, box, displaced) {
			continue
		}
		gap := proofbound.AbsSumUpper(displaced, farHoleGap*max(1, own.reach(), box.reach()))
		if !clearOfSegment(circle, segment, gap) {
			return false, nil
		}
	}
	return len(loop.Segments) != 0, nil
}

// clearOfSegment compares squared distances exactly. A value that is not finite
// has no fraction and answers false.
func clearOfSegment(circle momentinput.CircleSeg, segment momentinput.CurveSegment, gap float64) bool {
	own, ok := floatRats(circle.Center.U, circle.Center.V, circle.Radius.Base(), gap)
	if !ok {
		return false
	}
	c, r, g := own[:2], own[2].Abs(own[2]), own[3]
	switch s := segment.(type) {
	case momentinput.LineSeg:
		ends, ok := floatRats(s.Start.U, s.Start.V, s.End.U, s.End.V)
		reach := new(big.Rat).Add(r, g)
		return ok && segmentGap(c, ends[:2], ends[2:]).Cmp(reach.Mul(reach, reach)) > 0
	case momentinput.CircleSeg:
		other, ok := floatRats(s.Center.U, s.Center.V, s.Radius.Base())
		if !ok {
			return false
		}
		radius := other[2].Abs(other[2])
		return circlesClear(squaredGap(c, other[:2]), r, radius, radius, g)
	case momentinput.ArcSeg:
		other, ok := floatRats(s.Center.U, s.Center.V, s.Start.U, s.Start.V, s.End.U, s.End.V)
		if !ok {
			return false
		}
		a, b := squaredGap(other[2:4], other[:2]), squaredGap(other[4:], other[:2])
		radii, ok := floatRats(proofbound.RatSqrtDown(proofbound.RatMin(a, b)), proofbound.RatSqrtUp(proofbound.RatMax(a, b)))
		return ok && circlesClear(squaredGap(c, other[:2]), r, radii[0], radii[1], g)
	}
	return false
}

// circlesClear reports whether a circle of radius r and one whose radius is in
// [low, high], their centres d2 apart squared, lie outside one another or one
// inside the other, more than g apart.
func circlesClear(d2, r, low, high, g *big.Rat) bool {
	reach := new(big.Rat).Add(r, high)
	reach.Add(reach, g)
	if d2.Cmp(reach.Mul(reach, reach)) > 0 {
		return true
	}
	for _, slack := range []*big.Rat{new(big.Rat).Sub(low, r), new(big.Rat).Sub(r, high)} {
		slack.Sub(slack, g)
		if slack.Sign() > 0 && d2.Cmp(slack.Mul(slack, slack)) < 0 {
			return true
		}
	}
	return false
}

// segmentGap is the squared distance from p to the segment from a to b.
func segmentGap(p, a, b []*big.Rat) *big.Rat {
	toA, toB, length := squaredGap(p, a), squaredGap(p, b), squaredGap(a, b)
	// along is twice (p-a)·(b-a), by the law of cosines.
	along := new(big.Rat).Sub(new(big.Rat).Add(toA, length), toB)
	twice := new(big.Rat).Add(length, length)
	if along.Sign() <= 0 {
		return toA
	}
	if along.Cmp(twice) >= 0 {
		return toB
	}
	along.Mul(along, along)
	return toA.Sub(toA, along.Quo(along, twice.Add(twice, twice)))
}
