package prismcells

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// RewindLoop reverses one recorded loop under a point map. Narrowed lines
// enter as whole segments between their walked endpoints, with the same
// walk charge the prism scene records. The point map owns its rounding charge.
func RewindLoop(budget *proofbound.WorkBudget, loop LoopRecord,
	mapPoint func(sectionrecord.Point2) (sectionrecord.Point2, error)) (LoopRecord, float64, error) {
	charge := 0.0
	n := len(loop.Segments)
	out := make([]CurveSegment, n)
	for i, seg := range loop.Segments {
		if err := budget.Step(); err != nil {
			return LoopRecord{}, 0, err
		}
		pts := func(in ...sectionrecord.Point2) ([]sectionrecord.Point2, error) {
			mapped := make([]sectionrecord.Point2, len(in))
			for k, p := range in {
				m, err := mapPoint(p)
				if err != nil {
					return nil, err
				}
				mapped[k] = m
			}
			return mapped, nil
		}
		var mapped CurveSegment
		switch s := seg.(type) {
		case LineSeg:
			start, end, tStart, tEnd := s.Start, s.End, s.TStart, s.TEnd
			if !WholeSegmentRange(tStart, tEnd) {
				w, err := boundarywalk.WalkOf(s, nil)
				if err != nil {
					return LoopRecord{}, 0, err
				}
				c, err := WalkChargeOf(s, w)
				if err != nil {
					return LoopRecord{}, 0, err
				}
				charge = math.Max(charge, c)
				start, end = sectionrecord.Point2{U: w.StartU, V: w.StartV},
					sectionrecord.Point2{U: w.EndU, V: w.EndV}
				tStart, tEnd = 0, 1
			}
			p, err := pts(end, start)
			if err != nil {
				return LoopRecord{}, 0, err
			}
			mapped = LineSeg{Start: p[0], End: p[1], TStart: tStart, TEnd: tEnd}
		case ArcSeg:
			if !WholeSegmentRange(s.TStart, s.TEnd) {
				return LoopRecord{}, 0, fmt.Errorf(`%w: a reflected operand's trimmed arc cannot be re-wound`, decaderr.ErrUnsupported)
			}
			p, err := pts(s.Center, s.End, s.Start)
			if err != nil {
				return LoopRecord{}, 0, err
			}
			mapped = ArcSeg{Center: p[0], Start: p[1], End: p[2], TStart: s.TStart, TEnd: s.TEnd}
		case CircleSeg:
			if !WholeSegmentRange(s.TStart, s.TEnd) {
				return LoopRecord{}, 0, fmt.Errorf(`%w: a reflected operand's trimmed circle cannot be re-wound`, decaderr.ErrUnsupported)
			}
			p, err := pts(s.Center)
			if err != nil {
				return LoopRecord{}, 0, err
			}
			mapped = CircleSeg{Center: p[0], Radius: s.Radius, CCW: s.CCW, TStart: s.TStart, TEnd: s.TEnd}
		default:
			return LoopRecord{}, 0, fmt.Errorf(`%w: a %T segment is not part of the admitted class`, decaderr.ErrUnsupported, seg)
		}
		out[n-1-i] = mapped
	}
	return LoopRecord{Segments: out}, charge, nil
}

// RewindExactLoop is RewindLoop for a caller that carries no charge: the result walks precisely the image of loop. It
// refuses with ErrUnsupported a trimmed segment, a point mapPoint cannot place exactly, and an arc whose two ends are
// not exactly equally far from its centre. A record reads an arc's radius from its Start, so an arc walked backwards,
// which swaps its ends, keeps its radius only where the two distances agree.
func RewindExactLoop(budget *proofbound.WorkBudget, loop LoopRecord,
	mapPoint func(sectionrecord.Point2) (sectionrecord.Point2, error)) (LoopRecord, error) {
	for _, seg := range loop.Segments {
		if err := budget.Step(); err != nil {
			return LoopRecord{}, err
		}
		if arc, ok := seg.(ArcSeg); ok && !oneRadius(arc) {
			return LoopRecord{}, fmt.Errorf(`%w: the two ends of a reversed arc are not equally far from its centre`, decaderr.ErrUnsupported)
		}
	}
	out, charge, err := RewindLoop(budget, loop, mapPoint)
	if err != nil {
		return LoopRecord{}, err
	}
	if charge != 0 {
		return LoopRecord{}, fmt.Errorf(`%w: a reversed segment is trimmed`, decaderr.ErrUnsupported)
	}
	return out, nil
}

// ArcRadiusShift bounds how far RewindLoop moves any arc of loop off the image of the arc it reverses. A record reads an
// arc's radius from its Start, so a reversed arc takes the distance of its old End from the centre as its radius.
// Both ends of a drawn arc are held as floats and rarely lie exactly equally far from it. A point map that keeps every
// distance leaves the difference of the two radii as the whole displacement.
func ArcRadiusShift(budget *proofbound.WorkBudget, loop LoopRecord) (float64, error) {
	shift := 0.0
	for _, seg := range loop.Segments {
		if err := budget.Step(); err != nil {
			return 0, err
		}
		arc, ok := seg.(ArcSeg)
		if !ok {
			continue
		}
		start, end := radiusSquares(arc)
		if start == nil || end == nil {
			return 0, fmt.Errorf(`%w: a reversed arc has a point that is not finite`, decaderr.ErrUnsupported)
		}
		apart := new(big.Rat).Sub(start, end)
		if apart.Sign() == 0 {
			continue
		}
		// |r0 - r1| = |r0^2 - r1^2| / (r0 + r1), with each radius of the sum taken down.
		sum := new(big.Rat).Add(proof.FloatRat(proofbound.RatSqrtDown(start)), proof.FloatRat(proofbound.RatSqrtDown(end)))
		if sum.Sign() <= 0 {
			return 0, fmt.Errorf(`%w: a reversed arc has no proven radius`, decaderr.ErrUnsupported)
		}
		shift = math.Max(shift, proofbound.RatFloatUp(apart.Quo(apart.Abs(apart), sum)))
	}
	return shift, nil
}

// oneRadius reports that both ends of arc are exactly equally far from its centre.
func oneRadius(arc ArcSeg) bool {
	start, end := radiusSquares(arc)
	return start != nil && end != nil && start.Cmp(end) == 0
}

// radiusSquares is the exact square of each end's distance from arc's centre, nil where a coordinate is not finite.
func radiusSquares(arc ArcSeg) (*big.Rat, *big.Rat) {
	cu, cv := proof.FloatRat(arc.Center.U), proof.FloatRat(arc.Center.V)
	square := func(p sectionrecord.Point2) *big.Rat {
		u, v := proof.FloatRat(p.U), proof.FloatRat(p.V)
		if cu == nil || cv == nil || u == nil || v == nil {
			return nil
		}
		u.Sub(u, cu)
		v.Sub(v, cv)
		return u.Add(u.Mul(u, u), v.Mul(v, v))
	}
	return square(arc.Start), square(arc.End)
}
