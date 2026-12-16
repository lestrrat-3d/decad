package helicalsweep

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/coil"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/helicalpath"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	b "github.com/lestrrat-3d/decad/internal/proofbound"
)

// separation holds what the proof of one path shares between its parts.
type separation struct {
	rec helicalpath.Record
	// limit is the arc length the local proof covers, speed the upper arc
	// length per turn and diameter the wire's upper diameter.
	limit, speed, diameter *big.Rat
	memo                   *b.TurnTrigMemo
	budget                 int
}

func proveSeparation(ctx context.Context, rec helicalpath.Record, wire b.RatInterval) error {
	radiusSq := b.IntervalSquare(rec.Radius)
	speedSq := b.IntervalAdd(radiusSq, b.IntervalSquare(rec.Lead))
	curvature, _ := b.IntervalQuo(rec.Radius, speedSq)
	product := b.IntervalMul(wire, curvature)
	if proofarith.CmpRat(product.Lo, big.NewRat(1, 1)) >= 0 {
		return fmt.Errorf("%w: the wire reaches the helix's center of curvature", decaderr.ErrDegenerate)
	}
	if proofarith.CmpRat(product.Hi, big.NewRat(5, 6)) >= 0 {
		return fmt.Errorf("%w: cannot prove local helical sweep separation at this curvature", decaderr.ErrUnsupported)
	}
	limit := new(big.Rat).Inv(curvature.Hi)
	diameter := b.RatMul(big.NewRat(2, 1), wire.Hi)
	speed := b.IntervalMul(rec.Speed, b.TwoPiIv).Hi
	memo := b.NewTurnTrigMemo()
	start, end := rec.At(new(big.Rat), memo), rec.At(rec.TotalTurns, memo)
	s := &separation{rec: rec, limit: limit, speed: speed, diameter: diameter, memo: memo, budget: 16384}
	theta := b.Interval(new(big.Rat), rec.TotalTurns)
	if err := refineIntervals(ctx, theta, &s.budget, func(span b.RatInterval) bool {
		if proofarith.CmpRat(b.RatMul(speed, span.Hi), limit) <= 0 {
			return true
		}
		mid := coil.Mid(span)
		// Translation and rotation about the helix axis leave this distance
		// unchanged, so the two helix parameters reduce to their difference.
		_, cosine := coil.TurnSinCosMemo(memo, mid)
		radial := b.IntervalMul(radiusSq, b.IntervalScale(
			b.IntervalSub(helicalpath.Const(1, 1), cosine), big.NewRat(2, 1)))
		axial := b.IntervalSquare(b.IntervalScale(rec.Rise, mid))
		return fartherThan(b.IntervalAdd(radial, axial), span, speed, diameter)
	}); err != nil {
		return fmt.Errorf("helix turns: %w", err)
	}

	if err := s.proveLeg(ctx, start, rec.Before, true); err != nil {
		return err
	}
	if err := s.proveLeg(ctx, end, rec.After, false); err != nil {
		return err
	}
	if rec.Before == 0 || rec.After == 0 {
		return nil
	}
	// Both lines advance along the axis. This settles most multi-turn paths.
	if proofarith.CmpRat(b.IntervalScale(rec.Rise, rec.TotalTurns).Lo, diameter) > 0 {
		return nil
	}
	return proveLegPair(ctx, rec, start, end, limit, diameter, &s.budget)
}

// proveLeg proves the helix clear of the straight leg that ends or starts at
// endpoint. A zero length names no leg.
func (s *separation) proveLeg(ctx context.Context, endpoint helicalpath.Station, legLength float64, incoming bool) error {
	if legLength == 0 {
		return nil
	}
	length := proofarith.FloatRat(legLength)
	direction := endpoint.Tangent
	if incoming {
		direction = b.IvVec3Mul(direction, helicalpath.Const(-1, 1))
	}
	filter := newLegFilter(s, endpoint.Center, direction, legLength)
	theta := b.Interval(new(big.Rat), s.rec.TotalTurns)
	if err := refineIntervals(ctx, theta, &s.budget, func(span b.RatInterval) bool {
		advance := span.Hi
		if !incoming {
			advance = proofarith.SubRat(new(big.Rat), s.rec.TotalTurns, span.Lo)
		}
		advance = b.RatMul(advance, s.speed)
		// Points closer than this along the leg use the local proof.
		minLeg := proofarith.SubRat(new(big.Rat), s.limit, advance)
		if proofarith.CmpRat(minLeg, length) >= 0 {
			return true
		}
		if minLeg.Sign() < 0 {
			minLeg.SetInt64(0)
		}
		turn := coil.Mid(span)
		width := proofarith.SubRat(new(big.Rat), span.Hi, span.Lo)
		if farther, decided := filter.farther(s.memo, turn, minLeg, width); decided {
			return farther
		}
		mid := s.rec.At(turn, s.memo)
		offset := b.IvVec3Sub(mid.Center, endpoint.Center)
		proj := b.IvVec3Dot(offset, direction)
		clamp := func(v *big.Rat) *big.Rat {
			if proofarith.CmpRat(v, minLeg) < 0 {
				return minLeg
			}
			if proofarith.CmpRat(v, length) > 0 {
				return length
			}
			return v
		}
		closest := b.IvVec3Mul(direction, b.Interval(clamp(proj.Lo), clamp(proj.Hi)))
		return fartherThan(b.IvVec3NormSq(b.IvVec3Sub(offset, closest)), span, s.speed, s.diameter)
	}); err != nil {
		return fmt.Errorf("helix and tangent extension: %w", err)
	}
	return nil
}

func fartherThan(squared b.RatInterval, span b.RatInterval, speed, diameter *big.Rat) bool {
	width := proofarith.SubRat(new(big.Rat), span.Hi, span.Lo)
	radius := b.RatAdd(diameter, b.RatMul(width, speed, big.NewRat(1, 2)))
	return proofarith.CmpRat(squared.Lo, b.RatMul(radius, radius)) > 0
}

func refineIntervals(ctx context.Context, domain b.RatInterval, budget *int, proven func(b.RatInterval) bool) error {
	stack := []b.RatInterval{domain}
	for len(stack) > 0 {
		if err := ctx.Err(); err != nil {
			return err
		}
		span := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		if *budget == 0 {
			return fmt.Errorf("%w: cannot prove round sweep separation within the interval work limit", decaderr.ErrUnsupported)
		}
		*budget = *budget - 1
		if proven(span) {
			continue
		}
		mid := coil.Mid(span)
		// An unresolved small cell may be actual contact or conservative
		// interval overlap. Refuse rather than admit it from samples.
		if proofarith.CmpRat(proofarith.SubRat(new(big.Rat), span.Hi, span.Lo), big.NewRat(1, 1<<24)) <= 0 {
			return fmt.Errorf("%w: cannot prove round sweep separation", decaderr.ErrUnsupported)
		}
		stack = append(stack, b.Interval(mid, span.Hi), b.Interval(span.Lo, mid))
	}
	return nil
}

func proveLegPair(ctx context.Context, rec helicalpath.Record, start, end helicalpath.Station,
	limit, diameter *big.Rat, budget *int) error {
	before := b.Interval(new(big.Rat), proofarith.FloatRat(rec.Before))
	after := b.Interval(new(big.Rat), proofarith.FloatRat(rec.After))
	helixLength := b.IntervalScale(b.IntervalMul(rec.Speed, b.TwoPiIv), rec.TotalTurns)
	diameterSq := b.RatMul(diameter, diameter)
	type pair struct{ incoming, outgoing b.RatInterval }
	stack := []pair{{before, after}}
	for len(stack) > 0 {
		if err := ctx.Err(); err != nil {
			return err
		}
		if *budget == 0 {
			return fmt.Errorf("%w: cannot prove separation between tangent extensions", decaderr.ErrUnsupported)
		}
		*budget = *budget - 1
		cell := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		incoming, outgoing := cell.incoming, cell.outgoing
		total := b.RatAdd(incoming.Hi, outgoing.Hi, helixLength.Hi)
		if proofarith.CmpRat(total, limit) <= 0 {
			continue
		}
		a := b.IvVec3Sub(start.Center, b.IvVec3Mul(start.Tangent, incoming))
		z := b.IvVec3Add(end.Center, b.IvVec3Mul(end.Tangent, outgoing))
		distanceSq := b.IvVec3NormSq(b.IvVec3Sub(z, a))
		if proofarith.CmpRat(distanceSq.Lo, diameterSq) > 0 {
			continue
		}
		inMid, outMid := coil.Mid(incoming), coil.Mid(outgoing)
		// A pair beyond the local range and within the proof diameter
		// cannot pass either sufficient condition at any subdivision.
		if proofarith.CmpRat(b.RatAdd(inMid, outMid, helixLength.Lo), limit) > 0 {
			inPoint := b.IvVec3Sub(start.Center, b.IvVec3Mul(start.Tangent, b.PointInterval(inMid)))
			outPoint := b.IvVec3Add(end.Center, b.IvVec3Mul(end.Tangent, b.PointInterval(outMid)))
			if proofarith.CmpRat(b.IvVec3NormSq(b.IvVec3Sub(outPoint, inPoint)).Hi, diameterSq) <= 0 {
				return fmt.Errorf("%w: cannot prove separation between tangent extensions", decaderr.ErrUnsupported)
			}
		}
		inWidth := proofarith.SubRat(new(big.Rat), incoming.Hi, incoming.Lo)
		outWidth := proofarith.SubRat(new(big.Rat), outgoing.Hi, outgoing.Lo)
		if proofarith.CmpRat(inWidth, outWidth) >= 0 {
			stack = append(stack, pair{b.Interval(incoming.Lo, inMid), outgoing},
				pair{b.Interval(inMid, incoming.Hi), outgoing})
		} else {
			stack = append(stack, pair{incoming, b.Interval(outgoing.Lo, outMid)},
				pair{incoming, b.Interval(outMid, outgoing.Hi)})
		}
	}
	return nil
}
