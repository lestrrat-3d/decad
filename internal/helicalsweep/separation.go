package helicalsweep

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/coil"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/helicalpath"
	"github.com/lestrrat-3d/decad/internal/meshbool"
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
	turns := newTurnDomain(rec.TotalTurns)
	filter := newHelixFilter(s, radiusSq)
	if err := refineTurns(ctx, turns, &s.budget, func(cell turnCell) bool {
		if proven, decided := filter.proven(turns, cell); decided {
			return proven
		}
		span := turns.exact(cell)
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
	turns := newTurnDomain(s.rec.TotalTurns)
	if err := refineTurns(ctx, turns, &s.budget, func(cell turnCell) bool {
		if farther, decided := filter.farther(turns, cell, incoming); decided {
			return farther
		}
		span := turns.exact(cell)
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

// turnCell names one dyadic part of the helix's turns:
// [index, index+1]·total/2^depth. A cell deeper than indexedDepth carries its
// range as rationals instead, and only the exact comparison reads it.
type turnCell struct {
	index int64
	depth int
	deep  *b.RatInterval
}

// indexedDepth is the deepest cell an index names. Down to it, every count the
// float answers take, at most 2^(depth+1), is exact in float64 and in int64.
// A path of many turns halves past it.
const indexedDepth = 52

// turnDomain is the turn range the cells divide.
type turnDomain struct {
	total *big.Rat
	iv    meshbool.FloatInterval
	// narrow is the first depth whose cells are at most 2^-24 turns wide.
	narrow int
}

func newTurnDomain(total *big.Rat) turnDomain {
	d := turnDomain{total: total, iv: outwardRat(total)}
	least := big.NewRat(1, 1<<24)
	for width := new(big.Rat).Set(total); proofarith.CmpRat(width, least) > 0; d.narrow++ {
		width.Quo(width, big.NewRat(2, 1))
	}
	return d
}

// at encloses count·total/2^depth.
func (d turnDomain) at(count int64, depth int) meshbool.FloatInterval {
	return d.iv.Mul(meshbool.FivPoint(math.Ldexp(float64(count), -depth)))
}

// exact returns cell's turn range as rationals.
func (d turnDomain) exact(cell turnCell) b.RatInterval {
	if cell.deep != nil {
		return *cell.deep
	}
	part := func(count int64) *big.Rat {
		return b.RatMul(d.total, big.NewRat(count, int64(1)<<cell.depth))
	}
	return b.Interval(part(cell.index), part(cell.index+1))
}

// halves returns cell's lower and upper halves.
func (d turnDomain) halves(cell turnCell) (turnCell, turnCell) {
	lower := turnCell{index: 2 * cell.index, depth: cell.depth + 1}
	upper := turnCell{index: lower.index + 1, depth: lower.depth}
	if lower.depth > indexedDepth {
		span := d.exact(cell)
		mid := coil.Mid(span)
		low, high := b.Interval(span.Lo, mid), b.Interval(mid, span.Hi)
		lower = turnCell{depth: lower.depth, deep: &low}
		upper = turnCell{depth: upper.depth, deep: &high}
	}
	return lower, upper
}

// refineTurns halves the turn range until proven holds on every cell, lower
// cells first.
func refineTurns(ctx context.Context, turns turnDomain, budget *int, proven func(turnCell) bool) error {
	stack := []turnCell{{}}
	for len(stack) > 0 {
		if err := ctx.Err(); err != nil {
			return err
		}
		cell := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		if *budget == 0 {
			return fmt.Errorf("%w: cannot prove round sweep separation within the interval work limit", decaderr.ErrUnsupported)
		}
		*budget = *budget - 1
		if proven(cell) {
			continue
		}
		// An unresolved small cell may be actual contact or conservative
		// interval overlap. Refuse rather than admit it from samples.
		if cell.depth >= turns.narrow {
			return fmt.Errorf("%w: cannot prove round sweep separation", decaderr.ErrUnsupported)
		}
		lower, upper := turns.halves(cell)
		stack = append(stack, upper, lower)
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
