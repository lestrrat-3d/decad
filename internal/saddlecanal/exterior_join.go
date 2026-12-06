package saddlecanal

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// exteriorJoinTrims proves the line-circle miters of all clockwise joins.
// PairExteriorCapsule has already checked the types and traversal directions.
func (s ExteriorCollar) exteriorJoinTrims(loop sectionrecord.LoopRecord) (ExteriorCapsuleDeparture, error) {
	var result ExteriorCapsuleDeparture
	for _, i := range [2]int{0, 2} {
		line, lineOK := loop.Segments[i].(sectionrecord.LineSeg)
		in, inOK := loop.Segments[(i+3)%4].(sectionrecord.ArcSeg)
		out, outOK := loop.Segments[i+1].(sectionrecord.ArcSeg)
		if !lineOK || !inOK || !outOK || in.End != line.Start || out.Start != line.End {
			return ExteriorCapsuleDeparture{}, exteriorJoinRefusal()
		}
		for j, arc := range [2]sectionrecord.ArcSeg{in, out} {
			p, q := line.Start, line.End
			if j == 1 {
				p, q = q, p
			}
			bound, err := s.exteriorJoinTrim(p, q, arc, j == 0)
			if err != nil {
				return ExteriorCapsuleDeparture{}, err
			}
			result.Position = max(result.Position, bound.Position)
			result.Normal = max(result.Normal, bound.Normal)
		}
	}
	return result, nil
}

// The X axis points away from the joint along the line. The Y axis is the
// original line's outward normal. In this chart the offset circle has centre
// (−k,−h) relative to the source joint, and the offset line is Y=r. For a
// clockwise join k>0. The miter is the positive X root of the circle equation.
func (s ExteriorCollar) exteriorJoinTrim(join, lineEnd sectionrecord.Point2, arc sectionrecord.ArcSeg,
	lineOut bool,
) (ExteriorCapsuleDeparture, error) {
	var result ExteriorCapsuleDeparture
	d, radial := exactExteriorVector(lineEnd, join), exactExteriorVector(join, arc.Center)
	dot := exteriorRatDot(d, radial)
	fromStart := exactExteriorVector(arc.Start, arc.Center)
	r2 := exteriorRatDot(fromStart, fromStart)
	pin2 := exteriorRatDot(radial, radial)
	r := proofarith.FloatRat(s.FilletRadius)
	if r2.Sign() <= 0 || pin2.Sign() <= 0 {
		return result, exteriorJoinRefusal()
	}
	if dot.Sign() <= 0 {
		// The incident offset arc ends on or behind the line start in the
		// along-line chart when the offset radius exceeds the pin radius.
		// Compare R+r > |pin-centre| without rounding either radius.
		rho2 := new(big.Rat).Mul(r, r)
		left := new(big.Rat).Sub(pin2, r2)
		left.Sub(left, rho2)
		right := new(big.Rat).Mul(big.NewRat(4, 1), r2)
		right.Mul(right, rho2)
		if left.Sign() > 0 && new(big.Rat).Mul(left, left).Cmp(right) >= 0 {
			return result, exteriorJoinRefusal()
		}
		return result, nil
	}
	// The circle must meet the recorded pin exactly for the miter proof.
	// Otherwise the root might be a crossing of extensions of the walks.
	if r2.Cmp(pin2) != 0 {
		return result, exteriorJoinRefusal()
	}
	l2 := exteriorRatDot(d, d)
	k2 := new(big.Rat).Quo(new(big.Rat).Mul(dot, dot), l2)
	h2 := new(big.Rat).Sub(r2, k2)
	cross := new(big.Rat).Sub(new(big.Rat).Mul(d[0], radial[1]), new(big.Rat).Mul(d[1], radial[0]))
	if lineOut {
		cross.Neg(cross)
	}
	if cross.Sign() <= 0 || new(big.Rat).Mul(h2, big.NewRat(2, 1)).Cmp(r2) < 0 {
		return result, exteriorJoinRefusal()
	}

	// Factor the discriminant exactly as k²(1+2r/(R+h)). This keeps a
	// microscopic positive crossing from disappearing when large terms cancel.
	// The positive root m = k(sqrt(1+2r/(R+h))−1) is strictly between
	// 0 and r*k/R, the X coordinate of the offset arc's endpoint.
	// On this upper branch |dY/dX| <= 1 from the miter to the endpoint,
	// since h² >= R²/2. Thus it cuts the incident arc before the endpoint
	// and cuts the line at positive X. The opposite root lies off the line.
	radius := proofbound.RatSqrtDown(r2)
	k := proofbound.RatSqrtUp(k2)
	if !(radius > 0) {
		return result, exteriorJoinRefusal()
	}
	ratio := proofbound.DivUpper(s.FilletRadius, radius)
	root := new(big.Rat).Quo(new(big.Rat).Mul(big.NewRat(2, 1), r), proofarith.FloatRat(radius))
	root.Add(root, big.NewRat(1, 1))
	lineTrim := proofbound.ProductUpper(k, proofbound.RatSqrtUp(root))
	arcTrim := proofbound.ProductUpper(proofbound.ProductUpper(2, ratio), k)
	// The gates keep the root on the finite line and the angle change on
	// the near semicircle branch whose direction pairing was checked above.
	if !(lineTrim < proofbound.RatSqrtDown(l2)*.25 && arcTrim < radius*.25) {
		return result, exteriorJoinRefusal()
	}
	// Collapse the short removed spans in the source parameter walk.
	// At the miter the two rolling arcs share a centre. The spherical
	// patch between their arm normals gives the intervening points.
	return ExteriorCapsuleDeparture{Position: max(lineTrim, arcTrim), Normal: proofbound.DivUpper(arcTrim, radius)}, nil
}

func exactExteriorVector(a, b sectionrecord.Point2) [2]*big.Rat {
	r := proofarith.FloatRat
	return [2]*big.Rat{new(big.Rat).Sub(r(a.U), r(b.U)), new(big.Rat).Sub(r(a.V), r(b.V))}
}

func exteriorRatDot(a, b [2]*big.Rat) *big.Rat {
	return new(big.Rat).Add(new(big.Rat).Mul(a[0], b[0]), new(big.Rat).Mul(a[1], b[1]))
}

func exteriorJoinRefusal() error {
	return fmt.Errorf("%w: exterior collar cannot resolve an offset join", decaderr.ErrUnsupported)
}
