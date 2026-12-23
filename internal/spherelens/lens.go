// Package spherelens publishes the volume two crossing balls share in closed
// form. See agent-docs/sphere-lens-design.md.
package spherelens

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/contactround"
	"github.com/lestrrat-3d/decad/internal/measurement"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Volume returns the volume a and b share when both are proven to be whole
// balls whose spheres cross, that is |R-r| < d < R+r for radii R and r and
// centre distance d, decided exactly. Every other pair returns false: one that
// is not two proven balls, one that is separated, touching or nested, and one
// whose volume or bound has no finite binary64 value. a and b MUST NOT be nil.
func Volume(a, b *topo.Body) (measurement.Measurement, bool) {
	sa, ok := contactround.SphereAtPose(a, r3.Identity())
	if !ok {
		return measurement.Measurement{}, false
	}
	sb, ok := contactround.SphereAtPose(b, r3.Identity())
	if !ok {
		return measurement.Measurement{}, false
	}
	offset := proofarith.DvSub(sa.Center, sb.Center)
	distanceSquared := proofarith.DvDot(offset, offset)
	sum := proofarith.DyAdd(sa.Radius, sb.Radius)
	diff := proofarith.DySubScalar(sa.Radius, sb.Radius)
	if proofarith.DyCmp(distanceSquared, proofarith.DyMul(sum, sum)) >= 0 ||
		proofarith.DyCmp(distanceSquared, proofarith.DyMul(diff, diff)) <= 0 {
		return measurement.Measurement{}, false
	}
	lo, hi := proofarith.DySqrtBounds(distanceSquared)
	if !measurement.FiniteValues(lo, hi) || lo <= 0 {
		return measurement.Measurement{}, false
	}
	return publish(enclose(sum.Rat(), diff.Rat(), proofarith.FloatRat(lo), proofarith.FloatRat(hi)))
}

// enclose bounds the lens volume
//
//	V = pi (s-d)^2 (d^2 + 2 s d - 3 k^2) / (12 d),  s = R+r, k = R-r,
//
// for a distance d in [lo, hi] with |k| < d < s and lo > 0. (s-d)^2 and 1/d
// fall as d rises and the last factor rises, and all are non-negative at the
// true d, so each end of V takes each factor at its own end of [lo, hi].
func enclose(s, k, lo, hi *big.Rat) (*big.Rat, *big.Rat) {
	gap := func(d *big.Rat) *big.Rat {
		g := new(big.Rat).Sub(s, d)
		if g.Sign() < 0 {
			return new(big.Rat)
		}
		return g.Mul(g, g)
	}
	rest := func(d *big.Rat) *big.Rat {
		q := new(big.Rat).Mul(d, new(big.Rat).Add(d, new(big.Rat).Add(s, s)))
		q.Sub(q, new(big.Rat).Mul(big.NewRat(3, 1), new(big.Rat).Mul(k, k)))
		if q.Sign() < 0 {
			return new(big.Rat)
		}
		return q
	}
	end := func(pi, square, factor, d *big.Rat) *big.Rat {
		v := new(big.Rat).Mul(pi, square)
		v.Mul(v, factor)
		return v.Quo(v, new(big.Rat).Mul(big.NewRat(12, 1), d))
	}
	return end(proofbound.PiLower, gap(hi), rest(lo), hi), end(proofbound.PiUpper, gap(lo), rest(hi), lo)
}

// publish holds the float nearest the middle of [lo, hi] with a bound that
// reaches both ends.
func publish(lo, hi *big.Rat) (measurement.Measurement, bool) {
	middle := new(big.Rat).Add(lo, hi)
	value, _ := middle.Quo(middle, big.NewRat(2, 1)).Float64()
	if !measurement.FiniteValues(value) {
		return measurement.Measurement{}, false
	}
	held := proofarith.FloatRat(value)
	spread := proofbound.RatMax(new(big.Rat).Abs(new(big.Rat).Sub(lo, held)), new(big.Rat).Abs(new(big.Rat).Sub(hi, held)))
	bound := proofbound.RatFloatUp(spread)
	if !measurement.FiniteValues(bound) {
		return measurement.Measurement{}, false
	}
	return measurement.CubicMillimeters(value, bound), true
}
