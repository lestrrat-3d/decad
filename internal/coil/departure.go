package coil

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// fraction is an exact rational num/den with den > 0, never reduced. A wall
// cell's departure takes some fifteen operations, and big.Rat takes a GCD
// after each one; a chorded coil reads hundreds of cells, so the sum is held
// unreduced and reduced or rounded once at its end.
type fraction struct{ num, den *big.Int }

// fractionOf copies x's two integers, so a fraction never aliases a rational.
func fractionOf(x *big.Rat) fraction {
	return fraction{new(big.Int).Set(x.Num()), new(big.Int).Set(x.Denom())}
}

func (a fraction) mul(b fraction) fraction {
	return fraction{new(big.Int).Mul(a.num, b.num), new(big.Int).Mul(a.den, b.den)}
}

// quo is a/b for b > 0.
func (a fraction) quo(b fraction) fraction {
	return fraction{new(big.Int).Mul(a.num, b.den), new(big.Int).Mul(a.den, b.num)}
}

func (a fraction) add(b fraction) fraction {
	if a.den.Cmp(b.den) == 0 {
		return fraction{new(big.Int).Add(a.num, b.num), a.den}
	}
	num := new(big.Int).Mul(a.num, b.den)
	num.Add(num, new(big.Int).Mul(b.num, a.den))
	return fraction{num, new(big.Int).Mul(a.den, b.den)}
}

func (a fraction) sub(b fraction) fraction {
	return a.add(fraction{new(big.Int).Neg(b.num), b.den})
}

func (a fraction) cmp(b fraction) int {
	return new(big.Int).Mul(a.num, b.den).Cmp(new(big.Int).Mul(b.num, a.den))
}

// up is the smallest float64 at or above a, as proofbound.RatFloatUp reads
// the reduced rational.
func (a fraction) up() float64 {
	num := new(big.Float).SetInt(a.num)
	den := new(big.Float).SetInt(a.den)
	out, _ := new(big.Float).SetPrec(53).SetMode(big.ToPositiveInf).Quo(num, den).Float64()
	// Below the normal range the 53-bit quotient would round a second time.
	if math.Abs(out) < 0x1p-1022 {
		return proofbound.RatFloatUp(new(big.Rat).SetFrac(a.num, a.den))
	}
	return out
}

var (
	fractionOne   = fraction{big.NewInt(1), big.NewInt(1)}
	fractionTwo   = fraction{big.NewInt(2), big.NewInt(1)}
	fractionEight = fraction{big.NewInt(8), big.NewInt(1)}
)

// sagFraction is ρ_max·h²/2.
func sagFraction(rhoMax, h fraction) fraction { return h.mul(h).mul(rhoMax).quo(fractionTwo) }

// shifts reports whether §5.4's shift along the helix narrows a cell's departure: it trades |Δρ|·h/2 of twist for
// at least (h + k/ρ_min) times that, so it helps only below 1. Where it does not, the cell takes c = 0.
func shifts(h, k, rhoMin fraction) bool { return h.add(k.quo(rhoMin)).cmp(fractionOne) < 0 }

// cellDeparture is CellDepartureUpper's sum held as an unreduced fraction.
func cellDeparture(rhoV, rhoW Iv, pitch, dt *big.Rat, narrow bool) (fraction, bool) {
	lowV, lowW := rhoV.Lo, rhoW.Lo
	rhoMinRat := lowV
	if lowW.Cmp(rhoMinRat) < 0 {
		rhoMinRat = lowW
	}
	if rhoMinRat.Sign() <= 0 {
		return fraction{}, false
	}
	rhoMaxRat := rhoV.Hi
	if rhoW.Hi.Cmp(rhoMaxRat) > 0 {
		rhoMaxRat = rhoW.Hi
	}
	rhoMin, step := fractionOf(rhoMinRat), fractionOf(dt)
	h := fractionOf(proofbound.PiUpper).mul(step)
	out := sagFraction(fractionOf(rhoMaxRat), h)

	// |Δρ| is the larger magnitude of the two ends of rhoW − rhoV.
	low := fractionOf(rhoW.Lo).sub(fractionOf(rhoV.Hi))
	high := fractionOf(rhoW.Hi).sub(fractionOf(rhoV.Lo))
	low.num, high.num = new(big.Int).Abs(low.num), new(big.Int).Abs(high.num)
	dr := high
	if low.cmp(high) >= 0 {
		dr = low
	}
	if dr.num.Sign() == 0 {
		return out, true
	}
	k := fractionOf(pitch).quo(fractionTwo.mul(fractionOf(proofbound.PiLower)))
	c := fraction{new(big.Int), big.NewInt(1)}
	if !narrow || shifts(h, k, rhoMin) {
		c = rhoMin.quo(dr)
		if c.cmp(fractionOne) > 0 {
			c = fractionOne
		}
	}
	// twist = |Δρ|·h/2·((1 − c) + c·(h + k/ρ_min))
	inner := h.add(k.quo(rhoMin)).mul(c).add(fractionOne.sub(c))
	twist := dr.mul(h).mul(inner).quo(fractionTwo)
	// shift = c²·Δρ²·h²/(8·ρ_min)
	cdh := c.mul(dr).mul(h)
	shift := cdh.mul(cdh).quo(fractionEight.mul(rhoMin))
	return out.add(twist).add(shift), true
}

// CellDepartureFloatUp is CellDepartureUpper plus an arc chord's sag, nil on a
// line, rounded up to a float64.
func CellDepartureFloatUp(rhoV, rhoW Iv, pitch, dt, sag *big.Rat, narrow bool) (float64, bool) {
	out, ok := cellDeparture(rhoV, rhoW, pitch, dt, narrow)
	if !ok {
		return 0, false
	}
	if sag != nil {
		out = out.add(fractionOf(sag))
	}
	return out.up(), true
}
