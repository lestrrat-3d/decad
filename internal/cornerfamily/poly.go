package cornerfamily

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// Poly is a polynomial in a corner's parameter x with interval coefficients:
// C[i] multiplies x^(Lo+i). Lo is negative only for a hyperbolic corner, whose
// parameter is at least one.
type Poly struct {
	Lo int
	C  []IV
}

// P is the polynomial with the coefficients c, lowest degree first.
func P(c ...IV) Poly { return Poly{C: c} }

// Coef is the coefficient of x^k, zero where p has none.
func (p Poly) Coef(k int) IV {
	if i := k - p.Lo; i >= 0 && i < len(p.C) {
		return p.C[i]
	}
	return Q(0, 1)
}

// Add is p + o.
func (p Poly) Add(o Poly) Poly {
	lo := min(p.Lo, o.Lo)
	hi := max(p.Lo+len(p.C), o.Lo+len(o.C))
	out := Poly{Lo: lo, C: make([]IV, hi-lo)}
	for i := range out.C {
		out.C[i] = Q(0, 1)
		if k := lo + i - p.Lo; k >= 0 && k < len(p.C) {
			out.C[i] = Add(out.C[i], p.C[k])
		}
		if k := lo + i - o.Lo; k >= 0 && k < len(o.C) {
			out.C[i] = Add(out.C[i], o.C[k])
		}
	}
	return out
}

// Scale is k·p.
func (p Poly) Scale(k IV) Poly {
	out := Poly{Lo: p.Lo, C: make([]IV, len(p.C))}
	for i := range p.C {
		out.C[i] = Mul(p.C[i], k)
	}
	return out
}

// Mul is p·o.
func (p Poly) Mul(o Poly) Poly {
	out := Poly{Lo: p.Lo + o.Lo, C: make([]IV, len(p.C)+len(o.C)-1)}
	for i := range out.C {
		out.C[i] = Q(0, 1)
	}
	for i := range p.C {
		for j := range o.C {
			out.C[i+j] = Add(out.C[i+j], Mul(p.C[i], o.C[j]))
		}
	}
	return out
}

// Derivative is dp/dx.
func (p Poly) Derivative() Poly {
	if p.Lo == 0 {
		out := Poly{C: make([]IV, max(len(p.C)-1, 1))}
		out.C[0] = Q(0, 1)
		for i := 1; i < len(p.C); i++ {
			out.C[i-1] = Mul(p.C[i], Q(int64(i), 1))
		}
		return out
	}
	out := Poly{Lo: p.Lo - 1, C: make([]IV, len(p.C))}
	for i := range p.C {
		out.C[i] = Mul(p.C[i], Q(int64(p.Lo+i), 1))
	}
	return out
}

// Eval is p(x).
func (p Poly) Eval(x IV) IV {
	out := Q(0, 1)
	for _, c := range slices.Backward(p.C) {
		out = Add(Mul(out, x), c)
	}
	if p.Lo == 0 {
		return out
	}
	base := x
	if p.Lo < 0 {
		inv, err := Quo(Q(1, 1), x)
		if err != nil {
			panic("cornerfamily: a negative power at a parameter that meets zero")
		}
		base = inv
	}
	for range max(p.Lo, -p.Lo) {
		out = Mul(out, base)
	}
	return out
}

// Integral is ∫ p dx from x0 to x1. A 1/x term integrates to the logarithm, so
// then both ends are at least one.
func (p Poly) Integral(x0, x1 IV) IV { return p.integral(x0, x1, logarithm) }

// integral is Integral with the logarithm read through ln.
func (p Poly) integral(x0, x1 IV, ln func(IV) IV) IV {
	if p.Lo >= 0 {
		anti := Poly{Lo: p.Lo + 1, C: make([]IV, len(p.C))}
		for i := range p.C {
			anti.C[i] = Mul(p.C[i], Q(1, int64(p.Lo+i+1)))
		}
		if p.Lo == 0 {
			anti = Poly{C: append([]IV{Q(0, 1)}, anti.C...)}
		}
		return Sub(anti.Eval(x1), anti.Eval(x0))
	}
	anti := Poly{Lo: p.Lo + 1, C: make([]IV, len(p.C))}
	logs := Q(0, 1)
	for i := range p.C {
		k := p.Lo + i
		if k == -1 {
			anti.C[i] = Q(0, 1)
			logs = p.C[i]
			continue
		}
		anti.C[i] = Mul(p.C[i], Q(1, int64(k+1)))
	}
	return Add(Sub(anti.Eval(x1), anti.Eval(x0)), Mul(logs, Sub(ln(x1), ln(x0))))
}

// logarithm encloses ln x for x at least one, as asinh((x − 1/x)/2).
func logarithm(x IV) IV {
	inv, err := Quo(Q(1, 1), x)
	if err != nil {
		panic("cornerfamily: the logarithm of a parameter that meets zero")
	}
	return trim(proofbound.AsinhInterval(Mul(Sub(x, inv), Q(1, 2))))
}
