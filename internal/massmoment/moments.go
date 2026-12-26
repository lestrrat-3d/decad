package massmoment

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// Moments is one solid's V = ∫dV, P_i = ∫q_i dV and Q_ij = ∫q_i·q_j dV
// as rational intervals, q the coordinates about the anchor the producer
// names (agent-docs/multibody-dynamics-design.md Part M §2). Second is filled symmetrically.
type Moments struct {
	Volume proofbound.RatInterval
	First  [3]proofbound.RatInterval
	Second [3][3]proofbound.RatInterval
}

// Shift re-anchors m from anchor a to anchor a − s: with
// q' = q + s, P' = P + V·s and Q'_ij = Q_ij + s_i·P_j + P_i·s_j + V·s_i·s_j.
// s is exact and the map is a polynomial in V, P and Q, so its interval
// evaluation encloses the re-anchored moments of every solid the input
// encloses. It is an exact change of anchor, not a parallel-axis estimate.
func Shift(m Moments, s [3]*big.Rat) Moments {
	out := Moments{Volume: m.Volume}
	for i := range out.First {
		out.First[i] = proofbound.IntervalAdd(m.First[i], proofbound.IntervalScale(m.Volume, s[i]))
	}
	for i := range out.Second {
		for j := range out.Second[i] {
			term := proofbound.IntervalAdd(m.Second[i][j], proofbound.IntervalScale(m.First[j], s[i]))
			term = proofbound.IntervalAdd(term, proofbound.IntervalScale(m.First[i], s[j]))
			out.Second[i][j] = proofbound.IntervalAdd(term, proofbound.IntervalScale(m.Volume, new(big.Rat).Mul(s[i], s[j])))
		}
	}
	return out
}

// Transform carries m through the exact linear map f, f's column k the
// image of local axis k: the image solid's moments are V′ = |det f|·V,
// P′ = |det f|·f·P and Q′ = |det f|·f·Q·fᵀ, since f scales every volume
// element by |det f|. It is exact for the image whatever f's departure from
// orthonormal, the map every analytic payload's readings denote through
// (agent-docs/evaluator-design.md §5.1).
func Transform(m Moments, f [3][3]*big.Rat) Moments {
	det := Determinant(f)
	det.Abs(det)
	out := Moments{Volume: proofbound.IntervalScale(m.Volume, det)}
	for i := range out.First {
		sum := proofbound.PointInterval(new(big.Rat))
		for k := range m.First {
			sum = proofbound.IntervalAdd(sum, proofbound.IntervalScale(m.First[k], f[i][k]))
		}
		out.First[i] = proofbound.IntervalScale(sum, det)
	}
	second := RotateTensor(f, m.Second)
	for i := range second {
		for j := range second[i] {
			out.Second[i][j] = proofbound.IntervalScale(second[i][j], det)
		}
	}
	return out
}

// Add and Sub combine two solids' moments about one
// anchor. Each operand keeps its own outward interval, so an uncertainty
// never cancels against a neighbor's (agent-docs/multibody-dynamics-design.md Part M §2).
func Add(a, b Moments) Moments {
	return combine(a, b, proofbound.IntervalAdd)
}

func Sub(a, b Moments) Moments {
	return combine(a, b, proofbound.IntervalSub)
}

func combine(a, b Moments, op func(proofbound.RatInterval, proofbound.RatInterval) proofbound.RatInterval) Moments {
	out := Moments{Volume: op(a.Volume, b.Volume)}
	for i := range out.First {
		out.First[i] = op(a.First[i], b.First[i])
		for j := range out.Second[i] {
			out.Second[i][j] = op(a.Second[i][j], b.Second[i][j])
		}
	}
	return out
}

// momentBits is how many leading bits roundOut keeps of an interval's end.
const momentBits = 192

// roundOut encloses m in intervals with short ends. A sum over many round parts carries one long fraction of each
// otherwise. An interval that is a single point is exact and stays as it is.
func roundOut(m Moments) Moments {
	m.Volume = roundOutInterval(m.Volume)
	for i := range m.First {
		m.First[i] = roundOutInterval(m.First[i])
		for j := range m.Second[i] {
			m.Second[i][j] = roundOutInterval(m.Second[i][j])
		}
	}
	return m
}

func roundOutInterval(iv proofbound.RatInterval) proofbound.RatInterval {
	if iv.Lo.Cmp(iv.Hi) == 0 {
		return iv
	}
	size := func(x *big.Rat) int { return x.Num().BitLen() - x.Denom().BitLen() }
	shift := momentBits - max(size(iv.Lo), size(iv.Hi))
	// floor is the largest multiple of 2^-shift at or below x.
	floor := func(x *big.Rat) *big.Rat {
		num, den := new(big.Int).Set(x.Num()), new(big.Int).Set(x.Denom())
		one := big.NewInt(1)
		if shift >= 0 {
			q := num.Div(num.Lsh(num, uint(shift)), den)
			return new(big.Rat).SetFrac(q, one.Lsh(one, uint(shift)))
		}
		q := num.Div(num, den.Lsh(den, uint(-shift)))
		return new(big.Rat).SetInt(q.Lsh(q, uint(-shift)))
	}
	hi := floor(new(big.Rat).Neg(iv.Hi))
	return proofbound.RatInterval{Lo: floor(iv.Lo), Hi: hi.Neg(hi)}
}
