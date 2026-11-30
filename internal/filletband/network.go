package filletband

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// This file is a loop network's measurement terms (agent-docs/modify-design.md
// Part L §5.9). Summing the network's band strips counts each shared edge's
// wedge twice and misses each sphere vertex's corner; NetworkMass adds the two
// exact corrections, every term a rational interval in the radius and π.

// SharedEdge is one edge two touched loops share: its endpoints in exact
// reference coordinates, and the inward unit axes of its two faces (signed
// reference axes), along which its wedge lies.
type SharedEdge struct {
	P, Q   [3]*big.Rat
	Inward [2][3]int8
}

// SphereVertex is one sphere vertex: its exact reference coordinates, its
// inward unit axes ν₁ ν₂ ν₃ (signed reference axes, the material in the
// octant they span), and whether the face normal to ν_i carries a touched loop
// there (two or three do).
type SphereVertex struct {
	V       [3]*big.Rat
	Axes    [3][3]int8
	Touched [3]bool
}

// NetworkTerms is every shared edge and sphere vertex of a record's loop
// network.
type NetworkTerms struct {
	Shared  []SharedEdge
	Spheres []SphereVertex
}

// localMass is a piece's volume and its first moments about its vertex along
// the vertex's own inward axes.
type localMass struct {
	vol Interval
	m   [3]Interval
}

func (a localMass) add(b localMass, sign int64) localMass {
	s := big.NewRat(sign, 1)
	out := localMass{vol: proofbound.IntervalAdd(a.vol, proofbound.IntervalScale(b.vol, s))}
	for i := range out.m {
		out.m[i] = proofbound.IntervalAdd(a.m[i], proofbound.IntervalScale(b.m[i], s))
	}
	return out
}

// cornerPieces holds the closed forms of the pieces of the corner cube
// C = [0, r]³ (inward axes, origin at the vertex) Part L §5.9 sums:
// C \ Ball(r(1,1,1), r), the wedge Ŵ_a along axis a, and the overlap of the
// wedges along a and b.
type cornerPieces struct {
	r, r2, r3, r4, pi Interval
}

func newCornerPieces(r Interval) cornerPieces {
	r2 := proofbound.IntervalMul(r, r)
	r3 := proofbound.IntervalMul(r2, r)
	return cornerPieces{r: r, r2: r2, r3: r3, r4: proofbound.IntervalMul(r3, r), pi: pi()}
}

// lin is a + b·π with rational a, b.
func (c cornerPieces) lin(a, b *big.Rat) Interval {
	return proofbound.IntervalAdd(point(a), proofbound.IntervalScale(c.pi, b))
}

// cubeLessBall is C \ Ball: volume r³(1 − π/6), each moment r⁴(1/2 − 5π/48).
func (c cornerPieces) cubeLessBall() localMass {
	m := proofbound.IntervalMul(c.r4, c.lin(big.NewRat(1, 2), big.NewRat(-5, 48)))
	return localMass{vol: proofbound.IntervalMul(c.r3, c.lin(big.NewRat(1, 1), big.NewRat(-1, 6))), m: [3]Interval{m, m, m}}
}

// wedge is Ŵ_a in C: volume r³(1 − π/4), M_a = r⁴(1 − π/4)/2 and the other
// two moments r⁴(5/6 − π/4).
func (c cornerPieces) wedge(a int) localMass {
	out := localMass{vol: proofbound.IntervalMul(c.r3, c.lin(big.NewRat(1, 1), big.NewRat(-1, 4)))}
	side := proofbound.IntervalMul(c.r4, c.lin(big.NewRat(5, 6), big.NewRat(-1, 4)))
	for i := range out.m {
		out.m[i] = side
	}
	out.m[a] = proofbound.IntervalMul(c.r4, c.lin(big.NewRat(1, 2), big.NewRat(-1, 8)))
	return out
}

// overlap is Ŵ_a ∩ Ŵ_b: volume J₂ = r³(5/3 − π/2), M_a = M_b = J₃/2 with
// J₃ = r⁴(3 − 15π/16), and M_c = r·J₂ − r⁴/12 along the third axis c.
func (c cornerPieces) overlap(a, b int) localMass {
	j2 := proofbound.IntervalMul(c.r3, c.lin(big.NewRat(5, 3), big.NewRat(-1, 2)))
	half := proofbound.IntervalMul(c.r4, c.lin(big.NewRat(3, 2), big.NewRat(-15, 32)))
	out := localMass{vol: j2}
	for i := range out.m {
		out.m[i] = proofbound.IntervalSub(proofbound.IntervalMul(c.r, j2), proofbound.IntervalScale(c.r4, big.NewRat(1, 12)))
	}
	out.m[a], out.m[b] = half, half
	return out
}

// sphereCorrection is c_v·r³ and its moments at a sphere vertex: C \ Ball less
// the three wedges plus, for each touched face, the overlap of the two wedges
// along that face's plane (Part L §5.9).
func (c cornerPieces) sphereCorrection(touched [3]bool) localMass {
	out := c.cubeLessBall()
	for a := range 3 {
		out = out.add(c.wedge(a), -1)
	}
	for k, on := range touched {
		if on {
			out = out.add(c.overlap((k+1)%3, (k+2)%3), 1)
		}
	}
	return out
}

// NetworkMass returns the network terms' contribution to three times the
// volume and to the first moments in reference axes, the bands removing
// material (σ = −1): each shared edge adds back its wedge, L·r²(1 − π/4) with
// its centroid r(10 − 3π)/(12 − 3π) along both inward axes from the edge, and
// each sphere vertex removes its correction, mapped by M = vol·v + Σ M_i·ν_i.
// r encloses the network's radius.
func NetworkMass(t NetworkTerms, r Interval) (BandMass, error) {
	c := newCornerPieces(r)
	zero := pointInt(0)
	out := BandMass{Volume3: zero, Moments: [3]Interval{zero, zero, zero}}
	addWorld := func(vol Interval, m [3]Interval, v [3]*big.Rat, axes [][3]int8, sign int64) {
		s := big.NewRat(sign, 1)
		out.Volume3 = proofbound.IntervalAdd(out.Volume3, proofbound.IntervalScale(vol, new(big.Rat).Mul(s, big.NewRat(3, 1))))
		for j := range 3 {
			w := proofbound.IntervalScale(vol, v[j])
			for i, axis := range axes {
				if axis[j] != 0 {
					w = proofbound.IntervalAdd(w, proofbound.IntervalScale(m[i], big.NewRat(int64(axis[j]), 1)))
				}
			}
			out.Moments[j] = proofbound.IntervalAdd(out.Moments[j], proofbound.IntervalScale(w, s))
		}
	}
	for ei, e := range t.Shared {
		axis, length := -1, new(big.Rat)
		for j := range 3 {
			if e.P[j].Cmp(e.Q[j]) != 0 {
				if axis >= 0 {
					return BandMass{}, fmt.Errorf(`%w: loop network shared edge %d runs along no reference axis`, decaderr.ErrUnsupported, ei)
				}
				axis = j
				length.Abs(new(big.Rat).Sub(e.Q[j], e.P[j]))
			}
		}
		if axis < 0 {
			return BandMass{}, fmt.Errorf(`%w: loop network shared edge %d has no length`, decaderr.ErrDegenerate, ei)
		}
		var mid [3]*big.Rat
		for j := range 3 {
			mid[j] = new(big.Rat).Mul(new(big.Rat).Add(e.P[j], e.Q[j]), big.NewRat(1, 2))
		}
		// The wedge's section has area r²(1 − π/4) and first moment
		// r³(5/6 − π/4) along each inward axis.
		vol := proofbound.IntervalScale(proofbound.IntervalMul(c.r2, c.lin(big.NewRat(1, 1), big.NewRat(-1, 4))), length)
		section := proofbound.IntervalScale(proofbound.IntervalMul(c.r3, c.lin(big.NewRat(5, 6), big.NewRat(-1, 4))), length)
		addWorld(vol, [3]Interval{section, section, zero}, mid, [][3]int8{e.Inward[0], e.Inward[1]}, 1)
	}
	for _, s := range t.Spheres {
		n := 0
		for _, on := range s.Touched {
			if on {
				n++
			}
		}
		if n < 2 {
			return BandMass{}, fmt.Errorf(`%w: a loop network sphere vertex is met by %d touched faces`, decaderr.ErrUnsupported, n)
		}
		corr := c.sphereCorrection(s.Touched)
		addWorld(corr.vol, corr.m, s.V, s.Axes[:], -1)
	}
	return out, nil
}
