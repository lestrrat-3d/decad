package massmoment

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// RoundedShell states the outward shell of a rectangular block [Lo, Hi] in local
// coordinates: every point outside the block within Thickness of a kept face,
// flush with the plane of each removed one. Removed[axis][0] is the face at Lo
// and [1] the face at Hi.
type RoundedShell struct {
	Lo, Hi    [3]float64
	Thickness float64
	Removed   [3][2]bool
}

// Moments integrates the shell about the local origin
// (agent-docs/multibody-dynamics-design.md §8.9).
//
// The shell is the disjoint union of the cells that lie, on each axis, below Lo,
// between Lo and Hi, or above Hi, leaving out the block itself and the sides of
// removed faces. A cell outside on k axes is the product of a k-dimensional
// orthant ball of radius t at the block's face, edge or corner (a slab, a quarter
// cylinder, an eighth ball) with the block's intervals on the other axes. Every
// integral of a cell therefore factors, and π enters only through the ball.
func (s RoundedShell) Moments() Moments {
	lo, hi := ratsOf(s.Lo), ratsOf(s.Hi)
	t := new(big.Rat).SetFloat64(s.Thickness)
	total := Moments{Volume: proofbound.PointInterval(new(big.Rat))}
	for i := range 3 {
		total.First[i] = proofbound.PointInterval(new(big.Rat))
		for j := range 3 {
			total.Second[i][j] = proofbound.PointInterval(new(big.Rat))
		}
	}
	// side[a] is -1 below Lo, 0 between, +1 above Hi.
	for _, x := range []int{-1, 0, 1} {
		for _, y := range []int{-1, 0, 1} {
			for _, z := range []int{-1, 0, 1} {
				side := [3]int{x, y, z}
				if side == ([3]int{}) || s.removed(side) {
					continue
				}
				total = Add(total, shellCell(side, lo, hi, t))
			}
		}
	}
	return roundOut(total)
}

func (s RoundedShell) removed(side [3]int) bool {
	for a, d := range side {
		if d < 0 && s.Removed[a][0] || d > 0 && s.Removed[a][1] {
			return true
		}
	}
	return false
}

func ratsOf(v [3]float64) [3]*big.Rat {
	return [3]*big.Rat{new(big.Rat).SetFloat64(v[0]), new(big.Rat).SetFloat64(v[1]), new(big.Rat).SetFloat64(v[2])}
}

// shellCell integrates the one cell at side.
func shellCell(side [3]int, lo, hi [3]*big.Rat, t *big.Rat) Moments {
	out := 0
	for _, d := range side {
		if d != 0 {
			out++
		}
	}
	// ball holds the integrals over the orthant ball, about its center, of 1,
	// |x|, x² and |x·y|.
	ball := orthantBall(out, t)
	// at is the ball's center on an outer axis; length, first and second are
	// the block interval's integrals on the others.
	var at, length, first, second [3]*big.Rat
	for a, d := range side {
		switch {
		case d < 0:
			at[a] = lo[a]
		case d > 0:
			at[a] = hi[a]
		default:
			length[a] = new(big.Rat).Sub(hi[a], lo[a])
			first[a] = powerIntegral(lo[a], hi[a], 2)
			second[a] = powerIntegral(lo[a], hi[a], 3)
		}
	}
	// product multiplies the block integrals of the axes inside the block,
	// taking power[a] of each.
	product := func(power [3]int) *big.Rat {
		p := big.NewRat(1, 1)
		for a, d := range side {
			if d == 0 {
				p.Mul(p, [3]*big.Rat{length[a], first[a], second[a]}[power[a]])
			}
		}
		return p
	}
	sign := func(a int) *big.Rat { return big.NewRat(int64(side[a]), 1) }
	// offset is ∫(at + sign·|x|) over the ball on an outer axis.
	offset := func(a int) proofbound.RatInterval {
		return proofbound.IntervalAdd(proofbound.IntervalScale(ball.volume, at[a]),
			proofbound.IntervalScale(ball.first, sign(a)))
	}
	m := Moments{Volume: proofbound.IntervalScale(ball.volume, product([3]int{}))}
	for i := range 3 {
		var power [3]int
		power[i] = 1
		if side[i] != 0 {
			m.First[i] = proofbound.IntervalScale(offset(i), product([3]int{}))
		} else {
			m.First[i] = proofbound.IntervalScale(ball.volume, product(power))
		}
		for j := range 3 {
			switch {
			case side[i] != 0 && side[j] != 0:
				square := ball.second
				cross := ball.mixed
				if i != j {
					square = proofbound.IntervalScale(cross, new(big.Rat).Mul(sign(i), sign(j)))
				}
				v := proofbound.IntervalScale(ball.volume, new(big.Rat).Mul(at[i], at[j]))
				v = proofbound.IntervalAdd(v, proofbound.IntervalScale(ball.first, new(big.Rat).Mul(at[i], sign(j))))
				v = proofbound.IntervalAdd(v, proofbound.IntervalScale(ball.first, new(big.Rat).Mul(at[j], sign(i))))
				m.Second[i][j] = proofbound.IntervalScale(proofbound.IntervalAdd(v, square), product([3]int{}))
			case side[i] != 0:
				var p [3]int
				p[j] = 1
				m.Second[i][j] = proofbound.IntervalScale(offset(i), product(p))
			case side[j] != 0:
				m.Second[i][j] = proofbound.IntervalScale(offset(j), product(power))
			default:
				p := power
				p[j]++
				m.Second[i][j] = proofbound.IntervalScale(ball.volume, product(p))
			}
		}
	}
	return m
}

// powerIntegral is ∫x^(n−1) dx over [lo, hi], (hi^n − lo^n)/n.
func powerIntegral(lo, hi *big.Rat, n int) *big.Rat {
	l, h := big.NewRat(1, 1), big.NewRat(1, 1)
	for range n {
		l.Mul(l, lo)
		h.Mul(h, hi)
	}
	return h.Sub(h, l).Quo(h, big.NewRat(int64(n), 1))
}

type ballIntegrals struct{ volume, first, second, mixed proofbound.RatInterval }

// orthantBall integrates the part of a k-dimensional ball of radius t in one
// orthant: a segment, a quarter disk or an eighth ball.
func orthantBall(k int, t *big.Rat) ballIntegrals {
	power := func(n int) *big.Rat {
		p := big.NewRat(1, 1)
		for range n {
			p.Mul(p, t)
		}
		return p
	}
	exact := func(x *big.Rat, den int64) proofbound.RatInterval {
		return proofbound.PointInterval(new(big.Rat).Quo(x, big.NewRat(den, 1)))
	}
	timesPi := func(x *big.Rat, den int64) proofbound.RatInterval {
		return proofbound.IntervalScale(proofbound.Interval(proofbound.PiLower, proofbound.PiUpper),
			new(big.Rat).Quo(x, big.NewRat(den, 1)))
	}
	switch k {
	case 1:
		return ballIntegrals{volume: exact(power(1), 1), first: exact(power(2), 2), second: exact(power(3), 3),
			mixed: exact(new(big.Rat), 1)}
	case 2:
		return ballIntegrals{volume: timesPi(power(2), 4), first: exact(power(3), 3), second: timesPi(power(4), 16),
			mixed: exact(power(4), 8)}
	default:
		return ballIntegrals{volume: timesPi(power(3), 6), first: timesPi(power(4), 16), second: timesPi(power(5), 30),
			mixed: exact(power(5), 15)}
	}
}
