package flushface

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// CircleAgainstWall proves the same planar crossing arrangement for a native
// disk or annulus and the four straight edges of a supported swept wall.
// The caller authenticates the source circles and the true straight edges.
func CircleAgainstWall(budget *proofbound.WorkBudget, circle, wall Outline, center r3.Vec, radii []float64) (Verdict, error) {
	if circle.Axis != wall.Axis || len(circle.Edges) > 8192 || len(wall.Edges) != 4 || !convexWall(wall) {
		return Verdict{}, nil
	}
	reach := circle.Reach()
	c := rat2(center, circle.Axis)
	bands := make([]radialBand, 0, len(radii))
	for _, r := range radii {
		band, ok := circleBand(r, reach)
		if !ok {
			return Verdict{}, nil
		}
		bands = append(bands, band)
	}
	if len(bands) == 2 && bands[0].lo.Cmp(bands[1].hi) <= 0 {
		return Verdict{}, nil
	}
	ok, err := convexCircle(budget, circle, dyad2(center, circle.Axis), bands)
	if err != nil || !ok {
		return Verdict{}, err
	}
	out := Verdict{Clear: true}
	for _, e := range wall.Edges {
		a, b := sub(rat2(e.A, wall.Axis), c), sub(rat2(e.B, wall.Axis), c)
		for _, r := range radii {
			band, ok := circleBand(r, proofbound.AbsSumUpper(reach, max(e.RA, e.RB)))
			if !ok {
				return Verdict{}, nil
			}
			width, ok := bracketCircleCrossings(a, b, band)
			if !ok {
				return Verdict{}, nil
			}
			if width > 0 {
				out.Cross = max(out.Cross, proofbound.AbsSumUpper(width, max(e.RA, e.RB)))
			}
		}
	}
	return out, nil
}

type radialBand struct{ lo, hi *big.Rat } // squared radii

func circleBand(radius, reach float64) (radialBand, bool) {
	if !finiteBound(reach) || !(reach < radius) || !finiteBound(radius) {
		return radialBand{}, false
	}
	r, d := new(big.Rat).SetFloat64(radius), new(big.Rat).SetFloat64(reach)
	lo, hi := new(big.Rat).Sub(r, d), new(big.Rat).Add(r, d)
	return radialBand{lo.Mul(lo, lo), hi.Mul(hi, hi)}, true
}

func dot2(a, b rv) *big.Rat {
	x, y := proof.MulRat(new(big.Rat), a[0], b[0]), proof.MulRat(new(big.Rat), a[1], b[1])
	return proof.AddRat(x, x, y)
}

func convexWall(wall Outline) bool {
	turn := 0
	for _, e := range wall.Edges {
		next := e.A
		for _, n := range wall.Edges {
			if e.B == n.A {
				next = n.B
				break
			}
		}
		s := orient(rat2(e.A, wall.Axis), rat2(e.B, wall.Axis), rat2(next, wall.Axis)).Sign()
		if s == 0 || turn != 0 && s != turn {
			return false
		}
		turn = s
	}
	return true
}

// convexCircle checks that each cap outline loop is convex, oriented about
// the circle's center and between the two disks of its own band. A cap
// outline has one edge per chord, so it reads them in proof.Dyadic, which
// is exact over the held floats and pays no GCD.
func convexCircle(budget *proofbound.WorkBudget, outline Outline, c dv, bands []radialBand) (bool, error) {
	type edgeRead struct {
		dir        dv
		ring, turn int
	}
	squared := make([][2]proof.Dyadic, len(bands))
	for i, band := range bands {
		lo, loOK := proof.DyOfRat(band.lo)
		hi, hiOK := proof.DyOfRat(band.hi)
		if !loOK || !hiOK {
			return false, nil
		}
		squared[i] = [2]proof.Dyadic{lo, hi}
	}
	starts := make(map[r3.Vec]edgeRead, len(outline.Edges))
	var count [2]int
	for _, edge := range outline.Edges {
		if err := budget.Step(); err != nil {
			return false, err
		}
		a, b := dsub(dyad2(edge.A, outline.Axis), c), dsub(dyad2(edge.B, outline.Axis), c)
		aa, bb, ab := ddot(a, a), ddot(b, b), dcross(a, b)
		dir := dsub(b, a)
		length2 := ddot(dir, dir)
		ring := -1
		for i, band := range squared {
			if proof.DyCmp(aa, band[1]) <= 0 && proof.DyCmp(bb, band[1]) <= 0 && ab.Sign() != 0 &&
				proof.DyCmp(proof.DyMul(ab, ab), proof.DyMul(length2, band[0])) >= 0 {
				ring = i
				break
			}
		}
		if _, duplicate := starts[edge.A]; duplicate || ring < 0 {
			return false, nil
		}
		starts[edge.A] = edgeRead{dir: dir, ring: ring, turn: ab.Sign()}
		count[ring]++
	}
	for _, edge := range outline.Edges {
		if err := budget.Step(); err != nil {
			return false, err
		}
		cur, next := starts[edge.A], starts[edge.B]
		if cur.turn != next.turn || cur.ring != next.ring || dcross(cur.dir, next.dir).Sign() != cur.turn {
			return false, nil
		}
	}
	for i := range bands {
		if count[i] < 3 {
			return false, nil
		}
	}
	return true, nil
}

// bracketCircleCrossings splits a line segment at its closest point to the
// center. Opposite strict signs across either half bracket exactly one
// crossing of both convex disks. Equal signs certify the whole half.
func bracketCircleCrossings(a, b rv, band radialBand) (float64, bool) {
	dir := sub(b, a)
	ll := dot2(dir, dir)
	if ll.Sign() == 0 {
		return 0, false
	}
	zero, one := new(big.Rat), big.NewRat(1, 1)
	nearest := new(big.Rat).Quo(dot2(a, dir), ll)
	nearest.Neg(nearest)
	if nearest.Sign() < 0 {
		nearest = zero
	} else if nearest.Cmp(one) > 0 {
		nearest = one
	}
	sign := func(t *big.Rat) int {
		point := rv{
			new(big.Rat).Add(a[0], new(big.Rat).Mul(dir[0], t)),
			new(big.Rat).Add(a[1], new(big.Rat).Mul(dir[1], t)),
		}
		d := dot2(point, point)
		if d.Cmp(band.lo) < 0 {
			return -1
		}
		if d.Cmp(band.hi) > 0 {
			return 1
		}
		return 0
	}
	ts := [3]*big.Rat{zero, nearest, one}
	signs := [3]int{sign(zero), sign(nearest), sign(one)}
	width := 0.0
	for i := range 2 {
		if signs[i] == 0 || signs[i+1] == 0 {
			return 0, false
		}
		if signs[i] == signs[i+1] {
			continue
		}
		lo := crossingBracketEnd(ts[i], ts[i+1], signs[i], sign)
		hi := crossingBracketEnd(ts[i+1], ts[i], signs[i+1], sign)
		size, _ := new(big.Rat).Sub(hi, lo).Float64()
		width = max(width, proofbound.ProductUpper(math.Nextafter(size, math.Inf(1)), lenUp(a, b)))
	}
	return width, finiteBound(width)
}

func crossingBracketEnd(known, other *big.Rat, wanted int, sign func(*big.Rat) int) *big.Rat {
	half := big.NewRat(1, 2)
	for range 18 {
		mid := new(big.Rat).Mul(new(big.Rat).Add(known, other), half)
		if sign(mid) == wanted {
			known = mid
		} else {
			other = mid
		}
	}
	return known
}
