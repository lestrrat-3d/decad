package runchamfer

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/cornerfamily"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// This file proves that no two walls that do not meet at a corner touch at any
// amount from 0 to d. The section at d is audited on its own, which says nothing
// of the amounts before it. Each pair is compared by boxes of pieces of the two
// walls over a range of amounts, and the widest of the three ranges is halved
// while the boxes meet. The enclosures only ever refuse: a pair that stays
// undecided is not admitted.

const (
	clearDepth = 30
	clearWork  = 1 << 14
)

// piece is the part of wall wi of loop li between the fractions lo and hi.
type piece struct {
	li, wi int
	lo, hi *big.Rat
}

type box struct{ u, v cornerfamily.IV }

func (a box) apart(b box) bool {
	return a.u.Hi.Cmp(b.u.Lo) < 0 || b.u.Hi.Cmp(a.u.Lo) < 0 || a.v.Hi.Cmp(b.v.Lo) < 0 || b.v.Hi.Cmp(a.v.Lo) < 0
}

func (a box) size() float64 {
	return max(proofbound.RatFloatUp(new(big.Rat).Sub(a.u.Hi, a.u.Lo)), proofbound.RatFloatUp(new(big.Rat).Sub(a.v.Hi, a.v.Lo)))
}

// cornerBox encloses corner c over the amounts lo to hi: its two ends and the
// points between them where a coordinate turns. Evaluating the curve over the
// whole range at once is many times wider than the curve.
func cornerBox(c *cornerfamily.Corner, lo, hi *big.Rat) (box, error) {
	first, err := c.At(proofbound.PointInterval(lo))
	if err != nil {
		return box{}, err
	}
	last, err := c.At(proofbound.PointInterval(hi))
	if err != nil {
		return box{}, err
	}
	out := box{cornerfamily.Hull(first[0], last[0]), cornerfamily.Hull(first[1], last[1])}
	zero, one := cornerfamily.Q(0, 1), cornerfamily.Q(1, 1)
	for _, g := range [2][2]cornerfamily.IV{{one, zero}, {zero, one}} {
		turns, err := c.Turns(g[0], g[1], zero, proofbound.PointInterval(hi))
		if err != nil {
			return box{}, err
		}
		for _, turn := range turns {
			if turn[2].Hi.Cmp(lo) >= 0 {
				out = box{cornerfamily.Hull(out.u, turn[0]), cornerfamily.Hull(out.v, turn[1])}
			}
		}
	}
	return out, nil
}

// boxOf encloses piece p over the amounts lo to hi.
func boxOf(family *cornerfamily.Family, p piece, lo, hi *big.Rat) (box, error) {
	cl := &family.Loops[p.li]
	w := &cl.Walks[p.wi]
	if w.IsCircular() {
		// The angle of each end of the arc is monotone in the amount, and so is
		// its radius, so the two ends of the range hold all three.
		first, err := cl.ArcOf(w, proofbound.PointInterval(lo))
		if err != nil {
			return box{}, err
		}
		last, err := cl.ArcOf(w, proofbound.PointInterval(hi))
		if err != nil {
			return box{}, err
		}
		start := cornerfamily.Hull(first.Start, last.Start)
		end := cornerfamily.Hull(cornerfamily.Add(first.Start, first.Sweep), cornerfamily.Add(last.Start, last.Sweep))
		arc := first
		arc.Radius = cornerfamily.Hull(first.Radius, last.Radius)
		arc.Start, arc.Sweep = start, cornerfamily.Sub(end, start)
		q, err := arc.At(proofbound.Interval(p.lo, p.hi))
		return box{q[0], q[1]}, err
	}
	a, err := cornerBox(&cl.Corners[w.From], lo, hi)
	if err != nil {
		return box{}, err
	}
	b, err := cornerBox(&cl.Corners[w.To], lo, hi)
	if err != nil {
		return box{}, err
	}
	// The point is linear in the fraction, so the two ends of the piece hold it.
	at := func(f *big.Rat) box {
		k := proofbound.PointInterval(f)
		return box{
			cornerfamily.Add(a.u, cornerfamily.Mul(cornerfamily.Sub(b.u, a.u), k)),
			cornerfamily.Add(a.v, cornerfamily.Mul(cornerfamily.Sub(b.v, a.v), k)),
		}
	}
	p0, p1 := at(p.lo), at(p.hi)
	return box{cornerfamily.Hull(p0.u, p1.u), cornerfamily.Hull(p0.v, p1.v)}, nil
}

// moves reports that a wall or one of its ends moves with the amount.
func moves(cl *cornerfamily.Loop, wi int) bool {
	w := &cl.Walks[wi]
	if w.Moving {
		return true
	}
	n := len(cl.Walks)
	return n > 1 && (cl.Walks[(wi+n-1)%n].Moving || cl.Walks[(wi+1)%n].Moving)
}

func clearStrips(budget *proofbound.WorkBudget, family *cornerfamily.Family, d *big.Rat) bool {
	var walls []piece
	for li := range family.Loops {
		for wi := range family.Loops[li].Walks {
			walls = append(walls, piece{li, wi, new(big.Rat), big.NewRat(1, 1)})
		}
	}
	work := 0
	mid := func(a, b *big.Rat) *big.Rat {
		m := new(big.Rat).Add(a, b)
		return m.Quo(m, big.NewRat(2, 1))
	}
	var apart func(a, b piece, lo, hi *big.Rat, depth int) bool
	apart = func(a, b piece, lo, hi *big.Rat, depth int) bool {
		work++
		if work > clearWork || survey2d.WallBudgetStep(budget) != nil {
			return false
		}
		x, err := boxOf(family, a, lo, hi)
		if err != nil {
			return false
		}
		y, err := boxOf(family, b, lo, hi)
		if err != nil {
			return false
		}
		if x.apart(y) {
			return true
		}
		if depth == 0 {
			return false
		}
		switch span := proofbound.RatFloatUp(new(big.Rat).Sub(hi, lo)); {
		case span >= max(x.size(), y.size()):
			m := mid(lo, hi)
			return apart(a, b, lo, m, depth-1) && apart(a, b, m, hi, depth-1)
		case x.size() >= y.size():
			first, second := a, a
			first.hi = mid(a.lo, a.hi)
			second.lo = first.hi
			return apart(first, b, lo, hi, depth-1) && apart(second, b, lo, hi, depth-1)
		}
		first, second := b, b
		first.hi = mid(b.lo, b.hi)
		second.lo = first.hi
		return apart(a, first, lo, hi, depth-1) && apart(a, second, lo, hi, depth-1)
	}
	for i, a := range walls {
		for _, b := range walls[i+1:] {
			n := len(family.Loops[a.li].Walks)
			if a.li == b.li && (b.wi == (a.wi+1)%n || a.wi == (b.wi+1)%n) {
				continue
			}
			if !moves(&family.Loops[a.li], a.wi) && !moves(&family.Loops[b.li], b.wi) {
				continue
			}
			if !apart(a, b, new(big.Rat), d, clearDepth) {
				return false
			}
		}
	}
	return true
}
