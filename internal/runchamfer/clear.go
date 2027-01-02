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
	// ticks is the whole of a fraction or amount range. No range is halved more
	// than clearDepth times, so both ends of every half are whole ticks.
	ticks = 1 << clearDepth
)

// span is the part of a range between lo and hi of its ticks.
type span struct{ lo, hi uint32 }

func (s span) mid() uint32     { return s.lo + (s.hi-s.lo)/2 }
func (s span) halves() [2]span { return [2]span{{s.lo, s.mid()}, {s.mid(), s.hi}} }

// piece is the part f of wall wi of loop li.
type piece struct {
	li, wi int
	f      span
}

type box struct {
	u, v cornerfamily.IV
	// wide is size's answer, kept from its first read: a box that parts on
	// its first comparison never needs it.
	wide  float64
	sized bool
}

// size is the box's wider side, rounded up.
func (a *box) size() float64 {
	if !a.sized {
		a.wide = max(proofbound.RatFloatUp(new(big.Rat).Sub(a.u.Hi, a.u.Lo)), proofbound.RatFloatUp(new(big.Rat).Sub(a.v.Hi, a.v.Lo)))
		a.sized = true
	}
	return a.wide
}

func (a *box) apart(b *box) bool {
	return a.u.Hi.Cmp(b.u.Lo) < 0 || b.u.Hi.Cmp(a.u.Lo) < 0 || a.v.Hi.Cmp(b.v.Lo) < 0 || b.v.Hi.Cmp(a.v.Lo) < 0
}

// boxKey names a wall or corner of a loop, a piece of it and a range of amounts.
type boxKey struct {
	li, i int
	f, t  span
}

// strips holds what the boxes of one family share: the pairs of one wall, and
// the walls meeting at one corner, read the same ranges many times.
type strips struct {
	family *cornerfamily.Family
	d      *big.Rat
	budget *proofbound.WorkBudget

	amounts map[uint32]cornerfamily.IV
	points  map[boxKey]cornerfamily.Vec
	corners map[boxKey]*box
	arcs    map[boxKey]cornerfamily.Arc
	walls   map[boxKey]*box
}

// amount is the amount at tick n of [0, d].
func (s *strips) amount(n uint32) cornerfamily.IV {
	if v, ok := s.amounts[n]; ok {
		return v
	}
	q := big.NewRat(int64(n), ticks)
	v := proofbound.PointInterval(q.Mul(q, s.d))
	s.amounts[n] = v
	return v
}

// point is corner ci of loop li at the amount of tick n.
func (s *strips) point(li, ci int, n uint32) (cornerfamily.Vec, error) {
	k := boxKey{li: li, i: ci, t: span{n, n}}
	if v, ok := s.points[k]; ok {
		return v, nil
	}
	v, err := s.family.Loops[li].Corners[ci].At(s.amount(n))
	if err != nil {
		return cornerfamily.Vec{}, err
	}
	s.points[k] = v
	return v, nil
}

// cornerBox encloses corner ci over the amounts t: its two ends and the points
// between them where a coordinate turns. Evaluating the curve over the whole
// range at once is many times wider than the curve.
func (s *strips) cornerBox(li, ci int, t span) (*box, error) {
	k := boxKey{li: li, i: ci, t: t}
	if v, ok := s.corners[k]; ok {
		return v, nil
	}
	first, err := s.point(li, ci, t.lo)
	if err != nil {
		return nil, err
	}
	last, err := s.point(li, ci, t.hi)
	if err != nil {
		return nil, err
	}
	c := &s.family.Loops[li].Corners[ci]
	u, v := cornerfamily.Hull(first[0], last[0]), cornerfamily.Hull(first[1], last[1])
	zero, one := cornerfamily.Q(0, 1), cornerfamily.Q(1, 1)
	lo, hi := s.amount(t.lo), s.amount(t.hi)
	for _, g := range [2][2]cornerfamily.IV{{one, zero}, {zero, one}} {
		turns, err := c.Turns(g[0], g[1], zero, hi)
		if err != nil {
			return nil, err
		}
		for _, turn := range turns {
			if turn[2].Hi.Cmp(lo.Lo) >= 0 {
				u, v = cornerfamily.Hull(u, turn[0]), cornerfamily.Hull(v, turn[1])
			}
		}
	}
	out := &box{u: u, v: v}
	s.corners[k] = out
	return out, nil
}

// arc is arc wall wi of loop li over the amounts t. The angle of each end of the
// arc is monotone in the amount, and so is its radius, so the two ends of the
// range hold all three.
func (s *strips) arc(li, wi int, t span) (cornerfamily.Arc, error) {
	k := boxKey{li: li, i: wi, t: t}
	if v, ok := s.arcs[k]; ok {
		return v, nil
	}
	cl := &s.family.Loops[li]
	w := &cl.Walks[wi]
	var out cornerfamily.Arc
	if t.lo == t.hi {
		a, err := cl.ArcOf(w, s.amount(t.lo))
		if err != nil {
			return cornerfamily.Arc{}, err
		}
		out = a
	} else {
		first, err := s.arc(li, wi, span{t.lo, t.lo})
		if err != nil {
			return cornerfamily.Arc{}, err
		}
		last, err := s.arc(li, wi, span{t.hi, t.hi})
		if err != nil {
			return cornerfamily.Arc{}, err
		}
		start := cornerfamily.Hull(first.Start, last.Start)
		end := cornerfamily.Hull(cornerfamily.Add(first.Start, first.Sweep), cornerfamily.Add(last.Start, last.Sweep))
		out = first
		out.Radius = cornerfamily.Hull(first.Radius, last.Radius)
		out.Start, out.Sweep = start, cornerfamily.Sub(end, start)
	}
	s.arcs[k] = out
	return out, nil
}

// boxOf encloses piece p over the amounts t.
func (s *strips) boxOf(p piece, t span) (*box, error) {
	k := boxKey{li: p.li, i: p.wi, f: p.f, t: t}
	if v, ok := s.walls[k]; ok {
		return v, nil
	}
	out, err := s.enclose(p, t)
	if err != nil {
		return nil, err
	}
	s.walls[k] = out
	return out, nil
}

func (s *strips) enclose(p piece, t span) (*box, error) {
	w := &s.family.Loops[p.li].Walks[p.wi]
	lo, hi := big.NewRat(int64(p.f.lo), ticks), big.NewRat(int64(p.f.hi), ticks)
	if w.IsCircular() {
		arc, err := s.arc(p.li, p.wi, t)
		if err != nil {
			return nil, err
		}
		q, err := arc.At(proofbound.Interval(lo, hi))
		if err != nil {
			return nil, err
		}
		return &box{u: q[0], v: q[1]}, nil
	}
	a, err := s.cornerBox(p.li, w.From, t)
	if err != nil {
		return nil, err
	}
	b, err := s.cornerBox(p.li, w.To, t)
	if err != nil {
		return nil, err
	}
	// The point is linear in the fraction, so the two ends of the piece hold it.
	at := func(f *big.Rat) (cornerfamily.IV, cornerfamily.IV) {
		k := proofbound.PointInterval(f)
		return cornerfamily.Add(a.u, cornerfamily.Mul(cornerfamily.Sub(b.u, a.u), k)),
			cornerfamily.Add(a.v, cornerfamily.Mul(cornerfamily.Sub(b.v, a.v), k))
	}
	u0, v0 := at(lo)
	u1, v1 := at(hi)
	return &box{u: cornerfamily.Hull(u0, u1), v: cornerfamily.Hull(v0, v1)}, nil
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

// pairs is the halving over one family, with the work it has spent.
type pairs struct {
	*strips
	work int
}

// apart proves that pieces a and b stay apart over the amounts t.
func (s *pairs) apart(a, b piece, t span, depth int) bool {
	s.work++
	if s.work > clearWork || survey2d.WallBudgetStep(s.budget) != nil {
		return false
	}
	x, err := s.boxOf(a, t)
	if err != nil {
		return false
	}
	y, err := s.boxOf(b, t)
	if err != nil {
		return false
	}
	if x.apart(y) {
		return true
	}
	if depth == 0 {
		return false
	}
	// The width is in millimetres, like the boxes' sizes: amount gives d times
	// the tick's fraction, not the fraction.
	width := new(big.Rat).Sub(s.amount(t.hi).Lo, s.amount(t.lo).Lo)
	if proofbound.RatFloatUp(width) >= max(x.size(), y.size()) {
		half := t.halves()
		return s.apart(a, b, half[0], depth-1) && s.apart(a, b, half[1], depth-1)
	}
	if x.size() >= y.size() {
		half := a.f.halves()
		first, second := a, a
		first.f, second.f = half[0], half[1]
		return s.apart(first, b, t, depth-1) && s.apart(second, b, t, depth-1)
	}
	half := b.f.halves()
	first, second := b, b
	first.f, second.f = half[0], half[1]
	return s.apart(a, first, t, depth-1) && s.apart(a, second, t, depth-1)
}

func clearStrips(budget *proofbound.WorkBudget, family *cornerfamily.Family, d *big.Rat) bool {
	var walls []piece
	for li := range family.Loops {
		for wi := range family.Loops[li].Walks {
			walls = append(walls, piece{li, wi, span{0, ticks}})
		}
	}
	s := &strips{
		family: family, d: d, budget: budget,
		amounts: map[uint32]cornerfamily.IV{},
		points:  map[boxKey]cornerfamily.Vec{},
		corners: map[boxKey]*box{},
		arcs:    map[boxKey]cornerfamily.Arc{},
		walls:   map[boxKey]*box{},
	}
	p := &pairs{strips: s}
	all := span{0, ticks}
	for i, a := range walls {
		for _, b := range walls[i+1:] {
			n := len(family.Loops[a.li].Walks)
			if a.li == b.li && (b.wi == (a.wi+1)%n || a.wi == (b.wi+1)%n) {
				continue
			}
			if !moves(&family.Loops[a.li], a.wi) && !moves(&family.Loops[b.li], b.wi) {
				continue
			}
			if !p.apart(a, b, all, clearDepth) {
				return false
			}
		}
	}
	return true
}
