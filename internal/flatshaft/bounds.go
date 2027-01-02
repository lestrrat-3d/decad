package flatshaft

import (
	"math"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/measurement"
)

// This file states the box of the result. Along an axis of the world the shaft reaches as far as it did, or less where a flat
// took its farthest point (agent-docs/flat-shaft-design.md §4).

// bounds narrows the body's box to what the flats leave.
func (b *builder) bounds() bool {
	was := b.body.Bounds
	bound := was.Bound.Base()
	axes := [3]r3.Vec{r3.NewVec(1, 0, 0), r3.NewVec(0, 1, 0), r3.NewVec(0, 0, 1)}
	lo := [3]float64{was.Min.X, was.Min.Y, was.Min.Z}
	hi := [3]float64{was.Max.X, was.Max.Y, was.Max.Z}
	for k, axis := range axes {
		for _, sign := range [2]float64{1, -1} {
			held := hi[k]
			if sign < 0 {
				held = -lo[k]
			}
			reach, ok := b.reach(axis.Scale(sign), held, was.Bound.Base())
			if !ok {
				return false
			}
			at, off := held, intervaljet.Up(held-reach.Lo) // the result goes no farther than the shaft did
			if off > 4*was.Bound.Base()+0x1p-30 {
				at = (reach.Lo + reach.Hi) / 2
				off = intervaljet.Up(max(reach.Hi-at, at-reach.Lo))
			}
			bound = max(bound, off)
			if sign < 0 {
				lo[k] = -at
			} else {
				hi[k] = at
			}
		}
	}
	b.body.Bounds = measurement.Box{Min: r3.NewVec(lo[0], lo[1], lo[2]), Max: r3.NewVec(hi[0], hi[1], hi[2]),
		Exactness: measurement.ExactnessOf(bound), Bound: units.Millimeters(bound)}
	return true
}

// The search for the farthest place of a cut wall halves heights until no more than reachTol of it is open.
const (
	reachTol   = 0x1p-36
	reachCells = 1 << 12
)

// reach encloses how far the result goes along the world's unit vector way. The shaft goes as far as held, to within bound. ok
// is false where a curved part of the meridian may set that place and is not proven to.
func (b *builder) reach(way r3.Vec, held, bound float64) (iv, bool) {
	p := b.Frame.Place(b.Frame.Origin().Add(way), 0)
	rise := p[2]
	flat, ok := p[0].Sq().Add(p[1].Sq()).Sqrt()
	if !ok {
		flat = iv{Hi: intervaljet.Up(math.Hypot(p[0].Abs(), p[1].Abs()))}
	}
	base := b.Frame.Origin().Dot(way)
	slack := intervaljet.Up(4*b.Frame.Pad + (math.Abs(base)+math.Abs(held))*0x1p-48)
	disc := func(r, z iv) iv { return r.Mul(flat).Add(z.Mul(rise)) }
	best := iv{Lo: math.Inf(-1), Hi: math.Inf(-1)}
	take := func(x iv) { best = iv{Lo: max(best.Lo, x.Lo), Hi: max(best.Hi, x.Hi)} }

	type cell struct {
		piece  Piece
		flat   int
		lo, hi float64
	}
	var cells []cell
	touched := make([][2]bool, len(b.Walls))
	for i, f := range b.flats {
		for _, q := range f.pieces {
			cells = append(cells, cell{q, i, q.Ends[0].Lo, q.Ends[1].Hi})
			for end, stop := range q.stops {
				if stop == atJoint {
					touched[q.Wall][end] = true
				} else if stop != atFold { // just beyond the flat the whole circle is left
					take(disc(q.Round.Value(q.Ends[end]), q.Ends[end]))
				}
			}
		}
	}
	for i, w := range b.Walls {
		for end, gone := range touched[i] {
			if !gone {
				take(disc(w.radius(end), w.Ends[end]))
			}
		}
	}
	most := iv{Lo: intervaljet.Down(held - bound), Hi: intervaljet.Up(held + bound)}
	if kept := best.Lo + base - slack; kept >= most.Lo-slack {
		return iv{Lo: intervaljet.Down(kept), Hi: most.Hi}, true
	}
	if !b.shaft.lined {
		lines := math.Inf(-1)
		for _, w := range b.Walls {
			lines = max(lines, disc(w.radius(0), w.Ends[0]).Hi, disc(w.radius(1), w.Ends[1]).Hi)
		}
		return most, intervaljet.Up(lines+base+slack) < most.Lo // a curved part sets it, and no flat meets one
	}
	// Between its two rails the circle is gone. slice encloses how far what is left of the circles in z goes.
	slice := func(c cell, z iv) iv {
		r, off := c.piece.Round.Value(z), c.piece.Off.Value(z)
		dir, side := b.Dir(c.flat)
		u, v := p[0].Mul(dir[0]).Add(p[1].Mul(dir[1])), p[0].Mul(side[0]).Add(p[1].Mul(side[1]))
		room := r.Sub(off).Mul(r.Add(off))
		room.Lo, room.Hi = max(room.Lo, 0), max(room.Hi, 0)
		half, _ := room.Sqrt()
		corner := off.Mul(u).Add(half.Mul(iv{Lo: max(v.Lo, -v.Hi, 0), Hi: v.Abs()}))
		whole := r.Mul(flat)
		switch lead := r.Mul(u).Sub(off.Mul(flat)); { // positive where the circle's farthest point is gone
		case lead.Hi <= 0:
			corner = whole
		case lead.Lo < 0:
			corner = corner.Hull(whole)
		}
		return corner.Add(z.Mul(rise))
	}
	open := math.Inf(-1)
	for n := 0; len(cells) != 0; n++ {
		c := cells[len(cells)-1]
		cells = cells[:len(cells)-1]
		over := slice(c, iv{Lo: c.lo, Hi: c.hi})
		m := c.lo + (c.hi-c.lo)/2
		best.Lo = max(best.Lo, slice(c, pt(min(max(m, c.piece.Ends[0].Hi), c.piece.Ends[1].Lo))).Lo)
		if over.Hi <= best.Lo+reachTol || n > reachCells || m <= c.lo || m >= c.hi {
			open = max(open, over.Hi)
			continue
		}
		left, right := c, c
		left.hi, right.lo = m, m
		cells = append(cells, left, right)
	}
	best.Hi = max(best.Hi, open)
	out := best.Add(pt(base)).Add(iv{Lo: -slack, Hi: slack})
	return iv{Lo: out.Lo, Hi: min(out.Hi, most.Hi)}, out.Lo <= out.Hi && !math.IsInf(out.Lo, 0)
}
