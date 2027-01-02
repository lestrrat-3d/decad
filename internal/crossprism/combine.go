package crossprism

import (
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
)

// clip keeps what of o lies between the two caps of the other extrusion. The cut of a flat wall or of a quarter circle by
// a line of constant v is one root, whose place in w is enclosed here because the levels of both outlines are compared
// with it (agent-docs/cross-extrusion-design.md §3).
func (g *gates) clip(o *outline, caps [2]side) bool {
	ends := [2]mark{markOf(caps[0].at), markOf(caps[1].at)}
	for i := 0; i < len(o.slabs); i++ {
		if len(o.slabs) > 8*maxWalls {
			return false
		}
		var cut *mark
		var met [2]*mark // what each wall reaches there
		for k, s := range o.slabs[i] {
			for c := range ends {
				from, okFrom := g.compare(g.at(s, 0, o.levels[i]), ends[c])
				to, okTo := g.compare(g.at(s, 1, o.levels[i+1]), ends[c])
				if !okFrom || !okTo {
					return false
				}
				if from*to >= 0 {
					continue
				}
				at := g.root(s.curve, ends[c].q)
				if cut != nil {
					order, ok := g.compare(at, *cut)
					if !ok {
						return false
					}
					if order > 0 {
						continue
					}
					if order < 0 {
						met = [2]*mark{}
					}
				}
				cut, met[k] = &at, &ends[c]
			}
		}
		if cut == nil {
			continue
		}
		if order, ok := g.compare(o.levels[i], *cut); !ok || order >= 0 {
			return false
		}
		if order, ok := g.compare(*cut, o.levels[i+1]); !ok || order >= 0 {
			return false
		}
		g.delta = intervaljet.Up(g.delta + cut.err)
		low, high := o.slabs[i], o.slabs[i]
		for k := range low {
			low[k].ends[1], high[k].ends[0] = met[k], met[k]
			low[k].pole, high[k].pole = min(low[k].pole, 0), max(high[k].pole, 0)
		}
		o.slabs[i] = low
		o.slabs = slices.Insert(o.slabs, i+1, high)
		o.levels = slices.Insert(o.levels, i+1, *cut)
	}
	first, last := -1, -1
	for i := range o.slabs {
		order := func(k, c int) int {
			from, _ := g.compare(g.at(o.slabs[i][k], 0, o.levels[i]), ends[c])
			to, _ := g.compare(g.at(o.slabs[i][k], 1, o.levels[i+1]), ends[c])
			return from + to
		}
		if order(1, 0) <= 0 || order(0, 1) >= 0 {
			continue
		}
		if first < 0 {
			first = i
		} else if last != i-1 {
			return false // the part between the caps falls apart
		}
		last = i
		for k := range 2 {
			away := order(k, k)
			if k == 0 {
				away = -away
			}
			if away > 0 {
				o.slabs[i][k] = caps[k]
			} else if away == 0 {
				both := *o.slabs[i][k].curve
				both.faces = append(slices.Clone(both.faces), caps[k].faces...)
				o.slabs[i][k].curve = &both
			}
		}
	}
	if first < 0 {
		return false
	}
	o.levels, o.slabs = o.levels[first:last+2], o.slabs[first:last+1]
	for i, s := range o.slabs { // the outline is nowhere pinched between two levels
		for end := range 2 {
			level := o.levels[i+end]
			if order, ok := g.compare(g.at(s[0], end, level), g.at(s[1], end, level)); !ok || order > 0 {
				return false
			}
		}
		if !g.apart(s, o.levels[i], o.levels[i+1]) {
			return false
		}
	}
	for i := range len(o.slabs) - 1 { // nor at a level inside it
		for _, at := range [2]struct{ slab, end int }{{i, 1}, {i + 1, 0}} {
			s := o.slabs[at.slab]
			order, ok := g.compare(g.at(s[0], at.end, o.levels[i+1]), g.at(s[1], at.end, o.levels[i+1]))
			if !ok || order >= 0 {
				return false
			}
		}
	}
	return true
}

// root is the w at which the quarter circle c stands at v.
func (g *gates) root(c *curve, v *big.Rat) mark {
	square, away := exact(c.radius), new(big.Rat).Sub(v, c.at)
	square.Mul(square, square)
	square.Sub(square, away.Mul(away, away))
	across := *c
	across.at, across.mid = c.mid, c.at
	m := across.crossing(c.up, markOf(v))
	m.surd = &surd{mid: c.mid, square: square, up: c.up}
	return m
}

// combine lays the two outlines over each other.
func (g *gates) combine(out *Payload, p, q *outline) bool {
	low, high := p.levels[0], p.levels[len(p.levels)-1]
	if order, ok := g.compare(q.levels[0], low); !ok {
		return false
	} else if order > 0 {
		low = q.levels[0]
	}
	if order, ok := g.compare(q.levels[len(q.levels)-1], high); !ok {
		return false
	} else if order < 0 {
		high = q.levels[len(q.levels)-1]
	}
	all, ok := g.sorted(slices.Concat(p.levels, q.levels))
	if !ok {
		return false
	}
	var levels []mark
	for _, l := range all {
		if l.f >= low.f && l.f <= high.f {
			levels = append(levels, l)
		}
	}
	if len(levels) < 2 {
		return false
	}
	slabs := make([][sides]side, len(levels)-1)
	for i := range slabs {
		middle := levels[i].f/2 + levels[i+1].f/2
		for n, o := range [2]*outline{p, q} {
			at := slices.IndexFunc(o.levels, func(l mark) bool { return l.f > middle }) - 1
			for k, s := range o.slabs[at] {
				g.trim(&s, o.levels[at], o.levels[at+1], levels[i], levels[i+1])
				slabs[i][2*n+k] = s
			}
		}
		if opposed(slabs[i]) {
			return false
		}
	}
	for i, l := range levels {
		level := Level{W: l.held()}
		for n, o := range [2]*outline{p, q} {
			var marks []mark
			var from [4]*curve
			var place [4]int
			for e := range place {
				place[e] = -1
				slab, end := i-1, 1
				if e >= 2 {
					slab, end = i, 0
				}
				if slab < 0 || slab == len(slabs) {
					continue
				}
				s := slabs[slab][2*n+e%2]
				from[e] = s.curve
				m := g.at(s, end, l)
				for k := range marks {
					order, ok := g.compare(marks[k], m)
					if !ok && !slices.ContainsFunc(from[:e], func(c *curve) bool { return c == s.curve }) {
						return false
					}
					if !ok || order == 0 {
						place[e] = k
					}
				}
				if place[e] < 0 {
					place[e] = len(marks)
					marks = append(marks, m)
				}
			}
			rank := make([]int, len(marks))
			for a := range marks {
				for b := range marks {
					if marks[b].f < marks[a].f {
						rank[a]++
					}
				}
			}
			held := make([]Coordinate, len(marks))
			for a, m := range marks {
				held[rank[a]] = m.held()
			}
			for e, k := range place {
				at := -1
				if k >= 0 {
					at = rank[k]
				}
				if e < 2 {
					level.Below[2*n+e] = at
				} else {
					level.Above[2*n+e-2] = at
				}
			}
			names := make([][]int, max(0, len(held)-1))
			for k := range names {
				middle := held[k].Value/2 + held[k+1].Value/2
				for _, f := range o.flats {
					if order, ok := g.compare(f.at, l); ok && order == 0 && f.from.f < middle && middle < f.to.f {
						names[k] = append(names[k], f.face)
					}
				}
			}
			if n == 0 {
				level.V, level.FlatV = held, names
			} else {
				level.U, level.FlatU = held, names
			}
		}
		g.delta = intervaljet.Up(g.delta + l.err)
		out.Levels = append(out.Levels, level)
	}
	slip, moved := 0.0, map[int]float64{}
	for _, s := range slabs {
		var walls [sides]Wall
		for k, c := range s {
			at := markOf(c.at)
			w := Wall{Flat: c.flat, At: at.f, Error: at.err, Carrier: c.carrier, Faces: c.faces, Pole: c.pole}
			if !c.flat {
				w.Mid, w.Radius, w.Sign = markOf(c.mid).f, c.radius, c.sign
			}
			slip, moved[c.carrier] = max(slip, at.err), c.moved
			walls[k] = w
		}
		out.Slabs = append(out.Slabs, walls)
	}
	g.delta = intervaljet.Up(g.delta + slip)
	for _, m := range moved {
		slip = intervaljet.Up(slip + m)
	}
	out.Moved = slip
	return true
}

// opposed reports that at one end of the slab a wall of each outline runs level and the two face opposite ways. Between
// them the body thins to nothing, and no mesh of it would stay near both.
func opposed(s [sides]side) bool {
	bulges := func(k int) bool { return (s[k].sign > 0) == (k%2 == 1) }
	for p := lowV; p <= highV; p++ {
		for q := lowU; q <= highU; q++ {
			if s[p].pole != 0 && s[p].pole == s[q].pole && bulges(p) != bulges(q) {
				return true
			}
		}
	}
	return false
}
