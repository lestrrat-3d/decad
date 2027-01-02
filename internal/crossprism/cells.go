package crossprism

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
)

// This file turns the slabs into faces and edges. Each slab has four wall cells and four corner lines, and each level a
// grid of level cells. Cells of one surface that meet join, the lines between them go, and lines of one pair of faces
// that meet at a point nothing else touches are one edge (agent-docs/cross-extrusion-design.md §4).

// cell is a wall of a slab, or a gap of V by a gap of U of a level where the material ends.
type cell struct {
	wall       bool
	slab, side int
	level      int
	gapV, gapU int
	up         bool // the material lies below the level
}

// use is one cell beside a line. ahead tells whether the cell's outline, counterclockwise seen from outside in a
// right-handed (u, v, w), runs the way the line does.
type use struct {
	cell  int
	ahead bool
}

// line is a corner of a slab, from its lower level to its upper one, or a stretch of a level along u or v.
type line struct {
	from, to int // places in layout.corners
	uses     []use
	corner   bool
	slab     int
	p, q     int // the corner's sides of v and of u
	level    int
	alongU   bool
	at, gap  int // the entry of the other coordinate the line stands at, and its gap along its own
}

// corner names a point by its level and its entries in V and U.
type corner struct{ level, v, u int }

// strand is an edge of the body: lines end to end. turned tells which of them run against it.
type strand struct {
	lines    []int
	turned   []bool
	from, to int
	faces    [2]int // the faces beside it
	ahead    [2]bool
}

type layout struct {
	cells   []cell
	lines   []line
	corners []corner
	face    []int // the face of each cell, as the first cell that joined it
	strands []strand
}

func (p Payload) layout() (*layout, error) {
	l := new(layout)
	index := map[corner]int{}
	at := func(level, v, u int) int {
		c := corner{level, v, u}
		i, ok := index[c]
		if !ok {
			i = len(l.corners)
			index[c] = i
			l.corners = append(l.corners, c)
		}
		return i
	}
	for k := range p.Slabs {
		for s := range sides {
			l.cells = append(l.cells, cell{wall: true, slab: k, side: s})
		}
	}
	wall := func(slab, side int) int { return sides*slab + side }
	// A high wall's outline runs up its low corner and down its high one for v, and the other way round for u.
	for k := range p.Slabs {
		low, high := p.Levels[k].Above, p.Levels[k+1].Below
		for s := range 2 {
			for t := lowU; t <= highU; t++ {
				up := (s == highV) == (t == lowU)
				l.lines = append(l.lines, line{corner: true, slab: k, p: s, q: t,
					from: at(k, low[s], low[t]), to: at(k+1, high[s], high[t]),
					uses: []use{{wall(k, s), up}, {wall(k, t), !up}}})
			}
		}
	}
	for j, level := range p.Levels {
		grid := map[[2]int]int{}
		inside := func(row [sides]int, v, u int) bool {
			return row[lowV] >= 0 && v >= row[lowV] && v < row[highV] && u >= row[lowU] && u < row[highU]
		}
		for v := range len(level.V) - 1 {
			for u := range len(level.U) - 1 {
				below, above := inside(level.Below, v, u), inside(level.Above, v, u)
				if below != above {
					grid[[2]int{v, u}] = len(l.cells)
					l.cells = append(l.cells, cell{level: j, gapV: v, gapU: u, up: below})
				}
			}
		}
		// beside lists the walls that stand on or hang from the line at an entry of one coordinate, over a gap of the other.
		beside := func(uses []use, low, across, entry, gap int) []use {
			for _, r := range []struct {
				row  [sides]int
				slab int
				foot bool
			}{{level.Below, j - 1, false}, {level.Above, j, true}} {
				if r.row[lowV] < 0 || gap < r.row[across] || gap >= r.row[across+1] {
					continue
				}
				for s := low; s < low+2; s++ {
					if r.row[s] == entry {
						// A high v wall's foot runs against u and its top with it. A high u wall's foot runs with v.
						uses = append(uses, use{wall(r.slab, s), (s == highV || s == lowU) != r.foot})
					}
				}
			}
			return uses
		}
		for v := range level.V {
			for u := range len(level.U) - 1 {
				e := line{level: j, alongU: true, at: v, gap: u}
				e.uses = beside(nil, lowV, lowU, v, u)
				if c, ok := grid[[2]int{v, u}]; ok {
					e.uses = append(e.uses, use{c, l.cells[c].up})
				}
				if c, ok := grid[[2]int{v - 1, u}]; ok {
					e.uses = append(e.uses, use{c, !l.cells[c].up})
				}
				if len(e.uses) != 0 {
					e.from, e.to = at(j, v, u), at(j, v, u+1)
					l.lines = append(l.lines, e)
				}
			}
		}
		for u := range level.U {
			for v := range len(level.V) - 1 {
				e := line{level: j, at: u, gap: v}
				e.uses = beside(nil, lowU, lowV, u, v)
				if c, ok := grid[[2]int{v, u}]; ok {
					e.uses = append(e.uses, use{c, !l.cells[c].up})
				}
				if c, ok := grid[[2]int{v, u - 1}]; ok {
					e.uses = append(e.uses, use{c, l.cells[c].up})
				}
				if len(e.uses) != 0 {
					e.from, e.to = at(j, v, u), at(j, v+1, u)
					l.lines = append(l.lines, e)
				}
			}
		}
	}
	for _, e := range l.lines {
		if len(e.uses) != 2 || e.uses[0].ahead == e.uses[1].ahead {
			return nil, fmt.Errorf(`%w: the common part touches itself along a line`, decaderr.ErrUnsupported)
		}
	}
	l.join(p)
	l.chain(p)
	return l, nil
}

// join makes one face of the cells of one surface that share a line.
func (l *layout) join(p Payload) {
	l.face = make([]int, len(l.cells))
	for i := range l.face {
		l.face[i] = i
	}
	find := func(i int) int {
		for l.face[i] != i {
			i = l.face[i]
		}
		return i
	}
	for _, e := range l.lines {
		a, b := l.cells[e.uses[0].cell], l.cells[e.uses[1].cell]
		same := false
		switch {
		case e.corner || a.wall != b.wall:
		case !a.wall:
			same = a.up == b.up
		default:
			wa, wb := p.Slabs[a.slab][a.side], p.Slabs[b.slab][b.side]
			same = wa.Flat && wb.Flat || !wa.Flat && !wb.Flat && wa.Carrier == wb.Carrier
		}
		if i, j := find(e.uses[0].cell), find(e.uses[1].cell); same && i != j {
			l.face[max(i, j)] = min(i, j)
		}
	}
	for i := range l.face {
		l.face[i] = find(i)
	}
}

// chain strings the lines that still part two faces into edges. An edge ends where two round walls both run level: the
// line that goes on from there, between the same two faces, leaves in another direction.
func (l *layout) chain(p Payload) {
	type pair [2]int
	pairs := make([]pair, len(l.lines))
	touch := make([][]int, len(l.corners))
	open := make([]bool, len(l.lines))
	for i, e := range l.lines {
		a, b := l.face[e.uses[0].cell], l.face[e.uses[1].cell]
		if a == b {
			continue
		}
		open[i], pairs[i] = true, pair{min(a, b), max(a, b)}
		touch[e.from], touch[e.to] = append(touch[e.from], i), append(touch[e.to], i)
	}
	level := func(i, at int) bool {
		e, pole := l.lines[i], -1
		if !e.corner {
			return false
		}
		if l.corners[at].level > e.slab {
			pole = 1
		}
		return p.Slabs[e.slab][e.p].Pole == pole && p.Slabs[e.slab][e.q].Pole == pole
	}
	// next is the line that goes on from i at a corner where only the two meet.
	next := func(i, at int) int {
		t := touch[at]
		if len(t) != 2 || pairs[t[0]] != pairs[t[1]] || level(t[0], at) || level(t[1], at) {
			return -1
		}
		return t[0] + t[1] - i
	}
	for i := range l.lines {
		if !open[i] {
			continue
		}
		// Go back to the edge's first line, or round to i.
		first, at := i, l.lines[i].from
		for {
			back := next(first, at)
			if back < 0 || back == i {
				break
			}
			first, at = back, l.lines[back].from+l.lines[back].to-at
		}
		s := strand{from: at}
		for e := first; e >= 0 && open[e]; {
			open[e] = false
			turned := l.lines[e].from != at
			s.lines, s.turned = append(s.lines, e), append(s.turned, turned)
			at = l.lines[e].from + l.lines[e].to - at
			s.to = at
			e = next(e, at)
		}
		head := l.lines[s.lines[0]]
		for k, u := range head.uses {
			s.faces[k], s.ahead[k] = l.face[u.cell], u.ahead != s.turned[0]
		}
		l.strands = append(l.strands, s)
	}
}
