package turnedoutline

import "slices"

// grid is the half plane of radius and height cut along every radius and height the two parts hold. Cell (i, j) spans
// r[i] to r[i+1] and z[j] to z[j+1]; r starts at the axis.
type grid struct {
	r, z []float64
}

// mask states which cells a region fills.
type mask struct {
	nr, nz int
	in     []bool
}

func (m mask) at(i, j int) bool { return i >= 0 && j >= 0 && i < m.nr && j < m.nz && m.in[j*m.nr+i] }

func newMask(nr, nz int) mask { return mask{nr: nr, nz: nz, in: make([]bool, nr*nz)} }

func gridOf(a, b part) grid {
	g := grid{r: []float64{0}}
	for _, c := range slices.Concat(a.rects, b.rects) {
		g.r, g.z = append(g.r, c.r0, c.r1), append(g.z, c.z0, c.z1)
	}
	g.r, g.z = sorted(g.r), sorted(g.z)
	return g
}

func (g grid) fill(rects []rect) mask {
	m := newMask(len(g.r)-1, len(g.z)-1)
	for _, c := range rects {
		for j := range m.nz {
			for i := range m.nr {
				if c.r0 <= g.r[i] && g.r[i+1] <= c.r1 && c.z0 <= g.z[j] && g.z[j+1] <= c.z1 {
					m.in[j*m.nr+i] = true
				}
			}
		}
	}
	return m
}

// apart reports whether no rectangle of a shares a point with one of b, edges and corners included.
func apart(a, b []rect) bool {
	for _, x := range a {
		for _, y := range b {
			if x.r0 <= y.r1 && y.r0 <= x.r1 && x.z0 <= y.z1 && y.z0 <= x.z1 {
				return false
			}
		}
	}
	return true
}

// plain reports whether the region is a solid that its pieces state: no two cells meet at a corner alone, and no empty
// cell is shut in. A shut cell is a void, which one outline cannot state.
func (m mask) plain() bool {
	for j := 1; j < m.nz; j++ {
		for i := 1; i < m.nr; i++ {
			a, b, c, d := m.at(i-1, j-1), m.at(i, j-1), m.at(i-1, j), m.at(i, j)
			if a == d && b == c && a != b {
				return false
			}
		}
	}
	// Flood the empty cells from beyond the far radius and both heights; nothing enters across the axis.
	seen := newMask(m.nr+1, m.nz+2)
	stack := [][2]int{{m.nr, 0}}
	for len(stack) > 0 {
		p := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		i, j := p[0], p[1]
		if i < 0 || j < 0 || i >= seen.nr || j >= seen.nz || seen.at(i, j) || m.at(i, j-1) {
			continue
		}
		seen.in[j*seen.nr+i] = true
		stack = append(stack, [2]int{i - 1, j}, [2]int{i + 1, j}, [2]int{i, j - 1}, [2]int{i, j + 1})
	}
	for j := range m.nz {
		for i := range m.nr {
			if !m.at(i, j) && !seen.at(i, j+1) {
				return false
			}
		}
	}
	return true
}

// pieces splits the region into the parts whose cells share sides.
func (m mask) pieces() []mask {
	var out []mask
	done := newMask(m.nr, m.nz)
	for start := range m.in {
		if !m.in[start] || done.in[start] {
			continue
		}
		piece := newMask(m.nr, m.nz)
		stack := [][2]int{{start % m.nr, start / m.nr}}
		for len(stack) > 0 {
			p := stack[len(stack)-1]
			stack = stack[:len(stack)-1]
			i, j := p[0], p[1]
			if !m.at(i, j) || done.at(i, j) {
				continue
			}
			done.in[j*m.nr+i], piece.in[j*m.nr+i] = true, true
			stack = append(stack, [2]int{i - 1, j}, [2]int{i + 1, j}, [2]int{i, j - 1}, [2]int{i, j + 1})
		}
		out = append(out, piece)
	}
	return out
}

// corners walks a plain piece's outline with the piece on its left, radius rightward and height upward, and lists the
// grid points where it turns.
func (m mask) corners() [][2]int {
	next := map[[2]int][2]int{}
	start, found := [2]int{}, false
	for j := range m.nz {
		for i := range m.nr {
			if !m.at(i, j) {
				continue
			}
			if !found {
				start, found = [2]int{i, j}, true // the lowest cell's lower corner nearest the axis is a turn
			}
			if !m.at(i, j-1) {
				next[[2]int{i, j}] = [2]int{i + 1, j}
			}
			if !m.at(i+1, j) {
				next[[2]int{i + 1, j}] = [2]int{i + 1, j + 1}
			}
			if !m.at(i, j+1) {
				next[[2]int{i + 1, j + 1}] = [2]int{i, j + 1}
			}
			if !m.at(i-1, j) {
				next[[2]int{i, j + 1}] = [2]int{i, j}
			}
		}
	}
	var out [][2]int
	from, at := start, next[start]
	out = append(out, start)
	for at != start && len(out) <= len(next) {
		to := next[at]
		if (at[0]-from[0] == 0) != (to[0]-at[0] == 0) {
			out = append(out, at)
		}
		from, at = at, to
	}
	return out
}
