package turnedoutline

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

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

// fill marks the cells each rectangle spans. Every side of a rectangle is a line of the grid, so its cells are found by
// search, and budget counts one step for each.
func (g grid) fill(budget *proofbound.WorkBudget, rects []rect) (mask, error) {
	m := newMask(len(g.r)-1, len(g.z)-1)
	for _, c := range rects {
		i0, _ := slices.BinarySearch(g.r, c.r0)
		i1, _ := slices.BinarySearch(g.r, c.r1)
		j0, _ := slices.BinarySearch(g.z, c.z0)
		j1, _ := slices.BinarySearch(g.z, c.z1)
		for j := j0; j < j1; j++ {
			for i := i0; i < i1; i++ {
				if err := budget.Step(); err != nil {
					return mask{}, err
				}
				m.in[j*m.nr+i] = true
			}
		}
	}
	return m, nil
}

// apart reports whether no filled cell of a shares a point with one of b, edges and corners included. Both are masks of
// one grid, so two cells share a point exactly where their indices differ by at most one each way.
func apart(a, b mask) bool {
	for j := range a.nz {
		for i := range a.nr {
			if !a.at(i, j) {
				continue
			}
			for dj := -1; dj <= 1; dj++ {
				for di := -1; di <= 1; di++ {
					if b.at(i+di, j+dj) {
						return false
					}
				}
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
