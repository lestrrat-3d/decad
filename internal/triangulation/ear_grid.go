package triangulation

import (
	"context"
	"math"
)

// earGridMin is the fewest corners EarClip reads through an earGrid. Below it, making the grid can cost as much as
// the scan it saves, or more.
const earGridMin = 192

// earGrid sorts a polygon's corners into equal cells, so that an ear is tested against the corners near it alone. A
// corner outside the ear's box blocks nothing (earBlocked), so blocked answers as earBlocked does.
type earGrid struct {
	minU, minV     float64
	scaleU, scaleV float64 // cells per unit of length
	nx, ny         int
	// corners holds every corner by its slot, its place in the polygon the grid was made of, with its turn kept
	// current. slots[i] is the slot of the polygon's corner i as corners leave it.
	corners []earVertex
	slots   []int32
	// Cell c holds the slots items[start[c]:end[c]] of the corners still in the polygon.
	start, end, items []int32
}

// newEarGrid is the grid of corners, or nil where a coordinate or an extent is not finite, or where one cell would hold
// over a quarter of them: a fine feature on a wide face, which the grid would read no faster than the scan does.
func newEarGrid(corners []earVertex) *earGrid {
	low, high := corners[0].point, corners[0].point
	for _, v := range corners {
		p := v.point
		if math.IsNaN(p.U) || math.IsNaN(p.V) {
			return nil
		}
		low = Point2{U: min(low.U, p.U), V: min(low.V, p.V)}
		high = Point2{U: max(high.U, p.U), V: max(high.V, p.V)}
	}
	width, height := high.U-low.U, high.V-low.V
	if math.IsInf(width, 0) || math.IsInf(height, 0) || math.IsNaN(width) || math.IsNaN(height) {
		return nil
	}
	// About one corner a cell, in cells close to square.
	cells := len(corners)
	nx := 1
	if width > 0 && height > 0 {
		nx = max(1, min(cells, int(math.Sqrt(float64(cells)*(width/height)))))
	} else if width > 0 {
		nx = cells
	}
	g := earGrid{minU: low.U, minV: low.V, nx: nx, ny: max(1, cells/nx)}
	if width > 0 {
		g.scaleU = float64(g.nx) / width
	}
	if height > 0 {
		g.scaleV = float64(g.ny) / height
	}
	if math.IsInf(g.scaleU, 0) || math.IsInf(g.scaleV, 0) {
		return nil
	}
	// The cells are counted before anything else is allocated, so a crowded polygon pays for the counts alone.
	g.start = make([]int32, g.nx*g.ny+1)
	for _, v := range corners {
		c := g.cell(v.point) + 1
		g.start[c]++
		if int(g.start[c]) > len(corners)/4 {
			return nil
		}
	}
	for c := 1; c < len(g.start); c++ {
		g.start[c] += g.start[c-1]
	}
	g.corners = append([]earVertex(nil), corners...)
	g.slots = make([]int32, len(corners))
	g.items = make([]int32, len(corners))
	g.end = append([]int32(nil), g.start[:g.nx*g.ny]...)
	for slot, v := range corners {
		c := g.cell(v.point)
		g.slots[slot] = int32(slot)
		g.items[g.end[c]] = int32(slot)
		g.end[c]++
	}
	grid := g
	return &grid
}

// column and row never decrease as their coordinate grows, so a point of a box lies in a cell between the cells of the
// box's two corners.
func (g *earGrid) column(u float64) int { return max(0, min(g.nx-1, int((u-g.minU)*g.scaleU))) }

func (g *earGrid) row(v float64) int { return max(0, min(g.ny-1, int((v-g.minV)*g.scaleV))) }

func (g *earGrid) cell(p Point2) int { return g.row(p.V)*g.nx + g.column(p.U) }

// clip follows the clipping of corner i: it takes the new turns of its neighbours ip and in from idx, which still
// holds i, and drops i from its cell.
func (g *earGrid) clip(idx []earVertex, ip, i, in int) {
	g.corners[g.slots[ip]].turn, g.corners[g.slots[in]].turn = idx[ip].turn, idx[in].turn
	slot := g.slots[i]
	g.slots = append(g.slots[:i], g.slots[i+1:]...)
	c := g.cell(g.corners[slot].point)
	for k := g.start[c]; k < g.end[c]; k++ {
		if g.items[k] == slot {
			g.end[c]--
			g.items[k] = g.items[g.end[c]]
			return
		}
	}
}

// blocked is earBlocked over the cells the ear's box meets, or earBlocked itself where that box meets so many cells
// that the scan of the polygon is the shorter way.
func (g *earGrid) blocked(ctx context.Context, charge func(int) error, idx []earVertex, ip, i, in int,
	passCopies bool) (bool, error) {
	a, b, c := idx[ip].point, idx[i].point, idx[in].point
	lowU, highU := min(a.U, b.U, c.U), max(a.U, b.U, c.U)
	lowV, highV := min(a.V, b.V, c.V), max(a.V, b.V, c.V)
	left, right := g.column(lowU), g.column(highU)
	bottom, top := g.row(lowV), g.row(highV)
	if (right-left+1)*(top-bottom+1) > len(idx)/4 {
		return earBlocked(ctx, charge, idx, ip, i, in, passCopies)
	}
	if err := ctx.Err(); err != nil {
		return false, err
	}
	ab, bc, ca := newEarSide(a, b), newEarSide(b, c), newEarSide(c, a)
	sp, s, sn := g.slots[ip], g.slots[i], g.slots[in]
	for row := bottom; row <= top; row++ {
		for cell := row*g.nx + left; cell <= row*g.nx+right; cell++ {
			for _, slot := range g.items[g.start[cell]:g.end[cell]] {
				if slot == sp || slot == s || slot == sn {
					continue
				}
				vertex := &g.corners[slot]
				p, turn := vertex.point, vertex.turn
				if turn > 0 || (turn == 0 && (p == a || p == b || p == c)) {
					continue
				}
				if passCopies && (vertex.index == idx[ip].index || vertex.index == idx[i].index || vertex.index == idx[in].index) {
					continue
				}
				if p.U < lowU || p.U > highU || p.V < lowV || p.V > highV {
					continue
				}
				if earCovers(p, a, b, c, ab, bc, ca) {
					return true, nil
				}
			}
		}
	}
	return false, nil
}

// earCovers reports whether p, a point of the ear's box, lies in the ear a, b, c, whose sides are ab, bc and ca.
// earBlocked holds the same test in its loop, where a call would slow every small polygon.
func earCovers(p, a, b, c Point2, ab, bc, ca earSide) bool {
	first, second := ab.cross(p), bc.cross(p)
	switch {
	case first < 0:
		return !(second > 0) && !(ca.cross(p) > 0)
	case first > 0:
		return !(second < 0) && !(ca.cross(p) < 0)
	default:
		return pointInTri(p, a, b, c)
	}
}
