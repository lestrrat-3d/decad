package retainedblend

import "math"

// earGridMin is the fewest corners earClip reads through an earGrid. Below it, making the grid can cost as much as the
// scan it saves, or more.
const earGridMin = 192

// earGrid sorts a polygon's slots into equal cells, so that an ear is tested against the corners near it alone. A
// corner outside the ear's box blocks nothing (earBlocked). It is not internal/triangulation's grid, which reads that
// package's points and turns and serves its own choice of ears.
type earGrid struct {
	minU, minW     float64
	scaleU, scaleW float64 // cells per unit of length
	nu, nw         int
	// Cell c holds the slots items[start[c]:end[c]] still in the polygon.
	start, end, items []int32
}

// newEarGrid is the grid of the slots of poly, or nil where a coordinate or an extent is not finite, or where one cell
// would hold over a quarter of them: a fine feature on a wide face, which the grid would read no faster than the scan.
func newEarGrid(ps []pt2, poly []int) *earGrid {
	lowU, lowW, highU, highW := math.Inf(1), math.Inf(1), math.Inf(-1), math.Inf(-1)
	for _, v := range poly {
		p := ps[v]
		if !finitePt(p) {
			return nil
		}
		lowU, lowW, highU, highW = min(lowU, p.u), min(lowW, p.w), max(highU, p.u), max(highW, p.w)
	}
	width, height := highU-lowU, highW-lowW
	if math.IsInf(width, 0) || math.IsInf(height, 0) {
		return nil
	}
	// About one corner a cell, in cells close to square.
	cells := len(poly)
	nu := 1
	if width > 0 && height > 0 {
		nu = int(max(1, min(float64(cells), math.Sqrt(float64(cells)*(width/height)))))
	} else if width > 0 {
		nu = cells
	}
	g := &earGrid{minU: lowU, minW: lowW, nu: nu, nw: max(1, cells/nu)}
	if width > 0 {
		g.scaleU = float64(g.nu) / width
	}
	if height > 0 {
		g.scaleW = float64(g.nw) / height
	}
	if math.IsInf(g.scaleU, 0) || math.IsInf(g.scaleW, 0) {
		return nil
	}
	// The cells are counted before the slots are allocated, so a crowded polygon pays for the counts alone.
	g.start = make([]int32, g.nu*g.nw+1)
	for _, v := range poly {
		c := g.cell(ps[v]) + 1
		g.start[c]++
		if int(g.start[c]) > len(poly)/4 {
			return nil
		}
	}
	for c := 1; c < len(g.start); c++ {
		g.start[c] += g.start[c-1]
	}
	g.items = make([]int32, len(poly))
	g.end = append([]int32(nil), g.start[:g.nu*g.nw]...)
	for slot, v := range poly {
		c := g.cell(ps[v])
		g.items[g.end[c]] = int32(slot)
		g.end[c]++
	}
	return g
}

// column and row never decrease as their coordinate grows, so a point of a box lies in a cell between the cells of the
// box's two corners. A coordinate off the grid reads a cell at its edge.
func (g *earGrid) column(u float64) int {
	return int(max(0, min(float64(g.nu-1), (u-g.minU)*g.scaleU)))
}

func (g *earGrid) row(w float64) int { return int(max(0, min(float64(g.nw-1), (w-g.minW)*g.scaleW))) }

func (g *earGrid) cell(p pt2) int { return g.row(p.w)*g.nu + g.column(p.u) }

// drop takes slot, at p, out of its cell.
func (g *earGrid) drop(slot int, p pt2) {
	c := g.cell(p)
	for k := g.start[c]; k < g.end[c]; k++ {
		if int(g.items[k]) == slot {
			g.end[c]--
			g.items[k] = g.items[g.end[c]]
			return
		}
	}
}
