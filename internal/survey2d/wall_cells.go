package survey2d

import "math"

// cellItems is the most items a cell may have to be left whole. Four corners that are
// equally near bring twelve items, which no split parts.
const cellItems = 16

// cellSearch takes the disks of three items by the place of their centre. It splits
// the section into square cells and tries, in each, only the items that an empty disk
// centred there can touch.
//
// Let D be the distance from a cell's middle to the nearest piece and h half its
// diagonal. An empty disk centred in the cell that touches a piece has a radius
// between D-h and D+h, and any piece it touches lies within D+2h of the middle. So
// the disk that has the thinnest wall, and the widest empty disk, are tried in the
// cell that holds their centre. Where the computed centre of a disk lies plays no
// part: every disk that three items make is validated in full.
type cellSearch struct {
	*thinSearch
	eqs   []CircEq
	asked bool // the fit question still counts
	slack float64
	tried map[[3]int]bool
}

type cell struct {
	x, y, half float64
	items      []int
	inside     bool // all of it lies in the material
}

// triples takes the disks of three items that can be the thinnest wall or answer the question.
func (s *thinSearch) triples(eqs []CircEq) error {
	c := cellSearch{thinSearch: s, eqs: eqs, asked: s.fit.open() && s.fit.From <= s.hi, slack: 2 * crowdReach * s.k.Tol, tried: map[[3]int]bool{}}
	inf := math.Inf(1)
	box := [4]float64{inf, inf, -inf, -inf}
	for i, e := range s.k.Elems {
		c.slack = max(c.slack, 2*crowdReach*s.k.Tol+2*e.RrBound)
		b := s.boxes[i]
		box = [4]float64{min(box[0], b[0]), min(box[1], b[1]), max(box[2], b[2]), max(box[3], b[3])}
	}
	// Edges that only bound the material can lie farther out, and disks with them.
	for _, e := range s.k.ContainOnly {
		lo, hi := [2]float64{min(e.Ax, e.Bx), min(e.Ay, e.By)}, [2]float64{max(e.Ax, e.Bx), max(e.Ay, e.By)}
		if e.Kind == SurveyArc {
			r := e.Rr + e.RrBound
			lo, hi = [2]float64{e.Qx - r, e.Qy - r}, [2]float64{e.Qx + r, e.Qy + r}
		}
		box = [4]float64{min(box[0], lo[0]), min(box[1], lo[1]), max(box[2], hi[0]), max(box[3], hi[1])}
	}
	all := make([]int, len(eqs))
	for i := range all {
		all[i] = i
	}
	// The root is wider than the box and off its middle, so that the middle of a
	// regular section does not fall on the corner of four cells. It still reaches 1 %
	// of its size past the box on every side.
	size := max(box[2]-box[0], box[3]-box[1])
	root := cell{x: (box[0]+box[2])/2 + 0.0371*size, y: (box[1]+box[3])/2 + 0.0229*size, half: 0.55 * size, items: all}
	if err := c.visit(root); err != nil {
		return err
	}
	s.fit.all = c.asked && !s.lost()
	return nil
}

// visit takes the disks centred in one cell.
func (c *cellSearch) visit(at cell) error {
	if c.lost() {
		return nil
	}
	h := at.half * math.Sqrt2
	near := math.Inf(1)
	dist := make([]float64, len(at.items))
	for n, i := range at.items {
		if err := WallBudgetStep(c.budget); err != nil {
			return err
		}
		dist[n] = c.distance(i, at.x, at.y)
		near = min(near, dist[n])
	}
	thin := near-h-c.slack <= c.hi/2
	if !thin && !(c.asked && c.fit.open() && near+h+c.slack >= c.fit.Radius) {
		return nil
	}
	if !at.inside && near > h+c.slack && len(c.k.ContainOnly) == 0 {
		inside, ok, err := c.k.Contains(at.x, at.y, c.budget)
		if err != nil {
			return err
		}
		if ok && !inside {
			return nil // no edge crosses the cell, so all of it is outside
		}
		at.inside = ok
	}
	var items []int
	for n, i := range at.items {
		if dist[n] <= near+2*h+c.slack {
			items = append(items, i)
		}
	}
	if len(items) <= cellItems || h <= c.slack {
		return c.solve(items)
	}
	q := at.half / 2
	for _, d := range [4][2]float64{{-q, -q}, {q, -q}, {-q, q}, {q, q}} {
		if err := c.visit(cell{x: at.x + d[0], y: at.y + d[1], half: q, items: items, inside: at.inside}); err != nil {
			return err
		}
	}
	return nil
}

// solve takes the disks of any three of the items, each three once. Where only the
// thinnest wall counts, any two of the three lie within reach of each other.
func (c *cellSearch) solve(items []int) error {
	for a, i := range items {
		for b := a + 1; b < len(items); b++ {
			j := items[b]
			if !c.wanted(i, j) {
				continue
			}
			for _, l := range items[b+1:] {
				if err := WallBudgetStep(c.budget); err != nil {
					return err
				}
				key := [3]int{i, j, l}
				if c.tried[key] || !c.wanted(i, l) || !c.wanted(j, l) {
					continue
				}
				c.tried[key] = true
				if err := c.triple(i, j, l); err != nil || c.lost() {
					return err
				}
			}
		}
	}
	return nil
}

// triple takes the disks of three of the items.
func (c *cellSearch) triple(i, j, l int) error {
	var err error
	k := c.k
	SolveTriple([3]CircEq{c.eqs[i], c.eqs[j], c.eqs[l]}, k.Scale, func(x, y, r, rBound float64) {
		if err != nil || r <= 4*k.Tol && k.noTriple([3]tripleItem{c.items[i], c.items[j], c.items[l]}, r, rBound) {
			return
		}
		err = c.takeAlone(DiskCand{X: x, Y: y, R: r, RBound: rBound})
	})
	return err
}

// wanted reports that one disk that still counts can touch both items.
func (c *cellSearch) wanted(i, j int) bool {
	return c.asked && c.fit.open() || c.boxGap(i, j) <= c.reach() && c.gap(i, j) <= c.reach()
}
