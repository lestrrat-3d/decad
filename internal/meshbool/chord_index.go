package meshbool

import (
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// minIndexedChords is the least number of chords worth a tree.
const minIndexedChords = 16

// ChordIndex answers whether the facets of one planar face are clear of its
// chords. A finely chorded face has thousands of both, so it keeps the chords in
// a tree of boxes and drops whole branches that a facet is proven to be clear of.
type ChordIndex struct {
	chords [][2]r3.Vec
	reach  float64
	// tree holds the chords' boxes, once a facet needs them.
	tree heldBoxTree
	// scale is the largest coordinate magnitude of the chords.
	scale float64
	// ends holds the chords' end points. A facet with a corner among them is not clear. It is nil where every chord is
	// read in turn: a few chords, or one with a coordinate the box tests do not cover.
	ends  map[r3.Vec]struct{}
	stack []int
}

// NewChordIndex indexes chords for facets that must stay farther than reach from
// them. It keeps chords, so the caller must not write them. Each chord and each box
// the tree reads charges budget one step.
func NewChordIndex(budget *proofbound.WorkBudget, chords [][2]r3.Vec, reach float64) (*ChordIndex, error) {
	x := &ChordIndex{chords: chords, reach: reach}
	if len(chords) < minIndexedChords || !(reach >= 0 && reach <= 0x1p200) {
		return x, nil
	}
	ends := make(map[r3.Vec]struct{}, len(chords))
	for _, c := range chords {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		s := triScale(chordTriangle(c))
		if !(s <= 0x1p200) {
			return x, nil
		}
		x.scale = max(x.scale, s)
		ends[c[0]], ends[c[1]] = struct{}{}, struct{}{}
	}
	x.ends = ends
	return x, nil
}

// chordTriangle is chord c as the triangle the distance tests read.
func chordTriangle(c [2]r3.Vec) [3]r3.Vec { return [3]r3.Vec{c[0], c[1], c[1]} }

// Clear is FacetChordClear for the index's chords and reach. It is not safe for
// concurrent use. Each branch and each chord read charges budget one step.
//
// A branch of the tree holds only chords inside its box. The gap of that box from
// the facet's box along a world axis is no larger than any of its chords', also in
// floats, because subtraction is monotone. Its gap along another direction is
// proven with axisGapExceeds's margins.
func (x *ChordIndex) Clear(budget *proofbound.WorkBudget, verts []r3.Vec, tri [3]int, box [2]r3.Vec) (bool, error) {
	if box[0].X > box[1].X || box[0].Y > box[1].Y || box[0].Z > box[1].Z {
		return true, nil
	}
	corners := [3]r3.Vec{verts[tri[0]], verts[tri[1]], verts[tri[2]]}
	m := max(x.scale, triScale(corners))
	if x.ends == nil || !(m <= 0x1p200) {
		return x.scan(budget, verts, tri, box)
	}
	for _, p := range corners {
		if _, ok := x.ends[p]; ok {
			return false, nil
		}
	}
	if len(x.tree.nodes) == 0 {
		boxes := make([][2]r3.Vec, len(x.chords))
		for i, c := range x.chords {
			boxes[i] = chordBox(c)
		}
		var err error
		if x.tree, err = newSpatialBoxTreeWork(boxes, budget); err != nil {
			return false, err
		}
	}
	axes := facetSideAxes(corners)
	thr := x.reach + (x.reach+m)*0x1p-26 + 0x1p-199
	apart := func(b [2]r3.Vec) bool {
		if boxesApart(box, b, x.reach) {
			return true
		}
		for _, n := range axes {
			if boxGapExceeds(n, corners, b, m, thr) {
				return true
			}
		}
		return false
	}
	x.stack = append(x.stack[:0], 0)
	for len(x.stack) > 0 {
		if err := budget.Step(); err != nil {
			return false, err
		}
		last := len(x.stack) - 1
		node := &x.tree.nodes[x.stack[last]]
		x.stack = x.stack[:last]
		if apart(node.box) {
			continue
		}
		if node.leafStart < 0 {
			x.stack = append(x.stack, node.right, node.left)
			continue
		}
		for slot := node.leafStart; slot < node.leafStart+node.leafCount; slot++ {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if !apart(x.tree.slotBoxes[slot]) &&
				!TriTriDistanceExceeds(corners, chordTriangle(x.chords[x.tree.facets[slot]]), x.reach) {
				return false, nil
			}
		}
	}
	return true, nil
}

// scan reads the chords in turn, a part of them between two charges.
func (x *ChordIndex) scan(budget *proofbound.WorkBudget, verts []r3.Vec, tri [3]int, box [2]r3.Vec) (bool, error) {
	for from := 0; from < len(x.chords); from += minIndexedChords {
		part := x.chords[from:min(from+minIndexedChords, len(x.chords))]
		if _, err := budget.StepN(uint64(len(part))); err != nil {
			return false, err
		}
		if !FacetChordClear(verts, tri, box, part, x.reach) {
			return false, nil
		}
	}
	return true, nil
}

func chordBox(c [2]r3.Vec) [2]r3.Vec {
	return [2]r3.Vec{
		{X: min(c[0].X, c[1].X), Y: min(c[0].Y, c[1].Y), Z: min(c[0].Z, c[1].Z)},
		{X: max(c[0].X, c[1].X), Y: max(c[0].Y, c[1].Y), Z: max(c[0].Z, c[1].Z)},
	}
}

// boxesApart reports whether a and b lie more than reach apart along a world axis.
func boxesApart(a, b [2]r3.Vec, reach float64) bool {
	return b[0].X-a[1].X > reach || a[0].X-b[1].X > reach ||
		b[0].Y-a[1].Y > reach || a[0].Y-b[1].Y > reach ||
		b[0].Z-a[1].Z > reach || a[0].Z-b[1].Z > reach
}

// facetSideAxes returns, for each side of t, a direction in t's plane across that
// side. A facet with no usable normal gets directions boxGapExceeds refuses.
func facetSideAxes(t [3]r3.Vec) [3]r3.Vec {
	normal, ok := triNormal(t).Normalize()
	if !ok {
		return [3]r3.Vec{}
	}
	var axes [3]r3.Vec
	for i := range axes {
		if side, ok := t[(i+1)%3].Sub(t[i]).Normalize(); ok {
			axes[i] = side.Cross(normal)
		}
	}
	return axes
}

// boxGapExceeds is axisGapExceeds for a facet and a box: it reads the box's two
// corners that are extreme along n.
func boxGapExceeds(n r3.Vec, t [3]r3.Vec, box [2]r3.Vec, m, thr float64) bool {
	lo, hi := box[0], box[1]
	if n.X < 0 {
		lo.X, hi.X = hi.X, lo.X
	}
	if n.Y < 0 {
		lo.Y, hi.Y = hi.Y, lo.Y
	}
	if n.Z < 0 {
		lo.Z, hi.Z = hi.Z, lo.Z
	}
	return axisGapExceeds(n, t, [3]r3.Vec{lo, hi, hi}, m, thr)
}
