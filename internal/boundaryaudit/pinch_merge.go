package boundaryaudit

import (
	"cmp"
	"context"
	"math/bits"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// mergeUnseparatedVertices joins every two vertices no farther apart than the
// sum of their bounds, through any chain of such pairs. It returns each
// vertex's point and the points that hold more than one vertex.
//
// Testing every pair is quadratic where vertices are dense or one bound is
// wide. The search instead walks each joined group outward from one position
// and takes every position it reaches out of a box tree, so a position already
// joined is never compared again.
func mergeUnseparatedVertices(ctx context.Context, verts []r3.Vec, bounds []float64) ([]int, map[int]struct{}, error) {
	work := &pollWork{err: ctx.Err}
	// Vertices at one position always join, and the position reaches whatever its
	// widest bound reaches.
	at := make(map[r3.Vec]int, len(verts))
	tree := &positionTree{work: work}
	position := make([]int, len(verts))
	var first []int
	for i, v := range verts {
		if err := work.add(1); err != nil {
			return nil, nil, err
		}
		p, ok := at[v]
		if !ok {
			p = len(tree.pos)
			at[v] = p
			tree.pos = append(tree.pos, v)
			tree.bound = append(tree.bound, bounds[i])
			first = append(first, i)
		}
		tree.bound[p] = max(tree.bound[p], bounds[i])
		position[i] = p
	}

	group, err := tree.groups()
	if err != nil {
		return nil, nil, err
	}
	point := make([]int, len(verts))
	merged := map[int]struct{}{}
	for i := range verts {
		point[i] = first[group[position[i]]]
		if point[i] != i {
			merged[point[i]] = struct{}{}
		}
	}
	return point, merged, nil
}

// pollWork reports cancellation once per proofbound.WorkPollInterval units of
// work.
type pollWork struct {
	err  func() error
	done int
}

func (w *pollWork) add(n int) error {
	w.done += n
	if w.done < proofbound.WorkPollInterval {
		return nil
	}
	w.done = 0
	return w.err()
}

// positionLeaf is the most positions a tree node holds without splitting.
const positionLeaf = 8

// positionTree is a box tree over distinct positions, from which a search takes
// the positions it reaches.
type positionTree struct {
	work  *pollWork
	pos   []r3.Vec
	bound []float64
	order []int
	taken []bool
	nodes []positionNode
}

// positionNode holds order[start:end]. lo and hi box them all; live and widest
// count and bound only those not yet taken. A leaf has no right child.
type positionNode struct {
	lo, hi      r3.Vec
	widest      float64
	live        int
	start, end  int
	left, right int
}

// groups returns, for each position, the position that started its group.
func (t *positionTree) groups() ([]int, error) {
	t.order = make([]int, len(t.pos))
	for i := range t.order {
		t.order[i] = i
	}
	t.taken = make([]bool, len(t.pos))
	group := make([]int, len(t.pos))
	if len(t.pos) == 0 {
		return group, nil
	}
	root, err := t.build(0, len(t.order))
	if err != nil {
		return nil, err
	}
	var queue []int
	for start := range t.pos {
		if t.taken[start] {
			continue
		}
		// The first search takes start itself along with its neighbours.
		queue, err = t.take(root, start, queue[:0])
		if err != nil {
			return nil, err
		}
		for k := 0; k < len(queue); k++ {
			group[queue[k]] = start
			if queue[k] == start {
				continue // the first search took everything start reaches
			}
			queue, err = t.take(root, queue[k], queue)
			if err != nil {
				return nil, err
			}
		}
	}
	return group, nil
}

func (t *positionTree) build(start, end int) (int, error) {
	if err := t.work.add(end - start); err != nil {
		return 0, err
	}
	n := positionNode{start: start, end: end, live: end - start}
	n.lo, n.hi = t.pos[t.order[start]], t.pos[t.order[start]]
	for _, p := range t.order[start:end] {
		v := t.pos[p]
		n.lo = r3.NewVec(min(n.lo.X, v.X), min(n.lo.Y, v.Y), min(n.lo.Z, v.Z))
		n.hi = r3.NewVec(max(n.hi.X, v.X), max(n.hi.Y, v.Y), max(n.hi.Z, v.Z))
		n.widest = max(n.widest, t.bound[p])
	}
	id := len(t.nodes)
	t.nodes = append(t.nodes, n)
	if end-start <= positionLeaf {
		return id, nil
	}
	size := n.hi.Sub(n.lo)
	along := func(v r3.Vec) float64 { return v.X }
	switch {
	case size.Y >= size.X && size.Y >= size.Z:
		along = func(v r3.Vec) float64 { return v.Y }
	case size.Z >= size.X:
		along = func(v r3.Vec) float64 { return v.Z }
	}
	mid := start + (end-start)/2
	t.partition(start, end, mid, along)
	left, err := t.build(start, mid)
	if err != nil {
		return 0, err
	}
	right, err := t.build(mid, end)
	if err != nil {
		return 0, err
	}
	t.nodes[id].left, t.nodes[id].right = left, right
	return id, nil
}

// partition reorders order[start:end] so that no position before mid lies past
// one from mid on. The search joins the same positions whatever the split, so
// the order within each half is free.
func (t *positionTree) partition(start, end, mid int, along func(r3.Vec) float64) {
	order := t.order
	for lo, hi, steps := start, end-1, 2*bits.Len(uint(end-start)); lo < hi; steps-- {
		if steps == 0 {
			slices.SortFunc(order[lo:hi+1], func(a, b int) int {
				return cmp.Compare(along(t.pos[a]), along(t.pos[b]))
			})
			return
		}
		pivot := along(t.pos[order[lo+(hi-lo)/2]])
		i, j := lo, hi
		for i <= j {
			for along(t.pos[order[i]]) < pivot {
				i++
			}
			for along(t.pos[order[j]]) > pivot {
				j--
			}
			if i <= j {
				order[i], order[j] = order[j], order[i]
				i++
				j--
			}
		}
		switch {
		case mid <= j:
			hi = j
		case mid >= i:
			lo = i
		default:
			return
		}
	}
}

// take appends to found every position under node that is not yet taken and lies
// no farther from p than the sum of the two bounds, and marks it taken.
func (t *positionTree) take(node, p int, found []int) ([]int, error) {
	n := &t.nodes[node]
	if n.live == 0 {
		return found, nil
	}
	if err := t.work.add(1); err != nil {
		return nil, err
	}
	v := t.pos[p]
	gap := r3.NewVec(
		max(n.lo.X-v.X, v.X-n.hi.X, 0),
		max(n.lo.Y-v.Y, v.Y-n.hi.Y, 0),
		max(n.lo.Z-v.Z, v.Z-n.hi.Z, 0),
	)
	// The margin keeps rounding in the two lengths from skipping a pair.
	if gap.Len() > (t.bound[p]+n.widest)*(1+1e-9) {
		return found, nil
	}
	if n.right == 0 {
		if err := t.work.add(n.end - n.start); err != nil {
			return nil, err
		}
		n.live, n.widest = 0, 0
		for _, q := range t.order[n.start:n.end] {
			if t.taken[q] {
				continue
			}
			if v.Sub(t.pos[q]).Len() <= t.bound[p]+t.bound[q] {
				t.taken[q] = true
				found = append(found, q)
				continue
			}
			n.live++
			n.widest = max(n.widest, t.bound[q])
		}
		return found, nil
	}
	found, err := t.take(n.left, p, found)
	if err != nil {
		return nil, err
	}
	found, err = t.take(n.right, p, found)
	if err != nil {
		return nil, err
	}
	left, right := &t.nodes[n.left], &t.nodes[n.right]
	n.live = left.live + right.live
	n.widest = max(left.widest, right.widest)
	return found, nil
}
