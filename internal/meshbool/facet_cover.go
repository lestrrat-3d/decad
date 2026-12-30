package meshbool

import (
	"context"
	"math"
	"sync"
	"unsafe"

	"github.com/lestrrat-3d/r3"
)

// This file finds the facets of one mesh that can come near a facet of another
// (agent-docs/evaluator-design.md §9, "Candidate facet pairs"). A long thin facet
// that runs across the axes fills a small part of its bounding box, so a search
// by bounding box pairs it with every facet the box reaches. The search here
// covers such a facet with several small boxes instead.

// maxCoverBoxes is the most boxes that cover one facet.
const maxCoverBoxes = 16

// appendFacetCover appends to dst boxes whose union contains the triangle c,
// and returns dst. box is the triangle's bounding box. One box, which is box
// itself, covers a triangle that fills a fair part of box, or one whose pieces
// have no finite float bound.
//
// The other boxes are slabs of box across its longest axis. A slab holds the
// part of the triangle between two planes, which is a convex polygon. Each
// corner of that polygon is a corner of the triangle inside the slab or the
// point where an edge crosses one of the two planes. A crossing point is
// p + t(q - p) with t = (s - p.x)/(q.x - p.x) strictly between 0 and 1. Float
// subtraction and division each round with relative error 2^-53, so the
// computed t is within 3·2^-53 of the true one, relatively, and the computed
// coordinate is within 14·2^-53·m of the true one, m being the largest
// coordinate magnitude of the triangle. Each slab is widened by 2^-48·m, which
// is 32·2^-53·m, and by 2^-1000 for results that underflow.
func appendFacetCover(dst [][2]r3.Vec, c [3]r3.Vec, box [2]r3.Vec) [][2]r3.Vec {
	lo := [3]float64{box[0].X, box[0].Y, box[0].Z}
	hi := [3]float64{box[1].X, box[1].Y, box[1].Z}
	ext := [3]float64{hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]}
	axis, slabs := coverAxisSlabs(c, box)
	u, v := (axis+1)%3, (axis+2)%3
	if slabs < 2 {
		return append(dst, box)
	}
	p := [3][3]float64{{c[0].X, c[0].Y, c[0].Z}, {c[1].X, c[1].Y, c[1].Z}, {c[2].X, c[2].Y, c[2].Z}}
	size := 0.0
	for _, q := range p {
		size = max(size, math.Abs(q[0]), math.Abs(q[1]), math.Abs(q[2]))
	}
	pad := size*0x1p-48 + 0x1p-1000
	first := len(dst)
	from := lo[axis]
	for m := 1; m <= slabs; m++ {
		to := hi[axis]
		if m < slabs {
			to = min(max(lo[axis]+ext[axis]*float64(m)/float64(slabs), from), hi[axis])
		}
		lu, hu := math.Inf(1), math.Inf(-1)
		lv, hv := math.Inf(1), math.Inf(-1)
		take := func(a, b float64) {
			lu, hu = min(lu, a), max(hu, a)
			lv, hv = min(lv, b), max(hv, b)
		}
		for k := range 3 {
			q, r := p[k], p[(k+1)%3]
			if from <= q[axis] && q[axis] <= to {
				take(q[u], q[v])
			}
			for _, s := range [2]float64{from, to} {
				if !(q[axis] < s && s < r[axis]) && !(r[axis] < s && s < q[axis]) {
					continue
				}
				t := (s - q[axis]) / (r[axis] - q[axis])
				take(q[u]+t*(r[u]-q[u]), q[v]+t*(r[v]-q[v]))
			}
		}
		lu, hu, lv, hv = lu-pad, hu+pad, lv-pad, hv+pad
		// A slab with no corner, or a NaN or infinite one, proves nothing.
		if !(lu <= hu && lv <= hv && lu >= -math.MaxFloat64 && hu <= math.MaxFloat64 &&
			lv >= -math.MaxFloat64 && hv <= math.MaxFloat64) {
			return append(dst[:first], box)
		}
		var slab [2][3]float64
		slab[0][axis], slab[1][axis] = from, to
		slab[0][u], slab[1][u] = lu, hu
		slab[0][v], slab[1][v] = lv, hv
		dst = append(dst, [2]r3.Vec{{X: slab[0][0], Y: slab[0][1], Z: slab[0][2]}, {X: slab[1][0], Y: slab[1][1], Z: slab[1][2]}})
		from = to
	}
	return dst
}

// coverAxisSlabs is the longest axis of box, the bounding box of the triangle
// c, and how many slabs across it cover c.
func coverAxisSlabs(c [3]r3.Vec, box [2]r3.Vec) (axis, slabs int) {
	ext := [3]float64{box[1].X - box[0].X, box[1].Y - box[0].Y, box[1].Z - box[0].Z}
	if ext[1] > ext[axis] {
		axis = 1
	}
	if ext[2] > ext[axis] {
		axis = 2
	}
	return axis, coverSlabs(c, ext[axis], max(ext[(axis+1)%3], ext[(axis+2)%3]))
}

// coverSlabs is how many slabs cover the triangle c: about the ratio of its
// box's second extent to its own height over its longest edge, which is how
// much narrower than the box a slab can be. It only steers the cover, so its
// float rounding proves nothing and need not.
func coverSlabs(c [3]r3.Vec, long, second float64) int {
	if !(long > 0) || !(second > 0) {
		return 1
	}
	ab, ac, bc := c[1].Sub(c[0]), c[2].Sub(c[0]), c[2].Sub(c[1])
	n := ab.Cross(ac)
	area := math.Sqrt(n.X*n.X + n.Y*n.Y + n.Z*n.Z)
	edge := math.Sqrt(max(ab.X*ab.X+ab.Y*ab.Y+ab.Z*ab.Z, ac.X*ac.X+ac.Y*ac.Y+ac.Z*ac.Z, bc.X*bc.X+bc.Y*bc.Y+bc.Z*bc.Z))
	ratio := second * edge / area
	if !(ratio >= 2) {
		return 1
	}
	if !(ratio < maxCoverBoxes) {
		return maxCoverBoxes
	}
	return int(ratio)
}

// facetCoverIndex holds the covers of one mesh's facets. It does not change
// once built.
type facetCoverIndex struct {
	tree heldBoxTree
	// owner is the facet each indexed box covers a part of.
	owner []int32
	// root contains every indexed box.
	root   [2]r3.Vec
	facets int
}

// newFacetCoverIndex indexes the facets of bm. It reads bm's float corners,
// which are the facets' true corners (TriBox). The build polls ctx as it reads
// the facets and as it builds the tree.
func newFacetCoverIndex(ctx context.Context, bm *BoolMesh) (*facetCoverIndex, error) {
	// Counting the covers first sizes the arrays once: a fine mesh has about ten boxes to a facet.
	most := 0
	for j := range bm.Tris {
		if j%64 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if !heldBoxHasNaN(bm.Boxes[j]) {
			_, slabs := coverAxisSlabs(TriCorners(bm, j), bm.Boxes[j])
			most += max(slabs, 1)
		}
	}
	x := &facetCoverIndex{facets: len(bm.Tris), owner: make([]int32, 0, most)}
	boxes := make([][2]r3.Vec, 0, most)
	for j := range bm.Tris {
		if j%64 == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		// The tree leaves out a box with a NaN coordinate, as BoxesOverlap is false for it.
		if heldBoxHasNaN(bm.Boxes[j]) {
			continue
		}
		before := len(boxes)
		boxes = appendFacetCover(boxes, TriCorners(bm, j), bm.Boxes[j])
		for range len(boxes) - before {
			x.owner = append(x.owner, int32(j))
		}
	}
	tree, err := newPolledBoxTree(boxes, ctx.Err)
	if err != nil {
		return nil, err
	}
	x.tree = tree
	if len(x.tree.nodes) > 0 {
		x.root = x.tree.nodes[0].box
	}
	return x, nil
}

// pairCover is the cover index of bm's facets, shared by every mesh of one
// tessellation that PrepContext prepared, and by every preparation of arrays
// that KeepCover named in ctx's store. Two callers that find none both build
// one, so neither waits on the other, and all later callers read the first one
// stored.
func (bm *BoolMesh) pairCover(ctx context.Context) (*facetCoverIndex, error) {
	t := bm.boxTree
	if t == nil {
		return newFacetCoverIndex(ctx, bm)
	}
	if x := t.cover.Load(); x != nil {
		return x, nil
	}
	store, key := coverStoreOf(ctx, bm.Verts, bm.Tris)
	x := store.kept(key)
	if x == nil {
		var err error
		if x, err = newFacetCoverIndex(ctx, bm); err != nil {
			return nil, err
		}
		x = store.offer(key, x)
	}
	t.cover.CompareAndSwap(nil, x)
	return t.cover.Load(), nil
}

// size is the bytes x holds in its arrays.
func (x *facetCoverIndex) size() int {
	t := &x.tree
	return cap(x.owner)*int(unsafe.Sizeof(int32(0))) +
		(cap(t.boxes)+cap(t.slotBoxes)+cap(t.slotWorld))*int(unsafe.Sizeof([2]r3.Vec{})) +
		(cap(t.facets)+cap(t.queryCeiling))*int(unsafe.Sizeof(int(0))) +
		cap(t.nodes)*int(unsafe.Sizeof(heldBoxNode{}))
}

// maxCoverStoreBytes is the most bytes of cover indexes one store holds, which
// is about one index of a mesh of 60,000 facets. A body whose index finds no
// room builds it for each preparation.
const maxCoverStoreBytes = 64 << 20

// minCoverKeptBytes is the smallest index a store keeps, about that of a mesh of
// 8,000 facets. A smaller one builds fast, and many of them would take the room
// of a large one.
const minCoverKeptBytes = 8 << 20

// coverStoreKey carries the coverStore of a context.
type coverStoreKey struct{}

// coverArrays names a mesh by the arrays it holds. Nothing writes to the arrays
// of a prepared mesh, so equal arrays have equal cover indexes.
type coverArrays struct {
	verts  *r3.Vec
	tris   *[3]int
	nverts int
	ntris  int
}

// coverStore holds the cover index of meshes KeepCover named, so that separate
// preparations of one mesh build it once. It never drops an index to make room
// for another.
type coverStore struct {
	mu sync.Mutex
	// slots holds one entry for each named mesh, nil until its index is kept.
	slots map[coverArrays]*facetCoverIndex
	// room is how many more bytes of indexes the store may hold.
	room int
	// least is the size of the smallest index the store keeps.
	least int
}

// WithCoverStore returns a context that carries a store of cover indexes until
// the returned function is called. That call drops every index, so a check that
// keeps the context keeps no index with it.
func WithCoverStore(ctx context.Context) (context.Context, func()) {
	s := &coverStore{slots: map[coverArrays]*facetCoverIndex{}, room: maxCoverStoreBytes, least: minCoverKeptBytes}
	return context.WithValue(ctx, coverStoreKey{}, s), func() {
		s.mu.Lock()
		defer s.mu.Unlock()
		s.slots = nil
	}
}

// KeepCover asks ctx's store to keep the cover index of the mesh that holds
// verts and tris, once one is built, if it is large enough and fits. The index costs about a
// kilobyte a facet, so a caller names only a mesh it prepares more than once.
// It does nothing without a store.
func KeepCover(ctx context.Context, verts []r3.Vec, tris [][3]int) {
	s, key := coverStoreOf(ctx, verts, tris)
	if s == nil {
		return
	}
	s.mu.Lock()
	defer s.mu.Unlock()
	if s.slots != nil {
		if _, named := s.slots[key]; !named {
			s.slots[key] = nil
		}
	}
}

// CoverNamed reports whether ctx's store holds the name KeepCover gave the mesh
// that holds verts and tris.
func CoverNamed(ctx context.Context, verts []r3.Vec, tris [][3]int) bool {
	s, key := coverStoreOf(ctx, verts, tris)
	if s == nil {
		return false
	}
	s.mu.Lock()
	defer s.mu.Unlock()
	_, named := s.slots[key]
	return named
}

// coverStoreOf returns ctx's store and the key of the mesh that holds verts and
// tris. The store is nil when ctx carries none or the mesh is empty.
func coverStoreOf(ctx context.Context, verts []r3.Vec, tris [][3]int) (*coverStore, coverArrays) {
	s, _ := ctx.Value(coverStoreKey{}).(*coverStore)
	if s == nil || len(verts) == 0 || len(tris) == 0 {
		return nil, coverArrays{}
	}
	return s, coverArrays{verts: &verts[0], tris: &tris[0], nverts: len(verts), ntris: len(tris)}
}

// kept returns the index s holds under key, or nil. s may be nil.
func (s *coverStore) kept(key coverArrays) *facetCoverIndex {
	if s == nil {
		return nil
	}
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.slots[key]
}

// offer keeps x under key where key is named and x has a size the store keeps,
// and returns the index
// to use: the one already held under key, or x. s may be nil.
func (s *coverStore) offer(key coverArrays, x *facetCoverIndex) *facetCoverIndex {
	if s == nil {
		return x
	}
	s.mu.Lock()
	defer s.mu.Unlock()
	held, named := s.slots[key]
	if held != nil {
		return held
	}
	if size := x.size(); named && size >= s.least && size <= s.room {
		s.slots[key] = x
		s.room -= size
	}
	return x
}

// facetCoverScan is one goroutine's search of a facetCoverIndex.
type facetCoverScan struct {
	index *facetCoverIndex
	cover [][2]r3.Vec
	// seen holds, for each facet the last search reached, that search's epoch.
	seen  []int32
	epoch int32
	order []int
}

func newFacetCoverScan(index *facetCoverIndex) *facetCoverScan {
	return &facetCoverScan{index: index, seen: make([]int32, index.facets)}
}

// reach starts a search and reaches facets of the indexed mesh, calling visit
// once for each as it does. They include every facet that comes within slack
// of the triangle c, whose bounding box is box: two points within slack of
// each other lie in one cover box of each triangle, and the first of those,
// widened by slack, holds the second point. A facet it reaches may still be
// far. Until the next search, reached reports the facets of this one. The
// search calls poll as visitOverlaps does and stops at its first error.
func (s *facetCoverScan) reach(c [3]r3.Vec, box [2]r3.Vec, slack float64, poll func() error, visit func(j int)) error {
	x := s.index
	if s.epoch == math.MaxInt32 {
		clear(s.seen)
		s.epoch = 0
	}
	s.epoch++
	if len(x.tree.nodes) == 0 || !BoxesOverlap(expandBoxForSlack(box, slack), x.root) {
		return nil
	}
	s.cover = appendFacetCover(s.cover[:0], c, box)
	for i, part := range s.cover {
		s.cover[i] = expandBoxForSlack(part, slack)
	}
	return x.tree.visitAnyOverlap(s.cover, poll, func(k int) {
		j := x.owner[k]
		if s.seen[j] != s.epoch {
			s.seen[j] = s.epoch
			if visit != nil {
				visit(int(j))
			}
		}
	})
}

// visitAnyOverlap calls visit once for each indexed box that overlaps one of
// parts, which is not empty and holds no NaN coordinate. It walks the tree once
// for all of parts: the covers of a thin facet number up to maxCoverBoxes, and
// most of the tree lies outside the box around all of them. poll is called as
// visitOverlaps calls it.
func (tree *heldBoxTree) visitAnyOverlap(parts [][2]r3.Vec, poll func() error, visit func(int)) error {
	if poll != nil {
		if err := poll(); err != nil {
			return err
		}
	}
	if len(tree.nodes) == 0 {
		return nil
	}
	hull := parts[0]
	for _, part := range parts[1:] {
		hull[0].X, hull[0].Y, hull[0].Z = min(hull[0].X, part[0].X), min(hull[0].Y, part[0].Y), min(hull[0].Z, part[0].Z)
		hull[1].X, hull[1].Y, hull[1].Z = max(hull[1].X, part[1].X), max(hull[1].Y, part[1].Y), max(hull[1].Z, part[1].Z)
	}
	overlaps := func(box *[2]r3.Vec) bool {
		if !boxesOverlapByRef(&hull, box) {
			return false
		}
		if len(parts) == 1 {
			return true
		}
		for i := range parts {
			if boxesOverlapByRef(&parts[i], box) {
				return true
			}
		}
		return false
	}
	stack := make([]int, 1, 64)
	work := 0
	for len(stack) > 0 {
		work++
		if work%256 == 0 && poll != nil {
			if err := poll(); err != nil {
				return err
			}
		}
		last := len(stack) - 1
		node := &tree.nodes[stack[last]]
		stack = stack[:last]
		if !overlaps(&node.box) {
			continue
		}
		if node.leafStart < 0 {
			stack = append(stack, node.right, node.left)
			continue
		}
		for _, facet := range tree.facets[node.leafStart : node.leafStart+node.leafCount] {
			work++
			if work%256 == 0 && poll != nil {
				if err := poll(); err != nil {
					return err
				}
			}
			if overlaps(&tree.boxes[facet]) {
				visit(facet)
			}
		}
	}
	if poll != nil {
		return poll()
	}
	return nil
}

// reached reports whether the last search reached facet j.
func (s *facetCoverScan) reached(j int) bool { return s.seen[j] == s.epoch }

// appendNear appends to dst, in ascending order and once each, the facets a
// search of c reaches (reach), and returns dst. The ordering polls as the
// search does.
func (s *facetCoverScan) appendNear(dst []int, c [3]r3.Vec, box [2]r3.Vec, slack float64, poll func() error) ([]int, error) {
	first := len(dst)
	if err := s.reach(c, box, slack, poll, func(j int) { dst = append(dst, j) }); err != nil {
		return dst, err
	}
	var err error
	s.order, err = sortPolled(dst[first:], s.order, poll)
	return dst, err
}

// newPolledBoxTree indexes boxes for visitOverlaps, leaving out a box with a
// NaN coordinate. It calls poll once for every 4096 boxes it reads, counting
// a node it makes as a leaf of boxes, and stops at the first error.
//
// A node holds a run of boxes and splits it in two halves. Any split gives a
// tree that finds every overlap, so the halves need not be ordered: a few
// partitions about a middle box, on the lower corner along the node's longest
// axis, put most of the low boxes first, and the split takes the run as it
// then stands.
func newPolledBoxTree(boxes [][2]r3.Vec, poll func() error) (heldBoxTree, error) {
	ids := make([]int, 0, len(boxes))
	for i, box := range boxes {
		if i%4096 == 0 {
			if err := poll(); err != nil {
				return heldBoxTree{}, err
			}
		}
		if !heldBoxHasNaN(box) {
			ids = append(ids, i)
		}
	}
	tree := heldBoxTree{boxes: boxes, nodes: make([]heldBoxNode, 0, heldBoxNodeCount(len(ids))), facets: ids}
	if len(ids) == 0 {
		return tree, nil
	}
	// work counts the boxes read since the last poll.
	work := 0
	spend := func(n int) error {
		if work += n; work < 4096 {
			return nil
		}
		work = 0
		return poll()
	}
	var build func(from, to int) (int, error)
	build = func(from, to int) (int, error) {
		if err := spend(heldBoxLeafSize); err != nil {
			return 0, err
		}
		part := ids[from:to]
		idx := len(tree.nodes)
		tree.nodes = append(tree.nodes, heldBoxNode{leafStart: -1})
		bound := boxes[part[0]]
		for n := 1; n < len(part); n += 1024 {
			chunk := part[n:min(n+1024, len(part))]
			if err := spend(len(chunk)); err != nil {
				return 0, err
			}
			for _, id := range chunk {
				other := boxes[id]
				bound[0].X, bound[0].Y, bound[0].Z = min(bound[0].X, other[0].X), min(bound[0].Y, other[0].Y), min(bound[0].Z, other[0].Z)
				bound[1].X, bound[1].Y, bound[1].Z = max(bound[1].X, other[1].X), max(bound[1].Y, other[1].Y), max(bound[1].Z, other[1].Z)
			}
		}
		tree.nodes[idx].box = bound
		if len(part) <= heldBoxLeafSize {
			tree.nodes[idx].leafStart, tree.nodes[idx].leafCount = from, len(part)
			return idx, nil
		}
		axis := 0
		extent := [3]float64{bound[1].X - bound[0].X, bound[1].Y - bound[0].Y, bound[1].Z - bound[0].Z}
		if extent[1] > extent[axis] {
			axis = 1
		}
		if extent[2] > extent[axis] {
			axis = 2
		}
		middle := len(part) / 2
		lo, hi := 0, len(part)-1
		for round := 0; round < 12 && lo < hi; round++ {
			// Boxes before the pivot's key, with ties broken by index, go first.
			mid := lo + (hi-lo)/2
			part[mid], part[hi] = part[hi], part[mid]
			pivot := part[hi]
			key := heldBoxAxis(boxes[pivot][0], axis)
			store := lo
			for n := lo; n < hi; n += 1024 {
				end := min(n+1024, hi)
				if err := spend(end - n); err != nil {
					return 0, err
				}
				for scan := n; scan < end; scan++ {
					id := part[scan]
					if k := heldBoxAxis(boxes[id][0], axis); k < key || k == key && id < pivot {
						part[store], part[scan] = id, part[store]
						store++
					}
				}
			}
			part[store], part[hi] = part[hi], part[store]
			switch {
			case middle < store:
				hi = store - 1
			case middle > store:
				lo = store + 1
			default:
				lo, hi = middle, middle
			}
		}
		left, err := build(from, from+middle)
		if err != nil {
			return 0, err
		}
		right, err := build(from+middle, to)
		if err != nil {
			return 0, err
		}
		tree.nodes[idx].left, tree.nodes[idx].right = left, right
		return idx, nil
	}
	if _, err := build(0, len(ids)); err != nil {
		return heldBoxTree{}, err
	}
	return tree, nil
}
