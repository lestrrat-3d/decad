package retainedblend

import (
	"cmp"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
)

// pt2 is a point in a face plane's (u, w) coordinates.
type pt2 struct{ u, w float64 }

type planarEar struct {
	at      int
	quality float64
}

// sortPlanarEars orders ears best quality first, then by position. A NaN
// quality sorts after every number, so the order is total.
func sortPlanarEars(ears []planarEar) {
	slices.SortFunc(ears, comparePlanarEars)
}

func comparePlanarEars(a, b planarEar) int {
	return cmp.Or(cmp.Compare(b.quality, a.quality), cmp.Compare(a.at, b.at))
}

func bestPlanarEar(ears []planarEar) (planarEar, bool) {
	if len(ears) == 0 {
		return planarEar{}, false
	}
	best := ears[0]
	for _, ear := range ears[1:] {
		if comparePlanarEars(ear, best) < 0 {
			best = ear
		}
	}
	return best, true
}

// orient is the sign of (b − a) × (c − a): +1 for a left turn, −1 for a right
// turn, 0 for collinear points. A float evaluation decides it when its
// rounding cannot flip the sign. An exact expansion decides admitted uncertain
// cases; exact rational arithmetic decides the rest.
func orient(a, b, c pt2) int {
	left := (b.u - a.u) * (c.w - a.w)
	right := (b.w - a.w) * (c.u - a.u)
	d := left - right
	if bound := 8 * 0x1p-53 * (math.Abs(left) + math.Abs(right)); d > bound {
		return 1
	} else if d < -bound {
		return -1
	}
	if sign, certain := proof.Orient2SignExpansion(a.u, a.w, b.u, b.w, c.u, c.w); certain {
		return sign
	}
	q := func(x float64) *big.Rat { return new(big.Rat).SetFloat64(x) }
	sub := func(x, y float64) *big.Rat { return new(big.Rat).Sub(q(x), q(y)) }
	l := new(big.Rat).Mul(sub(b.u, a.u), sub(c.w, a.w))
	r := new(big.Rat).Mul(sub(b.w, a.w), sub(c.u, a.u))
	return l.Cmp(r)
}

// signedArea2 is twice the signed area of the polygon through ps, positive when
// it runs counter-clockwise in (u, w).
func signedArea2(ps []pt2, loop []int) float64 {
	s := 0.0
	for i, vi := range loop {
		a, b := ps[vi], ps[loop[(i+1)%len(loop)]]
		s += a.u*b.w - b.u*a.w
	}
	return s
}

func samePt(a, b pt2) bool { return a.u == b.u && a.w == b.w }

// segmentsTouch reports whether the closed segments ab and cd share a point.
func segmentsTouch(a, b, c, d pt2) bool {
	o1, o2 := orient(a, b, c), orient(a, b, d)
	o3, o4 := orient(c, d, a), orient(c, d, b)
	if o1*o2 < 0 && o3*o4 < 0 {
		return true
	}
	on := func(p, q, r pt2) bool {
		return math.Min(p.u, q.u) <= r.u && r.u <= math.Max(p.u, q.u) &&
			math.Min(p.w, q.w) <= r.w && r.w <= math.Max(p.w, q.w)
	}
	return (o1 == 0 && on(a, b, c)) || (o2 == 0 && on(a, b, d)) ||
		(o3 == 0 && on(c, d, a)) || (o4 == 0 && on(c, d, b))
}

// insidePolygon reports whether p lies inside the polygon through ps by the
// crossing-number test.
func insidePolygon(ps []pt2, loop []int, p pt2) bool {
	in := false
	for i, vi := range loop {
		a, b := ps[vi], ps[loop[(i+1)%len(loop)]]
		if (a.w > p.w) != (b.w > p.w) && p.u < (b.u-a.u)*(p.w-a.w)/(b.w-a.w)+a.u {
			in = !in
		}
	}
	return in
}

// triangulateRegion triangulates the region inside the counter-clockwise loop
// outer and outside the clockwise loops holes. Every loop vertex appears in
// the output, including collinear ones, so the region's boundary keeps the
// vertices its neighbours share. ps indexes the vertices; the triangles are
// counter-clockwise in (u, w).
func triangulateRegion(ps []pt2, outer []int, holes [][]int) ([][3]int, error) {
	merged := append([]int(nil), outer...)
	remaining := append([][]int(nil), holes...)
	var cands []bridgeCandidate // bridgeNearest's scratch, reused from hole to hole
	for len(remaining) > 0 {
		var err error
		merged, remaining, err = bridgeNearest(ps, merged, remaining, &cands)
		if err != nil {
			return nil, err
		}
	}
	tris, err := earClip(ps, merged)
	if err != nil {
		return nil, err
	}
	return flipSlivers(ps, tris), nil
}

// bridgeNearest splices one hole into the merged polygon along the shortest
// segment that crosses no edge and runs through the region. scratch holds the
// candidate list between calls; its contents on entry do not matter.
func bridgeNearest(ps []pt2, merged []int, holes [][]int, scratch *[]bridgeCandidate) ([]int, [][]int, error) {
	count := 0
	for _, hole := range holes {
		var ok bool
		count, ok = addCandidateCount(count, len(merged), len(hole))
		if !ok {
			count = 0
			break
		}
	}
	best, bestD := 0, math.Inf(1)
	unique := true
	id := 0
	for _, hole := range holes {
		for _, hv := range hole {
			for _, mv := range merged {
				du, dw := ps[hv].u-ps[mv].u, ps[hv].w-ps[mv].w
				d := du*du + dw*dw
				// cmp.Compare orders NaN before every number. The plain test settles almost every candidate.
				switch {
				case d > bestD:
				case id == 0 || cmp.Less(d, bestD):
					best, bestD, unique = id, d, true
				case cmp.Compare(d, bestD) == 0:
					unique = false
				}
				id++
			}
		}
	}
	accepts := func(c bridgeCandidate) ([]int, [][]int, bool) {
		holeIdx, h, m := bridgeEnds(holes, len(merged), c.id)
		a, b := ps[merged[m]], ps[holes[holeIdx][h]]
		if !bridgeClear(ps, merged, holes, holeIdx, m, h) ||
			!insidePolygon(ps, merged, pt2{(a.u + b.u) / 2, (a.w + b.w) / 2}) {
			return nil, nil, false
		}
		spliced, rest := spliceBridge(merged, holes, holeIdx, m, h)
		return spliced, rest, true
	}
	if id > 0 && unique {
		if spliced, rest, ok := accepts(bridgeCandidate{d: bestD, id: best}); ok {
			return spliced, rest, nil
		}
	}
	if cap(*scratch) < count {
		// The list grows while the first holes are spliced; the spare quarter saves most of those allocations.
		*scratch = make([]bridgeCandidate, 0, count+min(count/4, math.MaxInt-count))
	}
	cands := (*scratch)[:0]
	buildCandidates := func() {
		cands = cands[:0]
		for _, hole := range holes {
			for _, hv := range hole {
				for _, mv := range merged {
					du, dw := ps[hv].u-ps[mv].u, ps[hv].w-ps[mv].w
					cands = append(cands, bridgeCandidate{d: du*du + dw*dw, id: len(cands)})
				}
			}
		}
		*scratch = cands
	}
	buildCandidates()
	// Tied nearest candidates usually pass, and the sort below would then pick the one pdqsort leaves first. Pick
	// that one without sorting everything; when it is rejected, sort in enumeration order as before.
	if len(cands) > 0 {
		bridgeFirstSort(cands)
		if spliced, rest, ok := accepts(cands[0]); ok {
			return spliced, rest, nil
		}
		buildCandidates()
	}
	// cmp.Compare orders NaN before every number, so the order stays total.
	slices.SortFunc(cands, func(a, b bridgeCandidate) int { return cmp.Compare(a.d, b.d) })
	for _, c := range cands {
		if spliced, rest, ok := accepts(c); ok {
			return spliced, rest, nil
		}
	}
	return nil, nil, fmt.Errorf("%w: no segment joins a hole of the face to its outer boundary", decaderr.ErrUnsupported)
}

func spliceBridge(merged []int, holes [][]int, holeIdx, mergedIdx, holePos int) ([]int, [][]int) {
	hole := holes[holeIdx]
	spliced := make([]int, 0, len(merged)+len(hole)+2)
	spliced = append(spliced, merged[:mergedIdx+1]...)
	for k := range len(hole) + 1 {
		spliced = append(spliced, hole[(holePos+k)%len(hole)])
	}
	spliced = append(spliced, merged[mergedIdx])
	spliced = append(spliced, merged[mergedIdx+1:]...)
	rest := append([][]int(nil), holes[:holeIdx]...)
	rest = append(rest, holes[holeIdx+1:]...)
	return spliced, rest
}

func addCandidateCount(count, merged, hole int) (int, bool) {
	if merged != 0 && hole > (math.MaxInt-count)/merged {
		return 0, false
	}
	return count + merged*hole, true
}

// bridgeClear reports whether the segment from merged[m] to holes[hole][h]
// meets no polygon edge except at its own two end points and leaves position m
// into the polygon's corner there. An earlier bridge leaves each of its two
// vertices at two positions of merged; both are equally near a hole, and a hole
// spliced at the one whose corner faces away tangles the polygon.
func bridgeClear(ps []pt2, merged []int, holes [][]int, hole, m, h int) bool {
	a, b := ps[merged[m]], ps[holes[hole][h]]
	n := len(merged)
	if samePt(a, b) || !insideCorner(ps[merged[(m+n-1)%n]], a, ps[merged[(m+1)%n]], b) {
		return false
	}
	blocked := func(loop []int) bool {
		for i, vi := range loop {
			p, q := ps[vi], ps[loop[(i+1)%len(loop)]]
			switch {
			case samePt(p, a) || samePt(p, b):
				if collinearOverlap(a, b, p, q) {
					return true
				}
			case samePt(q, a) || samePt(q, b):
				if collinearOverlap(a, b, q, p) {
					return true
				}
			case segmentsTouch(a, b, p, q):
				return true
			}
		}
		return false
	}
	return !blocked(merged) && !slices.ContainsFunc(holes, blocked)
}

// insideCorner reports whether the direction from at to p lies strictly inside
// the corner prev, at, next of a counter-clockwise polygon, whose inside is to
// the left of each edge. A corner that turns left needs p left of both edges;
// any other corner needs p left of either.
func insideCorner(prev, at, next, p pt2) bool {
	in, out := orient(prev, at, p) > 0, orient(at, next, p) > 0
	if orient(prev, at, next) > 0 {
		return in && out
	}
	return in || out
}

// collinearOverlap reports whether segment ab and the edge end→other, which
// meets ab at end, run along each other.
func collinearOverlap(a, b, end, other pt2) bool {
	if orient(a, b, other) != 0 {
		return false
	}
	far := a
	if samePt(end, a) {
		far = b
	}
	du, dw := far.u-end.u, far.w-end.w
	return (other.u-end.u)*du+(other.w-end.w)*dw > 0
}

// earClip triangulates the weakly simple counter-clockwise polygon poly by
// clipping strictly convex ears that no other vertex touches. A vertex at the
// same position as an ear corner (a bridge's second copy) does not block it.
// Of the ears that are free it clips the best shaped first, which keeps the
// nearly collinear vertices of a straight boundary run out of triangles of
// their own: such a sliver is exact in the plane but can fold when a later
// placement rounds its vertices.
func earClip(ps []pt2, poly []int) ([][3]int, error) {
	return earClipFrom(ps, poly, earGridMin)
}

// earClipFrom is earClip with the fewest corners it reads through an earGrid. Every gridMin gives the same result.
func earClipFrom(ps []pt2, poly []int, gridMin int) ([][3]int, error) {
	n := len(poly)
	if n <= 3 {
		return earClipLast(ps, poly, make([][3]int, 0, n))
	}
	// The polygon is a ring of slots 0..n-1 in poly order. A clipped slot leaves the ring, so the slots still in it
	// keep their relative order and slot order equals the position order of the scan over the current vertices.
	prev, next := make([]int, n), make([]int, n)
	alive := make([]bool, n)
	for i := range n {
		prev[i], next[i], alive[i] = (i+n-1)%n, (i+1)%n, true
	}
	ring := &earRing{ps: ps, poly: poly, prev: prev, next: next, alive: alive}
	if n >= gridMin {
		ring.grid = newEarGrid(ps, poly)
	}
	tris := make([][3]int, 0, n)
	// version[i] counts the changes to slot i's triangle. A heap or parked entry is current only when its version is.
	version := make([]int, n)
	turns := make([]int, n)
	qualities := make([]float64, n)
	// waiting[v] holds the ears parked because slot v blocks them.
	waiting := make([][]earEntry, n)
	var heap earHeap
	update := func(at int) {
		a, b, c := ps[poly[prev[at]]], ps[poly[at]], ps[poly[next[at]]]
		turns[at] = orient(a, b, c)
		if turns[at] > 0 {
			qualities[at] = earQuality(a, b, c)
		}
	}
	for i := range n {
		update(i)
	}
	for i := range n {
		if turns[i] > 0 {
			heap.push(earEntry{planarEar{i, qualities[i]}, version[i]})
		}
	}
	for left := n; left > 3; left-- {
		clip := -1
		for len(heap) > 0 {
			e := heap.pop()
			if !alive[e.at] || e.version != version[e.at] {
				continue
			}
			blocker := ring.blocker(e.at)
			if blocker < 0 {
				clip = e.at
				break
			}
			waiting[blocker] = append(waiting[blocker], e)
		}
		if clip < 0 {
			return nil, fmt.Errorf("%w: the face's boundary has no ear to clip", decaderr.ErrUnsupported)
		}
		p, q := prev[clip], next[clip]
		tris = append(tris, [3]int{poly[p], poly[clip], poly[q]})
		alive[clip] = false
		next[p], prev[q] = q, p
		if ring.grid != nil {
			ring.grid.drop(clip, ps[poly[clip]])
		}
		// The ears the clipped slot blocked may be free now; the heap decides again when it reaches them.
		for _, e := range waiting[clip] {
			if alive[e.at] && e.version == version[e.at] {
				heap.push(e)
			}
		}
		waiting[clip] = nil
		if left-1 > 3 {
			for _, at := range [2]int{p, q} {
				version[at]++
				update(at)
				if turns[at] > 0 {
					heap.push(earEntry{planarEar{at, qualities[at]}, version[at]})
				}
			}
		}
	}
	rest := make([]int, 0, 3)
	for i := range n {
		if alive[i] {
			rest = append(rest, poly[i])
		}
	}
	return earClipLast(ps, rest, tris)
}

// earClipLast closes the triangulation with the last three vertices.
func earClipLast(ps []pt2, idx []int, tris [][3]int) ([][3]int, error) {
	if orient(ps[idx[0]], ps[idx[1]], ps[idx[2]]) <= 0 {
		return nil, fmt.Errorf("%w: the face's boundary closes on a degenerate triangle", decaderr.ErrUnsupported)
	}
	return append(tris, [3]int{idx[0], idx[1], idx[2]}), nil
}

// earEntry is a candidate ear and the version of the slot's triangle it was made for.
type earEntry struct {
	planarEar
	version int
}

// earHeap is a binary min-heap in comparePlanarEars order, so its top is the best ear.
type earHeap []earEntry

func (h *earHeap) push(e earEntry) {
	*h = append(*h, e)
	s := *h
	i := len(s) - 1
	for i > 0 {
		parent := (i - 1) / 2
		if comparePlanarEars(s[i].planarEar, s[parent].planarEar) >= 0 {
			break
		}
		s[i], s[parent] = s[parent], s[i]
		i = parent
	}
}

func (h *earHeap) pop() earEntry {
	s := *h
	top := s[0]
	last := len(s) - 1
	s[0] = s[last]
	s = s[:last]
	*h = s
	i := 0
	for {
		l, r, least := 2*i+1, 2*i+2, i
		if l < last && comparePlanarEars(s[l].planarEar, s[least].planarEar) < 0 {
			least = l
		}
		if r < last && comparePlanarEars(s[r].planarEar, s[least].planarEar) < 0 {
			least = r
		}
		if least == i {
			return top
		}
		s[i], s[least] = s[least], s[i]
		i = least
	}
}

// earRing is the polygon earClip has left, as a ring of slots into poly.
type earRing struct {
	ps         []pt2
	poly       []int
	prev, next []int
	alive      []bool
	// grid holds the slots still in the ring by place, or is nil where blocker scans them all.
	grid *earGrid
}

// blocker returns a slot that earBlocked finds in the triangle of the ear at slot at, or -1 when none does. It applies
// earBlocked's tests. Which of several blockers it returns does not change earClip's result: an ear parks on one and is
// read again once that one leaves the ring, so it becomes free only when the last of its blockers has left.
func (r *earRing) blocker(at int) int {
	ps, poly := r.ps, r.poly
	a, b, c := ps[poly[r.prev[at]]], ps[poly[at]], ps[poly[r.next[at]]]
	finite := finitePt(a) && finitePt(b) && finitePt(c)
	minU, maxU := math.Min(a.u, math.Min(b.u, c.u)), math.Max(a.u, math.Max(b.u, c.u))
	minW, maxW := math.Min(a.w, math.Min(b.w, c.w)), math.Max(a.w, math.Max(b.w, c.w))
	blocks := func(p pt2) bool {
		if samePt(p, a) || samePt(p, b) || samePt(p, c) {
			return false
		}
		return orient(a, b, p) >= 0 && orient(b, c, p) >= 0 && orient(c, a, p) >= 0
	}
	if g := r.grid; g != nil {
		left, right := g.column(minU), g.column(maxU)
		bottom, top := g.row(minW), g.row(maxW)
		// A box over that many cells is read faster by the scan of the ring. The grid holds finite points alone.
		if (right-left+1)*(top-bottom+1) <= len(poly)/4 {
			for row := bottom; row <= top; row++ {
				for cell := row*g.nu + left; cell <= row*g.nu+right; cell++ {
					for _, v := range g.items[g.start[cell]:g.end[cell]] {
						p := ps[poly[v]]
						if p.u < minU || p.u > maxU || p.w < minW || p.w > maxW {
							continue
						}
						if blocks(p) {
							return int(v)
						}
					}
				}
			}
			return -1
		}
	}
	for v := range r.alive {
		if !r.alive[v] {
			continue
		}
		p := ps[poly[v]]
		// Keep non-finite points on the exact-predicate path. The box proof only holds for finite coordinates.
		if finite && finitePt(p) && (p.u < minU || p.u > maxU || p.w < minW || p.w > maxW) {
			continue
		}
		if blocks(p) {
			return v
		}
	}
	return -1
}

// earQuality is twice the triangle's area over the square of its longest side:
// zero for a sliver, about 0.87 for an equilateral triangle.
func earQuality(a, b, c pt2) float64 {
	area2 := math.Abs((b.u-a.u)*(c.w-a.w) - (b.w-a.w)*(c.u-a.u))
	long := 0.0
	du, dw := b.u-a.u, b.w-a.w
	long = math.Max(long, du*du+dw*dw)
	du, dw = c.u-b.u, c.w-b.w
	long = math.Max(long, du*du+dw*dw)
	du, dw = a.u-c.u, a.w-c.w
	long = math.Max(long, du*du+dw*dw)
	if long == 0 {
		return 0
	}
	return area2 / long
}

func earBlocked(ps []pt2, idx []int, ia, ib, ic int) bool {
	a, b, c := ps[ia], ps[ib], ps[ic]
	if finitePt(a) && finitePt(b) && finitePt(c) {
		// Keep non-finite points on the old exact-predicate path. The box proof
		// only holds for finite coordinates, and orient owns their behavior.
		minU, maxU := math.Min(a.u, math.Min(b.u, c.u)), math.Max(a.u, math.Max(b.u, c.u))
		minW, maxW := math.Min(a.w, math.Min(b.w, c.w)), math.Max(a.w, math.Max(b.w, c.w))
		for _, v := range idx {
			p := ps[v]
			if samePt(p, a) || samePt(p, b) || samePt(p, c) {
				continue
			}
			if finitePt(p) && (p.u < minU || p.u > maxU || p.w < minW || p.w > maxW) {
				continue
			}
			if orient(a, b, p) >= 0 && orient(b, c, p) >= 0 && orient(c, a, p) >= 0 {
				return true
			}
		}
		return false
	}
	for _, v := range idx {
		p := ps[v]
		if samePt(p, a) || samePt(p, b) || samePt(p, c) {
			continue
		}
		if orient(a, b, p) >= 0 && orient(b, c, p) >= 0 && orient(c, a, p) >= 0 {
			return true
		}
	}
	return false
}

func finitePt(p pt2) bool {
	return !math.IsNaN(p.u) && !math.IsInf(p.u, 0) && !math.IsNaN(p.w) && !math.IsInf(p.w, 0)
}

// sliverQuality is the earQuality below which a triangle counts as a sliver.
const sliverQuality = 1e-6

type undirected struct{ a, b int }

func edgeKey(a, b int) undirected { return undirected{min(a, b), max(a, b)} }

// flipSlivers replaces the long edge of each sliver by the other diagonal of
// the quadrilateral it closes, when both new triangles are counter-clockwise
// and each is better shaped than the sliver. A run of collinear boundary
// vertices ends as a fan of triangles from one apex, not as triangles that join
// three of its own vertices.
func flipSlivers(ps []pt2, tris [][3]int) [][3]int {
	quality := func(t [3]int) float64 { return earQuality(ps[t[0]], ps[t[1]], ps[t[2]]) }
	for range 4 * len(tris) {
		owners := map[undirected][]int{}
		for i, t := range tris {
			for k := range 3 {
				key := edgeKey(t[k], t[(k+1)%3])
				owners[key] = append(owners[key], i)
			}
		}
		flipped := false
		for i, t := range tris {
			q := quality(t)
			if q >= sliverQuality {
				continue
			}
			// The sliver's long edge is the one opposite its flat vertex.
			lenSq := func(a, b int) float64 {
				du, dw := ps[a].u-ps[b].u, ps[a].w-ps[b].w
				return du*du + dw*dw
			}
			long := 0
			for k := 1; k < 3; k++ {
				if lenSq(t[k], t[(k+1)%3]) > lenSq(t[long], t[(long+1)%3]) {
					long = k
				}
			}
			p, qv, x := t[long], t[(long+1)%3], t[(long+2)%3]
			shared := owners[edgeKey(p, qv)]
			if len(shared) != 2 {
				continue
			}
			j := shared[0]
			if j == i {
				j = shared[1]
			}
			var y int
			for _, v := range tris[j] {
				if v != p && v != qv {
					y = v
				}
			}
			// The sliver is (p, qv, x) and its neighbour holds (qv, p, y).
			first, second := [3]int{p, y, x}, [3]int{y, qv, x}
			if orient(ps[first[0]], ps[first[1]], ps[first[2]]) <= 0 ||
				orient(ps[second[0]], ps[second[1]], ps[second[2]]) <= 0 {
				continue
			}
			if min(quality(first), quality(second)) <= 2*min(q, quality(tris[j])) {
				continue
			}
			tris[i], tris[j] = first, second
			flipped = true
			break
		}
		if !flipped {
			break
		}
	}
	return tris
}
