package revolvemesh

import (
	"cmp"
	"context"
	"errors"
	"fmt"
	"math"
	"runtime"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvecontactmemo"
	"github.com/lestrrat-3d/r3"
)

// RevolveFacetAudit holds the positive-area proof and boxes for one stored
// mesh. The caller keeps the vertices and triangles unchanged through Audit.
type RevolveFacetAudit struct {
	verts []r3.Vec
	tris  [][3]int
	boxes [][2]r3.Vec
	delta float64
	// unordered says that the unordered pair search finds the candidate pairs (Unordered).
	unordered bool
}

// PrepareRevolveFacetAudit proves positive area before beginning pair work.
// It saves the boxes the scan needs without building the exact pair records.
func PrepareRevolveFacetAudit(budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int, delta float64) (RevolveFacetAudit, error) {
	if err := budget.Err(); err != nil {
		return RevolveFacetAudit{}, err
	}
	if err := checkRevolveFacetDisplacement(delta); err != nil {
		return RevolveFacetAudit{}, err
	}
	boxes := make([][2]r3.Vec, len(tris))
	for i, tri := range tris {
		if err := budget.Step(); err != nil {
			return RevolveFacetAudit{}, err
		}
		p, q, r := verts[tri[0]], verts[tri[1]], verts[tri[2]]
		if !proofbound.FiniteVec(p) || !proofbound.FiniteVec(q) || !proofbound.FiniteVec(r) {
			return RevolveFacetAudit{}, revolveFacetNonFinite(i)
		}
		if !revolveFacetAreaFloat(p, q, r, delta) {
			exact, _ := NewRevolveAuditTri(verts, tri)
			if err := RequireRevolveFacetArea(exact, i, delta); err != nil {
				return RevolveFacetAudit{}, err
			}
		}
		boxes[i] = meshbool.TriBox(verts, tri)
	}
	if err := budget.Err(); err != nil {
		return RevolveFacetAudit{}, err
	}
	return RevolveFacetAudit{verts: verts, tris: tris, boxes: boxes, delta: delta}, nil
}

// FacetBoxes is PrepareRevolveFacetAudit without the proof of the areas, for PairWork.Check of a mesh that has one.
func FacetBoxes(verts []r3.Vec, tris [][3]int, delta float64) RevolveFacetAudit {
	boxes := make([][2]r3.Vec, len(tris))
	for i, tri := range tris {
		boxes[i] = meshbool.TriBox(verts, tri)
	}
	return RevolveFacetAudit{verts: verts, tris: tris, boxes: boxes, delta: delta}
}

// revolveFacetAreaFloat accepts only when a lower bound on the cross-product
// norm clears an upper bound on the change in that norm. Unresolved facets
// still use the dyadic positive-area gate.
func revolveFacetAreaFloat(p, q, r r3.Vec, delta float64) bool {
	u, v := RevIvPointDiff(q, p), RevIvPointDiff(r, p)
	n := RevIvCross(u, v)
	l1 := func(x RevIvVec) float64 {
		return proofbound.AbsSumUpper(
			max(math.Abs(x[0].Lo), math.Abs(x[0].Hi)),
			max(math.Abs(x[1].Lo), math.Abs(x[1].Hi)),
			max(math.Abs(x[2].Lo), math.Abs(x[2].Hi)),
		)
	}
	held := max(n[0].Lo, -n[0].Hi, n[1].Lo, -n[1].Hi, n[2].Lo, -n[2].Hi)
	allow := revolveFacetAreaAllowance(l1(u), l1(v), delta)
	return held > allow && !proofbound.IsNonFinite(l1(n))
}

// Audit charges the scan and the reserved pair tests against the same
// cumulative ceiling. Exact triangles are needed only once the scan fits.
func (a RevolveFacetAudit) Audit(budget *proofbound.WorkBudget, charged uint64) (uint64, error) {
	work, err := a.audit(budget, charged)
	return work.Total, err
}

// AuditWithMemo can reuse an ordinary context-budgeted audit. Callers with a
// custom or replay budget use Audit.
func (a RevolveFacetAudit) AuditWithMemo(ctx context.Context, memo *revolvecontactmemo.Memo, chord float64, charged uint64) (uint64, error) {
	budget := proofbound.NewWorkBudget(ctx)
	const ceiling = proofbound.MaxFacetPairTestsPerCall
	// The memo's key does not name the search, and the unordered search admits meshes the others refuse.
	if memo == nil || charged > ceiling || a.unordered {
		return a.Audit(budget, charged)
	}
	key, ok := revolvecontactmemo.NewKey(ctx, a.verts, a.tris, chord, a.delta, charged)
	if !ok {
		return a.Audit(budget, charged)
	}
	if work, ok := memo.Load(key); ok && work.Total <= ceiling-charged {
		if done, err := budget.StepN(work.Scan); err != nil {
			return done, err
		}
		if work.Scan == work.Total {
			return work.Total, budget.Err()
		}
		// Pair work is already reserved when exact record preparation polls.
		for i := 0; i < len(a.tris); i += proofbound.WorkPollInterval {
			if err := budget.Err(); err != nil {
				return work.Total, err
			}
		}
		if _, err := budget.StepN(work.Total - work.Scan); err != nil {
			return work.Total, err
		}
		return work.Total, budget.Err()
	}
	work, err := a.audit(budget, charged)
	if err == nil {
		memo.Store(key, work)
	}
	return work.Total, err
}

func (a RevolveFacetAudit) audit(budget *proofbound.WorkBudget, charged uint64) (revolvecontactmemo.Work, error) {
	list := adaptiveContactCandidates
	if a.unordered {
		list = unorderedContactCandidates
	}
	return auditRevolveBoxes(budget, a.boxes, a.tris, a.delta, charged, list, func(margin float64) (revolveRowPairs, error) {
		pairs, err := newAllFacetPairs(budget, a.verts, a.tris, a.delta)
		if err != nil {
			return revolveRowPairs{}, err
		}
		return revolveRowPairs{
			tris:   a.tris,
			apart:  func(i, j int) bool { return BoxGapExceeds(a.boxes[i], a.boxes[j], margin) },
			worker: func() func([3]int, int, int, int) error { return pairs.Audit },
		}, nil
	})
}

func auditRevolveBoxes(budget *proofbound.WorkBudget, boxes [][2]r3.Vec, tris [][3]int, delta float64, charged uint64,
	list func(*revolveCandidateBudget, [][2]r3.Vec, [][3]int, float64) ([][]int32, error),
	prepare func(margin float64) (revolveRowPairs, error),
) (revolvecontactmemo.Work, error) {
	margin := proofbound.ProductUpper(2, delta)
	if !(margin >= 0) || proofbound.IsNonFinite(margin) {
		return revolvecontactmemo.Work{}, fmt.Errorf("%w: revolve facet audit has no finite margin", decaderr.ErrUnsupported)
	}
	ceiling := uint64(proofbound.MaxFacetPairTestsPerCall)
	if charged > ceiling {
		return revolvecontactmemo.Work{}, revolveFacetPairWorkLimit()
	}
	scan := revolveCandidateBudget{parent: budget, remaining: ceiling - charged}
	rows, err := list(&scan, boxes, tris, margin)
	work := revolvecontactmemo.Work{Scan: scan.used, Total: scan.used}
	if errors.Is(err, proofbound.ErrWallWorkBudget) {
		return work, revolveFacetPairWorkLimit()
	}
	if err != nil {
		return work, err
	}
	count := revolveRowsLen(rows)
	if uint64(count) > scan.remaining {
		return work, revolveFacetPairWorkLimit()
	}
	work.Total += uint64(count)
	if count == 0 {
		return work, budget.Err()
	}
	pairs, err := prepare(margin)
	if err != nil {
		return work, err
	}
	err = pairs.audit(budget, rows, runtime.GOMAXPROCS(0) > 1 && count >= revolveParallelMinPairs)
	return work, err
}

func revolveAuditBoxes(data []RevolveAuditTri) [][2]r3.Vec {
	boxes := make([][2]r3.Vec, len(data))
	for i := range data {
		boxes[i] = data[i].Box
	}
	return boxes
}

type revolveCandidateBudget struct {
	parent    *proofbound.WorkBudget
	remaining uint64
	used      uint64
}

// stepN preserves each successful charge and the first failed Step, even
// when the ceiling or a cancellation poll falls inside a leaf batch.
func (b *revolveCandidateBudget) stepN(n uint64) error {
	permitted := min(n, b.remaining)
	done, err := b.parent.StepN(permitted)
	b.remaining -= done
	b.used += done
	if err == nil && permitted < n {
		return proofbound.ErrWallWorkBudget
	}
	return err
}

type revolveBoxGap struct {
	margin, next float64
	fast         bool
}

func newRevolveBoxGap(margin float64) revolveBoxGap {
	return revolveBoxGap{margin: margin, next: proofarith.NextUp(margin), fast: margin >= 0 && margin < math.MaxFloat64}
}

func (g revolveBoxGap) exceeds(gap float64) bool {
	if g.fast {
		return gap > g.next
	}
	return freeform.DownRound(gap) > g.margin
}

// separates reports whether the box from lo to hi lies farther than the margin
// from b on some axis. It reads b in place: most pairs answer on the first axis,
// so copying b would cost more than the test.
func (g revolveBoxGap) separates(lo, hi r3.Vec, b *[2]r3.Vec) bool {
	if !g.fast {
		return BoxGapExceeds([2]r3.Vec{lo, hi}, *b, g.margin)
	}
	return b[0].X-hi.X > g.next || lo.X-b[1].X > g.next ||
		b[0].Y-hi.Y > g.next || lo.Y-b[1].Y > g.next ||
		b[0].Z-hi.Z > g.next || lo.Z-b[1].Z > g.next
}

// sweepContactCandidates keeps the one-visit-per-pair scan used by composite
// sweeps, where many boxes can overlap within a single span. Here and in the
// searches below, the visits of one box are charged together, so a refused scan
// runs at most one box past the ceiling and still charges exactly the ceiling.
func sweepContactCandidates(budget *revolveCandidateBudget, boxes [][2]r3.Vec, tris [][3]int, margin float64) ([][]int32, error) {
	return sweepContactCandidatesAlong(budget, boxes, tris, revolveBoxSweepAxis(boxes), margin)
}

func sweepContactCandidatesAlong(budget *revolveCandidateBudget, boxes [][2]r3.Vec, tris [][3]int, axis int,
	margin float64) ([][]int32, error) {
	gap := newRevolveBoxGap(margin)
	order := make([]int32, len(boxes))
	for i := range order {
		order[i] = int32(i)
	}
	slices.SortStableFunc(order, func(a, b int32) int {
		return cmp.Compare(boxCoord(boxes[a][0], axis), boxCoord(boxes[b][0], axis))
	})
	rows := make([][]int32, len(boxes))
	for p, i := range order {
		lo, hi := boxes[i][0], boxes[i][1]
		end := boxCoord(hi, axis)
		visits := uint64(0)
		for _, j := range order[p+1:] {
			visits++
			if gap.exceeds(boxCoord(boxes[j][0], axis) - end) {
				break
			}
			if !gap.separates(lo, hi, &boxes[j]) {
				first, second := min(i, j), max(i, j)
				rows[first] = append(rows[first], second)
			}
		}
		if err := budget.stepN(visits); err != nil {
			return nil, err
		}
	}
	if err := addIncidentCandidates(budget, rows, tris); err != nil {
		return nil, err
	}
	for i, row := range rows {
		slices.Sort(row)
		rows[i] = slices.Compact(row)
	}
	return rows, nil
}

// adaptiveContactCandidates chooses between two searches that return the same
// complete set of candidate pairs. The choice affects work, never admission.
func adaptiveContactCandidates(budget *revolveCandidateBudget, boxes [][2]r3.Vec, tris [][3]int, margin float64) ([][]int32, error) {
	sweep, err := preferContactSweep(budget, boxes, margin)
	if err != nil {
		return nil, err
	}
	if sweep {
		return sweepContactCandidates(budget, boxes, tris, margin)
	}
	return revolveContactCandidates(budget, boxes, tris, margin)
}

// preferContactSweep estimates one-dimensional sweep visits using bins of low
// coordinates. A bin includes earlier starts too, so the count normally
// overestimates the sweep's visits. It is only a strategy choice; both searches
// apply the same full three-dimensional box and shared-vertex tests. Reserve
// 600,000 of the fixed eight-million-work budget for incident and audit work.
func preferContactSweep(budget *revolveCandidateBudget, boxes [][2]r3.Vec, margin float64) (bool, error) {
	const bins = 4096
	if len(boxes) == 0 {
		return false, nil
	}
	// The axis choice visits every box three times and the extent once.
	if err := budget.stepN(4 * uint64(len(boxes))); err != nil {
		return false, err
	}
	axis := revolveBoxSweepAxis(boxes)
	lo, hi := math.Inf(1), math.Inf(-1)
	for _, t := range boxes {
		lo = min(lo, boxCoord(t[0], axis))
		hi = max(hi, boxCoord(t[1], axis))
	}
	extent := hi - lo
	if !(extent > 0) || proofbound.IsNonFinite(extent) {
		return false, nil
	}
	bin := func(x float64) int {
		f := (x - lo) / extent * float64(bins)
		if !(f >= 0) {
			return 0
		}
		if f >= bins {
			return bins - 1
		}
		return int(f)
	}
	if err := budget.stepN(uint64(len(boxes)) + bins); err != nil {
		return false, err
	}
	var counts [bins + 1]int
	for _, t := range boxes {
		counts[bin(boxCoord(t[0], axis))+1]++
	}
	for i := 1; i <= bins; i++ {
		counts[i] += counts[i-1]
	}
	var projected uint64
	for i, t := range boxes {
		a := bin(boxCoord(t[0], axis))
		b := min(bins-1, bin(boxCoord(t[1], axis)+margin)+1)
		visits := uint64(counts[b+1]-counts[a]) + 1
		if visits > 7_400_000-projected {
			return false, budget.stepN(uint64(i) + 1)
		}
		projected += visits
	}
	return true, budget.stepN(uint64(len(boxes)))
}

type revolveBoxNode struct {
	box         [2]r3.Vec
	left, right int
	start, end  int
}

// revolveBoxLeaf is the most boxes a leaf of a revolveBoxTree holds.
const revolveBoxLeaf = 8

// revolveBoxTree is a balanced median split of the boxes. A leaf holds the
// boxes order[start:end].
type revolveBoxTree struct {
	nodes []revolveBoxNode
	order []int32
}

// newRevolveBoxTree builds the tree over a nonempty list of boxes.
func newRevolveBoxTree(budget *revolveCandidateBudget, boxes [][2]r3.Vec) (revolveBoxTree, error) {
	order := make([]int32, len(boxes))
	for i := range order {
		order[i] = int32(i)
	}
	nodes := make([]revolveBoxNode, 0, len(boxes)*2)
	centers := make([][3]float64, len(boxes))
	for i := range boxes {
		box := &boxes[i]
		centers[i] = [3]float64{
			box[0].X/2 + box[1].X/2,
			box[0].Y/2 + box[1].Y/2,
			box[0].Z/2 + box[1].Z/2,
		}
	}
	// Select the median without sorting either half. Every comparison is
	// charged, including a pivot that splits poorly, once per partition pass.
	// keys holds the centers of order[start:end] on the split axis and moves with it.
	buffer := make([]float64, len(boxes))
	selectMedian := func(start, end, axis, middle int) error {
		order, keys := order[start:end], buffer[start:end]
		for i, id := range order {
			keys[i] = centers[id][axis]
		}
		middle -= start
		lo, hi := 0, len(order)-1
		for lo < hi {
			at := lo + (hi-lo)/2
			pivot, pivotKey := order[at], keys[at]
			i, j := lo, hi
			steps := uint64(0)
			for i <= j {
				for {
					steps++
					if c := cmp.Compare(keys[i], pivotKey); c > 0 || c == 0 && order[i] >= pivot {
						break
					}
					i++
				}
				for {
					steps++
					if c := cmp.Compare(pivotKey, keys[j]); c > 0 || c == 0 && pivot >= order[j] {
						break
					}
					j--
				}
				if i <= j {
					order[i], order[j] = order[j], order[i]
					keys[i], keys[j] = keys[j], keys[i]
					i++
					j--
				}
			}
			if err := budget.stepN(steps); err != nil {
				return err
			}
			if middle <= j {
				hi = j
			} else if middle >= i {
				lo = i
			} else {
				break
			}
		}
		return nil
	}
	var build func(int, int) (int, error)
	build = func(start, end int) (int, error) {
		if err := budget.stepN(uint64(end - start)); err != nil {
			return 0, err
		}
		box := boxes[order[start]]
		for _, id := range order[start:end] {
			b := &boxes[id]
			box[0].X, box[0].Y, box[0].Z = min(box[0].X, b[0].X), min(box[0].Y, b[0].Y), min(box[0].Z, b[0].Z)
			box[1].X, box[1].Y, box[1].Z = max(box[1].X, b[1].X), max(box[1].Y, b[1].Y), max(box[1].Z, b[1].Z)
		}
		index := len(nodes)
		nodes = append(nodes, revolveBoxNode{box: box, left: -1, right: -1, start: start, end: end})
		if end-start <= revolveBoxLeaf {
			return index, nil
		}
		dx, dy, dz := box[1].X-box[0].X, box[1].Y-box[0].Y, box[1].Z-box[0].Z
		axis := 0
		if dy > dx {
			axis = 1
			dx = dy
		}
		if dz > dx {
			axis = 2
		}
		middle := start + (end-start)/2
		if err := selectMedian(start, end, axis, middle); err != nil {
			return 0, err
		}
		left, err := build(start, middle)
		if err != nil {
			return 0, err
		}
		right, err := build(middle, end)
		if err != nil {
			return 0, err
		}
		nodes[index].left, nodes[index].right = left, right
		return index, nil
	}
	if _, err := build(0, len(order)); err != nil {
		return revolveBoxTree{}, err
	}
	return revolveBoxTree{nodes: nodes, order: order}, nil
}

// revolveContactCandidates lists each pair whose boxes cannot be proved apart,
// and every pair that shares a vertex.
func revolveContactCandidates(budget *revolveCandidateBudget, boxes [][2]r3.Vec, tris [][3]int, margin float64) ([][]int32, error) {
	if len(boxes) == 0 {
		return make([][]int32, 0), nil
	}
	tree, err := newRevolveBoxTree(budget, boxes)
	if err != nil {
		return nil, err
	}
	nodes, order := tree.nodes, tree.order
	rows := make([][]int32, len(boxes))
	gap := newRevolveBoxGap(margin)
	// Each balanced median split halves the remaining range. An int-sized
	// range needs fewer than 64 levels, with at most one pending sibling per level.
	var pending [64]int
	for i := range boxes {
		lo, hi := boxes[i][0], boxes[i][1]
		visits := uint64(0)
		pending[0] = 0
		for top := 1; top > 0; {
			top--
			n := &nodes[pending[top]]
			visits++
			if gap.separates(lo, hi, &n.box) {
				continue
			}
			if n.left >= 0 {
				pending[top], pending[top+1] = n.left, n.right
				top += 2
				continue
			}
			leaf := order[n.start:n.end]
			visits += uint64(len(leaf))
			for _, j := range leaf {
				if int(j) > i && !gap.separates(lo, hi, &boxes[j]) {
					rows[i] = append(rows[i], j)
				}
			}
		}
		if err := budget.stepN(visits); err != nil {
			return nil, err
		}
	}
	if err := addIncidentCandidates(budget, rows, tris); err != nil {
		return nil, err
	}
	for i, row := range rows {
		slices.Sort(row)
		rows[i] = slices.Compact(row)
	}
	return rows, nil
}

func addIncidentCandidates(budget *revolveCandidateBudget, rows [][]int32, tris [][3]int) error {
	incident := make(map[int][]int32)
	for i, tri := range tris {
		for _, v := range tri {
			incident[v] = append(incident[v], int32(i))
		}
	}
	// A row keeps only the first occurrence of a partner. The incident
	// walk still charges every visit, including partners already stored.
	var seen []int
	if len(rows) == len(tris) {
		seen = make([]int, len(rows))
	}
	for i, tri := range tris {
		if seen != nil {
			for _, j := range rows[i] {
				seen[j] = i + 1
			}
		}
		for _, v := range tri {
			partners := incident[v]
			before := budget.used
			err := budget.stepN(uint64(len(partners)))
			for _, j := range partners[:budget.used-before] {
				if int(j) <= i || (seen != nil && seen[j] == i+1) {
					continue
				}
				if seen != nil {
					seen[j] = i + 1
				}
				rows[i] = append(rows[i], j)
			}
			if err != nil {
				return err
			}
		}
	}
	return nil
}

func boxCoord(v r3.Vec, axis int) float64 {
	switch axis {
	case 0:
		return v.X
	case 1:
		return v.Y
	default:
		return v.Z
	}
}

// revolveSweepAxis picks the coordinate whose boxes overlap least: the one
// with the smallest summed box width per unit of total extent. Any axis lists
// every pair the gap test keeps; the choice only changes how many it lists.
func revolveSweepAxis(data []RevolveAuditTri) int {
	return revolveSweepAxisFor(len(data), func(i int) [2]r3.Vec { return data[i].Box })
}

func revolveBoxSweepAxis(boxes [][2]r3.Vec) int {
	return revolveSweepAxisFor(len(boxes), func(i int) [2]r3.Vec { return boxes[i] })
}

func revolveSweepAxisFor(n int, boxAt func(int) [2]r3.Vec) int {
	best, bestScore := 0, math.Inf(1)
	for axis := range 3 {
		lo, hi, width := math.Inf(1), math.Inf(-1), 0.0
		for i := range n {
			box := boxAt(i)
			a, b := boxCoord(box[0], axis), boxCoord(box[1], axis)
			lo, hi, width = min(lo, a), max(hi, b), width+(b-a)
		}
		if extent := hi - lo; extent > 0 {
			if score := width / extent; score < bestScore {
				best, bestScore = axis, score
			}
		}
	}
	return best
}

// CheckWork applies Audit's fixed pair-work ceiling without running its pair
// predicates: it counts the candidate pairs without listing them. It returns the
// work an audit of this mesh would charge, and Audit's work-limit refusal when
// that passes the ceiling. A modeling operation reads it to chord an operand
// coarser while leaving the predicates to Document.Verify.
func (a RevolveFacetAudit) CheckWork(ctx context.Context, charged uint64) (uint64, error) {
	ceiling := uint64(proofbound.MaxFacetPairTestsPerCall)
	margin := proofbound.ProductUpper(2, a.delta)
	if charged > ceiling {
		return 0, revolveFacetPairWorkLimit()
	}
	if !(margin >= 0) || proofbound.IsNonFinite(margin) {
		return 0, fmt.Errorf("%w: revolve facet audit has no finite margin", decaderr.ErrUnsupported)
	}
	scan := revolveCandidateBudget{parent: proofbound.NewWorkBudget(ctx), remaining: ceiling - charged}
	counter := countContactCandidates
	if a.unordered {
		counter = countUnorderedCandidates
	}
	count, err := counter(&scan, a.boxes, a.tris, len(a.verts), margin)
	if errors.Is(err, proofbound.ErrWallWorkBudget) {
		return scan.used, revolveFacetPairWorkLimit()
	}
	if err != nil {
		return scan.used, err
	}
	if count > scan.remaining {
		return scan.used, revolveFacetPairWorkLimit()
	}
	return scan.used + count, nil
}
