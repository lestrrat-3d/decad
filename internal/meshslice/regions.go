package meshslice

import (
	"cmp"
	"context"
	"errors"
	"fmt"
	"slices"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// ErrNesting marks loops whose regions cannot be read: they touch, cross, or
// nest against their orientation.
var ErrNesting = errors.New("meshslice: the loops do not nest into regions")

// Region is one outer loop and the holes directly inside it, as indices into
// the input loops.
type Region struct {
	Outer int
	Holes []int
}

// planePoint is a loop point's exact plane coordinates (a, b) and its outward
// float box.
type planePoint struct {
	a, b     proofarith.Dyadic
	aLo, aHi float64
	bLo, bHi float64
}

// planeLoop is one input loop in plane coordinates, consecutive equal points
// collapsed.
type planeLoop struct {
	index int
	pts   []planePoint
	// box is the loop's outward float box: aLo, aHi, bLo, bHi.
	box [4]float64
	// twiceArea is the exact shoelace sum, twice the signed area.
	twiceArea proofarith.Dyadic
	parent    int // index into the kept loops, or -1
	depth     int // -1 until computed
}

// planeSegment is one segment of a kept loop: points k and k+1 of loop.
type planeSegment struct {
	loop, k int
	box     [4]float64
}

// workBudget polls a context's Err every 4096 predicate evaluations.
type workBudget struct {
	poll  func() error
	steps int
}

func (w *workBudget) step() error {
	w.steps++
	if w.steps%4096 == 0 {
		return w.poll()
	}
	return nil
}

// Regions groups closed loops lying in the plane through origin, whose normal
// is normal, into regions of an outer loop and the holes directly inside it
// (agent-docs/section-outline-design.md §8). u is an in-plane axis. Every
// predicate is exact over the plane coordinates (E1·(x − origin), E2·(x −
// origin)) with E2 = normal × u and E1 = E2 × normal, held as dyadics, so
// orientation there is orientation seen from the tip of normal.
//
// Consecutive equal points are ignored, and a loop whose points are all
// collinear encloses nothing and joins no region. A counter-clockwise loop is
// an outer loop and a clockwise one a hole. A loop's parent is the smallest
// loop that contains it. Loops that share a point, with each other or with
// themselves beyond the shared end of adjacent segments, and an outer loop at
// odd depth or a hole at even depth, are ErrNesting. Regions come one per
// outer loop in input order, with holes in input order. A canceled context
// returns its error. Every point must be finite, origin and u too, and normal
// nonzero and not parallel to u, which Regions does not recheck.
func Regions(ctx context.Context, origin, normal, u r3.Vec, loops [][]r3.Vec) ([]Region, error) {
	n := proofarith.DyVec(normal)
	e2 := proofarith.DvCross(n, proofarith.DyVec(u))
	e1 := proofarith.DvCross(e2, n)
	o := proofarith.DyVec(origin)
	budget := &workBudget{poll: ctx.Err}
	var kept []planeLoop
	for i, loop := range loops {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		pts := collapse(loop, o, e1, e2)
		if collinear(pts) {
			continue
		}
		kept = append(kept, planeLoop{index: i, pts: pts, box: loopBox(pts), parent: -1, depth: -1})
	}
	if err := checkSimple(budget, kept); err != nil {
		return nil, err
	}
	for i := range kept {
		kept[i].twiceArea = shoelace(kept[i].pts)
		if kept[i].twiceArea.IsZero() {
			// A simple loop that is not collinear encloses area; this guards
			// the parity rule below against a zero it cannot place.
			return nil, fmt.Errorf("%w: loop %d encloses no area", ErrNesting, kept[i].index)
		}
	}
	if err := findParents(budget, kept); err != nil {
		return nil, err
	}
	for i := range kept {
		d := depth(kept, i)
		if (kept[i].twiceArea.Sign() > 0) != (d%2 == 0) {
			return nil, fmt.Errorf("%w: loop %d nests against its orientation", ErrNesting, kept[i].index)
		}
	}
	var regions []Region
	for i, l := range kept {
		if l.twiceArea.Sign() < 0 {
			continue
		}
		r := Region{Outer: l.index}
		for _, c := range kept {
			if c.parent == i {
				r.Holes = append(r.Holes, c.index)
			}
		}
		regions = append(regions, r)
	}
	return regions, nil
}

// collapse projects the loop into exact plane coordinates and drops each
// point equal to the one before it, the last point included against the
// first.
func collapse(loop []r3.Vec, o, e1, e2 proofarith.DyV3) []planePoint {
	pts := make([]planePoint, 0, len(loop))
	for _, x := range loop {
		d := proofarith.DvSub(proofarith.DyVec(x), o)
		p := planePoint{a: proofarith.DvDot(e1, d), b: proofarith.DvDot(e2, d)}
		if len(pts) > 0 && samePoint(pts[len(pts)-1], p) {
			continue
		}
		p.aLo, p.aHi = proofarith.DyFloatDown(p.a), proofarith.DyFloatUp(p.a)
		p.bLo, p.bHi = proofarith.DyFloatDown(p.b), proofarith.DyFloatUp(p.b)
		pts = append(pts, p)
	}
	for len(pts) > 1 && samePoint(pts[len(pts)-1], pts[0]) {
		pts = pts[:len(pts)-1]
	}
	return pts
}

func samePoint(p, q planePoint) bool {
	return proofarith.DyCmp(p.a, q.a) == 0 && proofarith.DyCmp(p.b, q.b) == 0
}

// collinear reports a loop whose points all lie on the line of its first two,
// a single point included.
func collinear(pts []planePoint) bool {
	if len(pts) < 3 {
		return true
	}
	for _, r := range pts[2:] {
		if orient(pts[0], pts[1], r) != 0 {
			return false
		}
	}
	return true
}

// orient is the sign of (q − p) × (r − p): positive when r lies left of the
// directed line p→q.
func orient(p, q, r planePoint) int {
	left := proofarith.DyMul(proofarith.DySubScalar(q.a, p.a), proofarith.DySubScalar(r.b, p.b))
	right := proofarith.DyMul(proofarith.DySubScalar(q.b, p.b), proofarith.DySubScalar(r.a, p.a))
	return proofarith.DyCmp(left, right)
}

func loopBox(pts []planePoint) [4]float64 {
	box := [4]float64{pts[0].aLo, pts[0].aHi, pts[0].bLo, pts[0].bHi}
	for _, p := range pts[1:] {
		box = [4]float64{min(box[0], p.aLo), max(box[1], p.aHi), min(box[2], p.bLo), max(box[3], p.bHi)}
	}
	return box
}

// checkSimple refuses loops that share a point: two segments of different
// loops, two segments of one loop that are not adjacent, or two adjacent
// segments that share more than their common end. A sweep over the
// segments' outward float boxes finds the pairs worth an exact test.
func checkSimple(budget *workBudget, kept []planeLoop) error {
	var segs []planeSegment
	for li, l := range kept {
		for k := range l.pts {
			p, q := l.pts[k], l.pts[(k+1)%len(l.pts)]
			segs = append(segs, planeSegment{loop: li, k: k,
				box: [4]float64{min(p.aLo, q.aLo), max(p.aHi, q.aHi), min(p.bLo, q.bLo), max(p.bHi, q.bHi)}})
		}
	}
	slices.SortFunc(segs, func(x, y planeSegment) int { return cmp.Compare(x.box[0], y.box[0]) })
	for i, s := range segs {
		for _, t := range segs[i+1:] {
			if t.box[0] > s.box[1] {
				break
			}
			if err := budget.step(); err != nil {
				return err
			}
			if t.box[2] > s.box[3] || s.box[2] > t.box[3] || !touches(kept, s, t) {
				continue
			}
			if s.loop == t.loop {
				return fmt.Errorf("%w: loop %d touches itself", ErrNesting, kept[s.loop].index)
			}
			return fmt.Errorf("%w: loops %d and %d share a point", ErrNesting, kept[s.loop].index, kept[t.loop].index)
		}
	}
	return nil
}

// touches reports whether segments s and t share a point they may not share.
func touches(kept []planeLoop, s, t planeSegment) bool {
	ps, pt := kept[s.loop].pts, kept[t.loop].pts
	s0, s1 := ps[s.k], ps[(s.k+1)%len(ps)]
	t0, t1 := pt[t.k], pt[(t.k+1)%len(pt)]
	if s.loop == t.loop {
		m := len(ps)
		switch {
		case (s.k+1)%m == t.k:
			return backtracks(s0, s1, t1)
		case (t.k+1)%m == s.k:
			return backtracks(t0, t1, s1)
		}
	}
	return segmentsShare(s0, s1, t0, t1)
}

// backtracks reports whether the adjacent segments p→q and q→r share more
// than q: r lies on the line through p and q, on p's side of q.
func backtracks(p, q, r planePoint) bool {
	if orient(p, q, r) != 0 {
		return false
	}
	dot := proofarith.DyAdd(
		proofarith.DyMul(proofarith.DySubScalar(r.a, q.a), proofarith.DySubScalar(p.a, q.a)),
		proofarith.DyMul(proofarith.DySubScalar(r.b, q.b), proofarith.DySubScalar(p.b, q.b)))
	return dot.Sign() > 0
}

// segmentsShare reports whether the closed segments p0p1 and q0q1 share a
// point.
func segmentsShare(p0, p1, q0, q1 planePoint) bool {
	o1, o2 := orient(p0, p1, q0), orient(p0, p1, q1)
	o3, o4 := orient(q0, q1, p0), orient(q0, q1, p1)
	if o1*o2 < 0 && o3*o4 < 0 {
		return true
	}
	return (o1 == 0 && between(p0, p1, q0)) || (o2 == 0 && between(p0, p1, q1)) ||
		(o3 == 0 && between(q0, q1, p0)) || (o4 == 0 && between(q0, q1, p1))
}

// between reports whether r, collinear with p and q, lies on the segment pq.
func between(p, q, r planePoint) bool {
	return inRange(p.a, q.a, r.a) && inRange(p.b, q.b, r.b)
}

func inRange(x, y, v proofarith.Dyadic) bool {
	if proofarith.DyCmp(x, y) > 0 {
		x, y = y, x
	}
	return proofarith.DyCmp(x, v) <= 0 && proofarith.DyCmp(v, y) <= 0
}

// shoelace is twice the loop's signed area.
func shoelace(pts []planePoint) proofarith.Dyadic {
	var acc proofarith.DyAcc
	for k, p := range pts {
		q := pts[(k+1)%len(pts)]
		acc.AddProduct(p.a, q.b)
		acc.AddProduct(proofarith.DyNeg(q.a), p.b)
	}
	return acc.Dyadic()
}

// findParents sets each loop's parent: among the loops whose box holds its
// box, the one of smallest absolute area whose winding number at its first
// point is nonzero. The loops are disjoint and simple, so the first point
// stands for the whole loop.
func findParents(budget *workBudget, kept []planeLoop) error {
	order := make([]int, len(kept))
	for i := range order {
		order[i] = i
	}
	slices.SortStableFunc(order, func(x, y int) int {
		return proofarith.DyCmp(proofarith.DyAbs(kept[x].twiceArea), proofarith.DyAbs(kept[y].twiceArea))
	})
	for r, i := range order {
		for _, j := range order[r+1:] {
			if !boxHolds(kept[j].box, kept[i].box) {
				continue
			}
			w, err := winding(budget, kept[j].pts, kept[i].pts[0])
			if err != nil {
				return err
			}
			if w != 0 {
				kept[i].parent = j
				break
			}
		}
	}
	return nil
}

func boxHolds(outer, inner [4]float64) bool {
	return outer[0] <= inner[0] && inner[1] <= outer[1] && outer[2] <= inner[2] && inner[3] <= outer[3]
}

// winding is the winding number of the loop about x, which lies on no
// segment of it: an upward crossing with x on its left counts +1 and a
// downward crossing with x on its right −1.
func winding(budget *workBudget, pts []planePoint, x planePoint) (int, error) {
	w := 0
	for k, p := range pts {
		if err := budget.step(); err != nil {
			return 0, err
		}
		q := pts[(k+1)%len(pts)]
		if proofarith.DyCmp(p.b, x.b) <= 0 {
			if proofarith.DyCmp(q.b, x.b) > 0 && orient(p, q, x) > 0 {
				w++
			}
		} else if proofarith.DyCmp(q.b, x.b) <= 0 && orient(p, q, x) < 0 {
			w--
		}
	}
	return w, nil
}

// depth is the number of ancestors of kept loop i.
func depth(kept []planeLoop, i int) int {
	if kept[i].depth >= 0 {
		return kept[i].depth
	}
	d := 0
	if p := kept[i].parent; p >= 0 {
		d = depth(kept, p) + 1
	}
	kept[i].depth = d
	return d
}
