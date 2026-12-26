// Package polytri triangulates a planar polygon with holes by ear clipping
// (agent-docs/format-io-design.md). It takes plain two-dimensional data.
package polytri

import (
	"context"
	"errors"
	"fmt"
	"math"
	"slices"
	"sort"

	"github.com/lestrrat-3d/decad/internal/ctxpoll"
	"github.com/lestrrat-3d/decad/internal/proof"
)

// ErrDegenerate marks a polygon that cannot be triangulated: fewer than three
// points, no area, a hole that touches or crosses the outline, or a boundary
// that crosses itself. Not every such polygon is found: see Triangulate.
var ErrDegenerate = errors.New("polytri: degenerate polygon")

// Point is a position in the plane.
type Point [2]float64

// Triangulate cuts the polygon whose outer boundary is outer, counter-clockwise,
// and whose holes are clockwise rings, into triangles. It returns the triangles
// as index triples into the points: those of outer first, then each hole's in
// order, the same order Points returns. Every triangle is counter-clockwise by the
// float turn, which can round a nearly flat one the wrong way. The rings do not
// repeat their first point.
//
// Each hole is joined at the last place in the ring of the outline point its ray
// finds, or at a place of a point that blocks the way there. A face refused so is
// joined again with each hole at a place whose inside angle holds it, and cut
// with exact signs, so every triangle of that answer is counter-clockwise on the
// given points. That is done only where the rings are exactly well formed and
// the joined ring is no longer than the second cutting takes. Where some hole's
// place does not hold it, this second way is tried first, and an answer of it that
// drops its last triangle waits until the first way has given none. A face refused both
// ways keeps the error of the first, unless the context ends.
//
// An answer whose triangles cover over 1e-6 more than the outline's area less
// the holes' is refused. Before that, rings that are exactly well formed are cut
// once more with exact signs, within limits on size and work, and that answer is
// given when it covers no more than the limit allows. The joining and both
// cuttings look at ctx and return its error unchanged; the sorting of the holes
// is not interrupted. A face of very many holes can take impractically long, and
// then ends only when the caller cancels ctx. This is not a complete test for a
// boundary that crosses or touches itself: it finds only one that leaves a
// clockwise last triangle above that limit. A contour that goes round twice,
// among others, is still accepted.
func Triangulate(ctx context.Context, outer []Point, holes [][]Point) (points []Point, tris [][3]int, err error) {
	return TriangulateCounted(ctx, ctxpoll.New(ctx, ctxpoll.Stride), outer, holes)
}

// TriangulateCounted is Triangulate counting its work in poll, so that a caller
// cutting many faces counts them all toward the same looks at ctx. poll MUST
// count down to looks at ctx. A unit is one point of a ring taken in, one place
// of a join (the ring so far and the hole it takes in), or one unit of the first
// cutting (an ear tip looked at, or a place read for it). A look comes at the
// first batch that completes a stride: one ring, one join, or one blocker scan
// with the tips passed before it. The lengths of all the rings are checked before any is counted.
func TriangulateCounted(ctx context.Context, poll *ctxpoll.Counter, outer []Point,
	holes [][]Point) (points []Point, tris [][3]int, err error) {
	for _, ring := range append([][]Point{outer}, holes...) {
		if len(ring) < 3 {
			return nil, nil, fmt.Errorf("%w: a ring of %d points", ErrDegenerate, len(ring))
		}
	}
	points = append(points, outer...)
	ring := make([]int, len(outer))
	for i := range ring {
		ring[i] = i
	}
	if err := poll.Add(len(outer)); err != nil {
		return nil, nil, err
	}
	if signedArea(points, ring) <= 0 {
		return nil, nil, fmt.Errorf("%w: the outer boundary has no counter-clockwise area", ErrDegenerate)
	}
	// Bridge the holes in, the one with the rightmost point first, so each
	// bridge sees the outline built so far.
	var pending []holeRing
	for _, h := range holes {
		first := len(points)
		points = append(points, h...)
		indices := make([]int, len(h))
		for i := range indices {
			indices[i] = first + i
		}
		if err := poll.Add(len(h)); err != nil {
			return nil, nil, err
		}
		if signedArea(points, indices) >= 0 {
			return nil, nil, fmt.Errorf("%w: a hole is not clockwise", ErrDegenerate)
		}
		right := 0
		for i, idx := range indices {
			if points[idx][0] > points[indices[right]][0] {
				right = i
			}
		}
		pending = append(pending, holeRing{indices, right})
	}
	sort.SliceStable(pending, func(a, b int) bool {
		return points[pending[a].indices[pending[a].right]][0] > points[pending[b].indices[pending[b].right]][0]
	})
	outline := ring
	away := false // some hole is joined at a place that faces away from it
	for _, h := range pending {
		// The join reads and copies the ring and the hole it takes in.
		if err := poll.Add(len(ring) + len(h.indices)); err != nil {
			return nil, nil, err
		}
		if ring, err = bridge(points, ring, h.indices, h.right, false); err != nil {
			ring = nil
			break
		}
		away = away || joinedAway(points, ring, h)
	}
	var facing [][3]int // the second way's answer where it was tried first
	if away && err == nil {
		// Two bridges cross at that place, so the first cutting seldom gives an answer.
		var stop error
		if facing, stop = cutFacing(ctx, points, outline, ring, pending, outer, holes, formUnknown); stop != nil {
			return points, nil, stop
		}
		// An answer that dropped its last triangle covers slightly more than the face or
		// leaves a point out. It waits until the first cutting has given none.
		if len(facing) == len(ring)-2 {
			return points, facing, nil
		}
	}
	form := formUnknown
	refused := points // a refused join gives no points, a refused cutting gives them
	if err != nil {
		refused = nil
	} else {
		var work uint64
		var excess bool
		var stopped error
		tris, work, excess, stopped, err = clip(points, ring, poll)
		if stopped != nil {
			return nil, nil, stopped
		}
		if excess {
			var again [][3]int
			var stop error
			again, form, stop = retry(ctx, points, ring, outer, holes, work, maxRetryRing, maxRetryWork)
			if stop != nil {
				return points, nil, stop
			}
			if again != nil {
				return points, again, nil
			}
		}
		if err == nil {
			return points, tris, nil
		}
		if facing != nil {
			return points, facing, nil
		}
		if away {
			return refused, nil, err
		}
	}
	again, stop := cutFacing(ctx, points, outline, ring, pending, outer, holes, form)
	if stop != nil {
		return points, nil, stop
	}
	if again != nil {
		return points, again, nil
	}
	return refused, nil, err
}

// holeRing is one hole's places among the points, and which of them lies farthest right.
type holeRing struct {
	indices []int
	right   int
}

// joinedAway reports whether the hole just joined into ring stands at a place of
// its outline point whose inside angle does not hold the hole's rightmost point.
func joinedAway(points []Point, ring []int, h holeRing) bool {
	entry := h.indices[h.right]
	at := slices.Index(ring, entry) // the bridge runs from at-1 to the hole
	back := at + len(h.indices) + 1 // and ends at the second copy of that point
	prev, next := ring[(at+len(ring)-2)%len(ring)], ring[(back+1)%len(ring)]
	return !facesPoint(points, []int{prev, ring[at-1], next}, 1, points[entry])
}

// cutFacing cuts a face that is refused with its holes joined in the ring refused
// (nil where a hole could not be joined), joining each at a place that faces it
// and cutting with exact signs within maxRetryWork units. It does so only where
// the face has a hole, outer and holes are exactly well formed (form says what
// is known of that) and the joined ring has at most maxRetryRing places. Nil
// triangles with a nil error keep the refusal; the only error is the context's.
func cutFacing(ctx context.Context, points []Point, outline, refused []int, pending []holeRing,
	outer []Point, holes [][]Point, form ringForm) ([][3]int, error) {
	// A join adds the hole's points and two places.
	if len(holes) == 0 || form == formBroken || len(points)+2*len(holes) > maxRetryRing {
		return nil, nil
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	if form == formUnknown {
		for _, p := range points {
			if math.IsNaN(p[0]) || math.IsNaN(p[1]) || math.IsInf(p[0], 0) || math.IsInf(p[1], 0) {
				return nil, nil
			}
		}
		if ok, err := wellFormed(ctx, outer, holes); !ok || err != nil {
			return nil, err
		}
	}
	ring := outline
	for _, h := range pending {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		var err error
		if ring, err = bridge(points, ring, h.indices, h.right, true); err != nil {
			return nil, nil //nolint:nilerr // a hole that cannot be joined keeps the refusal
		}
	}
	if slices.Equal(ring, refused) {
		return nil, nil
	}
	return clipExact(points, ring, &meter{poll: ctx.Err, limit: maxRetryWork})
}

func signedArea(points []Point, ring []int) float64 {
	total := 0.0
	for i, a := range ring {
		b := ring[(i+1)%len(ring)]
		total += points[a][0]*points[b][1] - points[b][0]*points[a][1]
	}
	return total / 2
}

func cross(o, a, b Point) float64 {
	return (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
}

// bridge splices the hole into the outline at a visible outline point: the hole
// is entered at its rightmost point and walked once round, and the bridge runs
// both ways between the two points. An outline point that an earlier hole was
// joined at stands in the ring at more than one place: with facing the join is
// made at a place whose inside angle holds the hole point (facesPoint), else at
// the last place of the point, or at the place of a point that blocks the way.
func bridge(points []Point, ring, hole []int, right int, facing bool) ([]int, error) {
	hp := points[hole[right]]
	// Cast a ray to the right from the hole point and take the nearest crossing
	// outline edge, then the outline point of that edge that lies farther right.
	bestX, bestEdge := math.Inf(1), -1
	for i, a := range ring {
		b := ring[(i+1)%len(ring)]
		pa, pb := points[a], points[b]
		if (pa[1] > hp[1]) == (pb[1] > hp[1]) {
			continue
		}
		x := pa[0] + (hp[1]-pa[1])/(pb[1]-pa[1])*(pb[0]-pa[0])
		if x >= hp[0] && x < bestX {
			bestX, bestEdge = x, i
		}
	}
	if bestEdge < 0 {
		return nil, fmt.Errorf("%w: a hole lies outside the outline", ErrDegenerate)
	}
	a, b := ring[bestEdge], ring[(bestEdge+1)%len(ring)]
	candidate := a
	if points[b][0] > points[a][0] {
		candidate = b
	}
	cx := Point{bestX, hp[1]}
	var bestPos int
	if facing {
		bestPos = facingPlace(points, ring, candidate, hp, cx)
	} else {
		bestPos = lastPlace(points, ring, candidate, hp, cx)
	}
	out := make([]int, 0, len(ring)+len(hole)+2)
	out = append(out, ring[:bestPos+1]...)
	for k := range hole {
		out = append(out, hole[(right+k)%len(hole)])
	}
	out = append(out, hole[right], ring[bestPos])
	out = append(out, ring[bestPos+1:]...)
	return out, nil
}

// lastPlace takes the candidate's last place, or the place of the outline point
// that blocks the way to it at the smallest angle with the ray.
func lastPlace(points []Point, ring []int, candidate int, hp, cx Point) int {
	// Any outline point inside the triangle (hole point, crossing, candidate)
	// would block the bridge: take the one that makes the smallest angle.
	bestPos := -1
	for i, idx := range ring {
		if idx == candidate {
			bestPos = i
		}
	}
	bestTan := math.Inf(1)
	for i, idx := range ring {
		p := points[idx]
		if p[0] < hp[0] || idx == candidate {
			continue
		}
		if inTriangle(hp, cx, points[candidate], p) {
			tan := math.Abs(p[1]-hp[1]) / (p[0] - hp[0] + 1e-300)
			if tan < bestTan {
				bestTan, bestPos = tan, i
			}
		}
	}
	return bestPos
}

// facingPlace takes a place that faces the hole point: the candidate's, or that
// of the outline point that blocks the way to it.
func facingPlace(points []Point, ring []int, candidate int, hp, cx Point) int {
	// Any outline point inside the triangle (hole point, crossing, candidate)
	// would block the bridge: take the one that makes the smallest angle with
	// the ray, the nearest of those that make the same. The candidate takes part
	// with its own angle and distance: where the crossing is an outline point on
	// the ray, the triangle is flat, and a point beyond the candidate is in it
	// but blocks nothing. Angles whose slope overflows to infinity are not told
	// apart, so none of them displaces another.
	rank := func(p Point) (tan, run float64) {
		run = p[0] - hp[0]
		return math.Abs(p[1]-hp[1]) / (run + 1e-300), run
	}
	// Where no place of the candidate faces the hole point, the last one stands:
	// the outline is broken there, and clip decides.
	bestPos, bestTan, bestRun := -1, math.Inf(1), math.Inf(1)
	for i, idx := range ring {
		if idx != candidate {
			continue
		}
		if facesPoint(points, ring, i, hp) {
			bestPos = i
			bestTan, bestRun = rank(points[candidate])
			break
		}
		bestPos = i
	}
	for i, idx := range ring {
		p := points[idx]
		if p[0] < hp[0] || idx == candidate {
			continue
		}
		if !inTriangle(hp, cx, points[candidate], p) || !facesPoint(points, ring, i, hp) {
			continue
		}
		if tan, run := rank(p); tan < bestTan || tan == bestTan && !math.IsInf(tan, 1) && run < bestRun {
			bestTan, bestRun, bestPos = tan, run, i
		}
	}
	return bestPos
}

// facesPoint reports whether p lies strictly inside the ring's angle at
// position i. The ring runs counter-clockwise, so its inside is to the left of
// each edge. Where the ring turns left (a positive cross product, an angle under
// 180 degrees) p must be left of both the edge into the place and the edge out of
// it. Otherwise (180 degrees or more) left of either is enough: on a straight
// place the two edges have the same left side. Two edges folded back onto each
// other (0 or 360 degrees) also take the second rule; joins made under these
// rules to an outline that does not touch itself make no such place.
//
// A p on an edge's line is not left of it. The cross products are float: each can
// round to zero, lose its sign by cancellation or overflow. A wrong sign of the
// turn also swaps the both-edges and either-edge rules, so the join can move to
// another place. clip is no proof that the ring is then sound: it refuses a ring
// it finds no ear in, but it drops a last triangle that runs clockwise.
func facesPoint(points []Point, ring []int, i int, p Point) bool {
	prev := points[ring[(i+len(ring)-1)%len(ring)]]
	at := points[ring[i]]
	next := points[ring[(i+1)%len(ring)]]
	leftIn, leftOut := cross(prev, at, p) > 0, cross(at, next, p) > 0
	if cross(prev, at, next) > 0 {
		return leftIn && leftOut
	}
	return leftIn || leftOut
}

func inTriangle(a, b, c, p Point) bool {
	d1, d2, d3 := cross(a, b, p), cross(b, c, p), cross(c, a, p)
	return d1 >= 0 && d2 >= 0 && d3 >= 0 || d1 <= 0 && d2 <= 0 && d3 <= 0
}

// clip cuts ears off the ring until a triangle is left. A ring point is an ear
// tip when it turns left and no other point of the ring lies inside its triangle.
// work counts its units, as the second cutting counts them. excess marks the
// refusal of an answer that covers too much. The units are added to poll too:
// after each blocker scan, those of the scan and of the right-turning tips passed
// since the one before. A pass over the ring that cuts an ear ends in a scan, and
// one that cuts none refuses the ring at once, so at most one ring of cross
// products lies between two Adds. Those passed before such a refusal are not
// added, and it can come without a look. stopped is poll's error, which ends the
// cutting.
func clip(points []Point, joined []int,
	poll *ctxpoll.Counter) (tris [][3]int, work uint64, excess bool, stopped, err error) {
	ring := newEarRing(points, joined, cross)
	var counted uint64 // units of work added to poll
	for len(ring.corners) > 3 {
		found := false
		for i := range ring.corners {
			if ring.turn(i) <= 0 {
				work++
				continue
			}
			at := ring.knownBlocker(i)
			if at < 0 {
				at = ring.block(i, ring.floatBlocker(i))
			}
			read := len(ring.corners)
			if at >= 0 {
				read = at + 1
			}
			work += uint64(read) + 1
			if stop := poll.Add(int(work - counted)); stop != nil {
				return nil, work, false, stop, nil
			}
			counted = work
			if at >= 0 {
				continue
			}
			tris = append(tris, ring.cut(i))
			found = true
			break
		}
		if !found {
			// A ring that is all collinear points, or crosses itself, has no ear.
			return nil, work, false, nil, fmt.Errorf("%w: the boundary has no ear to cut", ErrDegenerate)
		}
	}
	a, b, c := ring.corners[0].index, ring.corners[1].index, ring.corners[2].index
	if cross(points[a], points[b], points[c]) > 0 {
		tris = append(tris, [3]int{a, b, c})
	} else if overcovers(points, joined, [3]int{a, b, c}) {
		return nil, work, true, nil, fmt.Errorf("%w: the last three points run clockwise, so the triangles cover more than the boundary",
			ErrDegenerate)
	}
	return tris, work, false, nil, nil
}

// overcovers reports whether the triangles cut before last cover over 1e-6
// more than the ring encloses. Cutting an ear from a ring takes exactly that
// triangle's signed area off the ring's, so the excess is minus the area of
// last. With D twice that excess and S twice the ring's signed area (a bridge
// is walked once each way, so this is the outline's less the holes'), it is
// D * 1000000 > S in exact arithmetic. A ring with a coordinate that is not
// finite has no exact value and reports false.
func overcovers(points []Point, ring []int, last [3]int) bool {
	lift := func(i int) (x, y proof.Dyadic, ok bool) {
		x, okx := proof.DyOf(points[i][0])
		y, oky := proof.DyOf(points[i][1])
		return x, y, okx && oky
	}
	ax, ay, oka := lift(last[0])
	bx, by, okb := lift(last[1])
	cx, cy, okc := lift(last[2])
	if !oka || !okb || !okc {
		return false
	}
	// d is minus the cross product: positive where last runs clockwise.
	d := proof.DySubScalar(
		proof.DyMul(proof.DySubScalar(by, ay), proof.DySubScalar(cx, ax)),
		proof.DyMul(proof.DySubScalar(bx, ax), proof.DySubScalar(cy, ay)))
	if d.Sign() <= 0 {
		return false
	}
	var s proof.DyAcc
	for i, from := range ring {
		px, py, okp := lift(from)
		qx, qy, okq := lift(ring[(i+1)%len(ring)])
		if !okp || !okq {
			return false
		}
		s.AddProduct(px, qy)
		s.AddProduct(proof.DyNeg(qx), py)
	}
	return proof.DyCmp(proof.DyMul(d, proof.DyInt(1000000)), s.Dyadic()) > 0
}
