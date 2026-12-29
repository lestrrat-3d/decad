package pointquery

import (
	"cmp"
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// This file proves a point outside a body by a free path (agent-docs/point-containment-design.md §2, "Free path"):
// a chain of overlapping balls, each clear of the held boundary by more than the boundary bound B, from the point to
// beyond the held mesh's box widened by B. Neither the held boundary nor the true one meets the chain, so both
// solids give the point the membership they give the chain's far end, which lies outside both. A point location proves
// a point inside the same way, by a chain to a ball larger than the volume the two solids can differ by.

const (
	// maxEscapeSteps is the most balls one direction's chain takes.
	maxEscapeSteps = 64
	// maxEscapeScans is the most exact mesh distances one query spends on chains.
	maxEscapeScans = 128
	// maxPreparedEscapeScans is maxEscapeScans for a point location, whose callers ask many points of one mesh.
	maxPreparedEscapeScans = 64
	// maxOffWallScans is the scans of the second try off a wall. It is half of the first try's, so a point left open
	// costs about twice as much at most.
	maxOffWallScans = maxPreparedEscapeScans / 2
	// escapeShrink abandons a direction whose ball shrinks below this fraction of the first one: the chain then
	// runs into the boundary, and its balls would only shrink further.
	escapeShrink = 1.0 / 8
)

// clearRadius is a lower bound on L − B, L the distance whose square is distanceSquared and B the boundary bound.
// Both roundings point downward.
func clearRadius(distanceSquared *big.Rat, boundaryBound float64) float64 {
	return proof.NextDown(proofbound.RatSqrtDown(distanceSquared) - boundaryBound)
}

// escapeWalk is one point's search for a free path. The walk reads at most scans clear radii.
type escapeWalk struct {
	// lo and hi are the held mesh's box widened by the boundary bound B, rounded outward.
	lo, hi r3.Vec
	scans  int
	// radius is the clear radius at a point and the index of a triangle nearest to it, or a negative index. It may be
	// rounded either way: connected then has to check the path with radii that are lower bounds.
	radius func(context.Context, r3.Vec) (float64, int, error)
}

// pathBall is one ball of a path.
type pathBall struct {
	center r3.Vec
	radius float64
}

// newEscapeWalk starts a walk over a held mesh inside the box [lo, hi].
func newEscapeWalk(lo, hi r3.Vec, bound float64, scans int,
	radius func(context.Context, r3.Vec) (float64, int, error)) *escapeWalk {
	down := func(x float64) float64 { return proof.NextDown(x - bound) }
	up := func(x float64) float64 { return proof.NextUp(x + bound) }
	return &escapeWalk{scans: scans, radius: radius,
		lo: r3.NewVec(down(lo.X), down(lo.Y), down(lo.Z)), hi: r3.NewVec(up(hi.X), up(hi.Y), up(hi.Z))}
}

// beyond reports whether q lies strictly outside the widened box on some axis.
func (w *escapeWalk) beyond(q r3.Vec) bool {
	return q.X < w.lo.X || q.X > w.hi.X || q.Y < w.lo.Y || q.Y > w.hi.Y || q.Z < w.lo.Z || q.Z > w.hi.Z
}

// step is the ball the walk reaches from the ball q along the unit direction d, just inside q's edge, and the index of a
// triangle nearest to it. It spends one scan. It reports false where the center or the radius is not finite, which
// roughNearest's answer can be: such a ball belongs to no path.
func (w *escapeWalk) step(ctx context.Context, q pathBall, d r3.Vec) (pathBall, int, bool, error) {
	w.scans--
	next := q.center.Add(d.Scale(q.radius * (1 - 0x1p-10)))
	if !proofbound.FiniteVec(next) {
		return pathBall{}, -1, false, nil
	}
	r, near, err := w.radius(ctx, next)
	return pathBall{next, r}, near, err == nil && !proofbound.IsNonFinite(r), err
}

// outside looks for a path along one of dirs from p, whose clear radius is r0, to beyond the widened box. It returns
// the balls after the one at p. They prove p outside the held solid and the true one once connected holds for them.
func (w *escapeWalk) outside(ctx context.Context, p r3.Vec, r0 float64, dirs []r3.Vec) ([]pathBall, bool, error) {
	if !(r0 > 0) {
		return nil, false, nil
	}
	var path []pathBall
	for _, d := range dirs {
		path = path[:0]
		q := pathBall{p, r0}
		for range maxEscapeSteps {
			if w.beyond(q.center) {
				return path, true, nil
			}
			if w.scans <= 0 {
				return nil, false, nil
			}
			next, _, ok, err := w.step(ctx, q, d)
			if err != nil {
				return nil, false, err
			}
			if !ok || !(next.radius > r0*escapeShrink) {
				break
			}
			path = append(path, next)
			q = next
		}
	}
	return nil, false, nil
}

// connected reports whether every ball of path has a positive radius and overlaps the one before it, the first one the
// ball of radius r0 at p. The radii must be lower bounds of the clear radii.
func connected(p r3.Vec, r0 float64, path []pathBall) bool {
	at := pathBall{p, r0}
	for _, b := range path {
		if !at.meets(b) {
			return false
		}
		at = b
	}
	return true
}

// meets reports whether next is a finite ball with a positive radius that overlaps b.
func (b pathBall) meets(next pathBall) bool {
	return next.radius > 0 && !proofbound.IsNonFinite(next.radius) && proofbound.FiniteVec(next.center) &&
		ballsOverlap(b.center, b.radius, next.center, next.radius)
}

// ballsOverlap reports whether |b − a| < ra + rb for positive radii. Rounded numbers answer only where the balls overlap
// by more than their rounding: the squares carry less than 2⁻⁴⁹ of relative error, and reach of at least 2⁻⁹⁰⁰ exceeds
// any underflow by far.
func ballsOverlap(a r3.Vec, ra float64, b r3.Vec, rb float64) bool {
	d, reach := b.Sub(a), ra+rb
	if r2 := reach * reach; r2 >= 0x1p-900 && r2 <= math.MaxFloat64 && d.Dot(d) < r2*(1-0x1p-48) {
		return true
	}
	return ballsOverlapExact(a, ra, b, rb)
}

func ballsOverlapExact(a r3.Vec, ra float64, b r3.Vec, rb float64) bool {
	gap := subtract(exactVec(b), exactVec(a))
	reach := new(big.Rat).Add(proof.FloatRat(ra), proof.FloatRat(rb))
	return dot(gap, gap).Cmp(new(big.Rat).Mul(reach, reach)) < 0
}

// escapeExactly walks with exact distances to the held mesh. distanceSquared is p's exact squared distance to it.
func (m *PreparedMesh) escapeExactly(ctx context.Context, p r3.Vec, boundaryBound float64, distanceSquared *big.Rat) (bool, error) {
	verts := m.verts
	if len(verts) == 0 {
		return false, nil
	}
	lo, hi := verts[0], verts[0]
	for _, v := range verts[1:] {
		lo = r3.NewVec(math.Min(lo.X, v.X), math.Min(lo.Y, v.Y), math.Min(lo.Z, v.Z))
		hi = r3.NewVec(math.Max(hi.X, v.X), math.Max(hi.Y, v.Y), math.Max(hi.Z, v.Z))
	}
	w := newEscapeWalk(lo, hi, boundaryBound, maxEscapeScans, func(ctx context.Context, q r3.Vec) (float64, int, error) {
		ds, err := m.distanceSquared(ctx, q)
		if err != nil {
			return 0, -1, err
		}
		return clearRadius(ds, boundaryBound), -1, nil
	})
	r0 := clearRadius(distanceSquared, boundaryBound)
	path, found, err := w.outside(ctx, p, r0, escapeDirections(p, verts, m.tris))
	return found && connected(p, r0, path), err
}

// preparedWalk is a walk of a point location over a mesh with a clean distance index. It looks for a path with
// floating-point distances, so a point it leaves undecided costs almost no exact arithmetic, and proves only the path it
// found.
type preparedWalk struct {
	*escapeWalk
	mesh  *PreparedMesh
	index *distanceIndex
	bound float64
}

// walk starts a preparedWalk, or returns nil for a mesh without a clean index, where every distance would read every
// triangle.
func (m *PreparedMesh) walk(ctx context.Context, boundaryBound float64) (*preparedWalk, error) {
	index, err := m.cleanDistanceIndex(ctx)
	if err != nil || index == nil {
		return nil, err
	}
	root := &index.nodes[0]
	return &preparedWalk{mesh: m, index: index, bound: boundaryBound, escapeWalk: newEscapeWalk(
		r3.NewVec(root.lo[0], root.lo[1], root.lo[2]), r3.NewVec(root.hi[0], root.hi[1], root.hi[2]),
		boundaryBound, maxPreparedEscapeScans, func(ctx context.Context, q r3.Vec) (float64, int, error) {
			d, near, err := index.roughNearest(ctx, q, m.verts, m.tris)
			return d - boundaryBound, near, err
		})}, nil
}

// proves replaces the radii of path by lower bounds of the clear radii and reports whether the balls are connected to
// the one of radius r0 at p and the last radius is enough. It measures the path with proven floating-point bounds
// first, and exactly where those do not reach.
func (w *preparedWalk) proves(ctx context.Context, p r3.Vec, r0 float64, path []pathBall, enough func(float64) bool) (bool, error) {
	exact := func(ctx context.Context, q r3.Vec) (float64, error) {
		ds, err := w.index.distanceSquared(ctx, q, w.mesh.tris)
		if err != nil {
			return 0, err
		}
		return clearRadius(ds, w.bound), nil
	}
	rounded := func(ctx context.Context, q r3.Vec) (float64, error) {
		d, err := w.index.distanceLower(ctx, q, w.mesh.verts, w.mesh.tris)
		return proof.NextDown(d - w.bound), err
	}
	for _, radius := range []func(context.Context, r3.Vec) (float64, error){rounded, exact} {
		ok, err := measured(ctx, p, r0, path, radius)
		if err != nil || ok && enough(path[len(path)-1].radius) {
			return ok && err == nil, err
		}
	}
	return false, nil
}

// anyRadius is enough for a path that ends outside.
func anyRadius(float64) bool { return true }

// measured gives the balls of path the radii radius returns and reports whether they are connected to the one of radius
// r0 at p. It stops at the first ball that is not.
func measured(ctx context.Context, p r3.Vec, r0 float64, path []pathBall,
	radius func(context.Context, r3.Vec) (float64, error)) (bool, error) {
	at := pathBall{p, r0}
	for i := range path {
		if !proofbound.FiniteVec(path[i].center) {
			return false, nil
		}
		r, err := radius(ctx, path[i].center)
		if err != nil {
			return false, err
		}
		path[i].radius = r
		if !at.meets(path[i]) {
			return false, nil
		}
		at = path[i]
	}
	return len(path) > 0, nil
}

// escapeOutside reports whether a free path proves p outside the held solid and the true one. distanceSquared is p's
// exact squared distance to the held mesh.
func (m *PreparedMesh) escapeOutside(ctx context.Context, p r3.Vec, boundaryBound float64,
	distanceSquared *big.Rat, axes [3]r3.Vec) (bool, error) {
	r0 := clearRadius(distanceSquared, boundaryBound)
	w, err := m.walk(ctx, boundaryBound)
	if err != nil || w == nil || !(r0 > 0) {
		return false, err
	}
	_, first, err := w.radius(ctx, p)
	if err != nil || first < 0 {
		return false, err
	}
	path, found, err := w.outside(ctx, p, r0, w.ordered(p, r0, axes, m.verts, m.tris[first]))
	if err != nil {
		return false, err
	}
	if found {
		if len(path) == 0 { // p lies beyond the box itself
			return true, nil
		}
		if ok, err := w.proves(ctx, p, r0, path, anyRadius); ok || err != nil {
			return ok, err
		}
	}
	return w.outsideOffWall(ctx, p, r0, first, axes)
}

// outsideOffWall is the second try for a point whose straight paths all stop. Near the wall of a long hole or groove the
// balls stay as small as the first one and a straight path runs out of steps. This walk first steps away from the
// nearest triangle, first, while each ball is at least 1.1 times the last, and then looks for a straight path from the
// larger ball it reaches. It has its own maxOffWallScans distances, and proves the whole path as any other.
func (w *preparedWalk) outsideOffWall(ctx context.Context, p r3.Vec, r0 float64, first int,
	axes [3]r3.Vec) (bool, error) {
	verts, tris := w.mesh.verts, w.mesh.tris
	w.scans = maxOffWallScans
	q, nearest := pathBall{p, r0}, first
	var path []pathBall
	for w.scans > 0 && !w.beyond(q.center) {
		next, near, ok, err := w.step(ctx, q, awayFrom(q.center, verts, tris[nearest]))
		if err != nil {
			return false, err
		}
		if !ok || near < 0 || !(next.radius > 1.1*q.radius) {
			break
		}
		path = append(path, next)
		q, nearest = next, near
	}
	if len(path) == 0 { // the ball at p does not grow, so there is no other place to start from
		return false, nil
	}
	if !w.beyond(q.center) {
		rest, found, err := w.outside(ctx, q.center, q.radius, w.ordered(q.center, q.radius, axes, verts, tris[nearest]))
		if err != nil || !found {
			return false, err
		}
		path = append(path, rest...)
	}
	return w.proves(ctx, p, r0, path, anyRadius)
}

// reachesDeep reports whether a free path leads from p, which the held mesh puts inside, to a ball whose volume alone
// exceeds symDiffBound. Both solids give p the membership they give that whole ball, so they cannot differ on it.
func (m *PreparedMesh) reachesDeep(ctx context.Context, p r3.Vec, boundaryBound, symDiffBound float64,
	distanceSquared *big.Rat, axes [3]r3.Vec) (bool, error) {
	r0 := clearRadius(distanceSquared, boundaryBound)
	w, err := m.walk(ctx, boundaryBound)
	if err != nil || w == nil || !(r0 > 0) {
		return false, err
	}
	path, err := w.deep(ctx, p, r0, symDiffBound, axes)
	if err != nil || len(path) == 0 {
		return false, err
	}
	return w.proves(ctx, p, r0, path, func(r float64) bool {
		// The last ball's volume 4πR³/3 exceeds 4R³.
		ball := proof.FloatRat(r)
		volume := new(big.Rat).Mul(new(big.Rat).Mul(ball, ball), ball)
		return volume.Mul(volume, big.NewRat(4, 1)).Cmp(proof.FloatRat(symDiffBound)) > 0
	})
}

// deep looks for the path of reachesDeep and returns its balls after the one at p, or none. The path runs along the
// directions of ordered and turns away from the nearest triangle wherever that makes the ball grow. It drops a
// direction once the ball falls below 9/10 of the first.
func (w *preparedWalk) deep(ctx context.Context, p r3.Vec, r0, symDiffBound float64, axes [3]r3.Vec) ([]pathBall, error) {
	verts, tris := w.mesh.verts, w.mesh.tris
	_, first, err := w.radius(ctx, p)
	if err != nil || first < 0 {
		return nil, err
	}
	var path []pathBall
	for _, along := range w.ordered(p, r0, axes, verts, tris[first]) {
		path = path[:0]
		q, nearest := pathBall{p, r0}, first
		for turn := true; ; {
			d := along
			if turn {
				d = awayFrom(q.center, verts, tris[nearest])
			}
			if w.scans <= 0 {
				return nil, nil
			}
			next, near, ok, err := w.step(ctx, q, d)
			if err != nil {
				return nil, err
			}
			if turn && !(ok && next.radius > 1.1*q.radius) {
				turn = false
				continue
			}
			if !ok || near < 0 || !(next.radius > 0.9*r0) {
				break
			}
			path = append(path, next)
			// The margin keeps the exact radius, a little below this one, large enough.
			if r := next.radius; 4*r*r*r > symDiffBound*(1+0x1p-30) {
				return path, nil
			}
			q, nearest, turn = next, near, true
		}
	}
	return nil, nil
}

// roughNearest is nearest in floating point: about the distance from p to the triangles and the index of one about that
// near, or a negative index if no distance is a number. It steers a walk and proves nothing.
func (d *distanceIndex) roughNearest(ctx context.Context, p r3.Vec, verts []r3.Vec, tris [][3]int) (float64, int, error) {
	best, closest, upper := math.Inf(1), -1, math.Inf(1)
	err := d.visit(ctx, p, &upper, func(i int32) error {
		t := tris[i]
		if at := meshbool.PointTriDistance(p, [3]r3.Vec{verts[t[0]], verts[t[1]], verts[t[2]]}); at < best {
			best, closest, upper = at, int(i), at*at
		}
		return nil
	})
	return best, closest, err
}

// distanceLower is a proven lower bound on the distance from p to the triangles, in floating point: the least
// triangleDistanceLower. A triangle visit skips lies at least as far away as the square root of upper, which is no less
// than the bound found so far.
func (d *distanceIndex) distanceLower(ctx context.Context, p r3.Vec, verts []r3.Vec, tris [][3]int) (float64, error) {
	least, upper := math.Inf(1), math.Inf(1)
	err := d.visit(ctx, p, &upper, func(i int32) error {
		t := tris[i]
		if at := triangleDistanceLower(p, &[3]r3.Vec{verts[t[0]], verts[t[1]], verts[t[2]]}); at < least {
			least, upper = at, proof.NextUp(at*at)
		}
		return nil
	})
	return least, err
}

// triangleDistanceLower is a proven lower bound on the distance from p to the closed triangle t, or zero where rounded
// numbers prove none. For any vector n, no point q of t has n·(q − p) below the least n·(v − p) of the corners v, so
// that least value over |n| is a lower bound. n runs from p to about the nearest point of t, which makes the bound
// nearly the distance; a wrong n only lowers it. With u = 2⁻⁵³ and m the float sum of |n_i·(v_i − p_i)|, each float
// product sum, fused or not, is within 5u·m of the exact one, and 2⁻¹⁰⁰⁰ covers any underflow. The factor 1 − 2⁻⁴⁸
// covers the roundings of the subtraction, of n·n, its root and the quotient, under 6u together, as n·n is at least
// 2⁻⁹⁰⁰ and finite and the quotient at least 2⁻¹⁰⁰⁰ (supportDistance).
func triangleDistanceLower(p r3.Vec, t *[3]r3.Vec) float64 {
	n := nearestOnTriangle(p, t).Sub(p)
	n2 := n.Dot(n)
	if !(n2 >= 0x1p-900 && n2 <= math.MaxFloat64) {
		return 0
	}
	least := math.Inf(1)
	for _, v := range t {
		w := v.Sub(p)
		m := math.Abs(n.X*w.X) + math.Abs(n.Y*w.Y) + math.Abs(n.Z*w.Z)
		along := n.Dot(w) - (m*0x1p-48 + 0x1p-1000)
		if !(along >= 0x1p-900) {
			return 0
		}
		least = min(least, along)
	}
	return supportDistance(least, n2)
}

// supportDistance is least/√n2 rounded down, or zero where that is not at least 2⁻¹⁰⁰⁰ and finite: a quotient near the
// smallest numbers rounds by more than the factor covers.
func supportDistance(least, n2 float64) float64 {
	d := least / math.Sqrt(n2)
	if !(d >= 0x1p-1000 && d <= math.MaxFloat64) {
		return 0
	}
	return d * (1 - 0x1p-48)
}

// awayFrom is the unit normal of triangle t on q's side, or zero for a triangle that has none.
func awayFrom(q r3.Vec, verts []r3.Vec, t [3]int) r3.Vec {
	a := verts[t[0]]
	n, _ := verts[t[1]].Sub(a).Cross(verts[t[2]].Sub(a)).Normalize()
	if q.Sub(a).Dot(n) < 0 {
		return n.Scale(-1)
	}
	return n
}

// ordered lists the directions of a walk with few distances: straight away from the triangle nearest p, both ways along
// axes, the body's own, and along each edge of that triangle. The likeliest way out comes first: a direction that
// leaves the box within two or three balls of radius r, then the one away from the triangle, then its second longest
// edge, which runs along a bore's wall where the longest is a diagonal, then the other directions in the triangle's plane, which keep their distance from it, then
// the rest. Within each kind the nearest side of the box comes first. A direction close to an earlier one is left out
// to spend the few distances on different ones; this is a heuristic, since a narrow opening can tell the two apart.
func (w *escapeWalk) ordered(p r3.Vec, r float64, axes [3]r3.Vec, verts []r3.Vec, nearest [3]int) []r3.Vec {
	a, b, c := verts[nearest[0]], verts[nearest[1]], verts[nearest[2]]
	edges := []r3.Vec{b.Sub(a), c.Sub(b), a.Sub(c)}
	slices.SortStableFunc(edges, func(x, y r3.Vec) int { return cmp.Compare(y.Len(), x.Len()) })
	normal, flat := b.Sub(a).Cross(c.Sub(a)).Normalize()
	type way struct {
		dir  r3.Vec
		kind int
		exit float64
	}
	var ways []way
	add := func(d r3.Vec, kind int) {
		exit := w.exit(p, d)
		if exit < 2.5*r {
			kind = 0
		}
		ways = append(ways, way{d, kind, exit})
	}
	if flat {
		add(awayFrom(p, verts, nearest), 1)
	}
	for i, e := range edges {
		if d, ok := e.Normalize(); ok {
			kind := 3
			if i == 1 {
				kind = 2
			}
			add(d, kind)
			add(d.Scale(-1), kind)
		}
	}
	for _, d := range axes {
		kind := 4
		if flat && math.Abs(d.Dot(normal)) < 0.05 {
			kind = 3
		}
		add(d, kind)
		add(d.Scale(-1), kind)
	}
	slices.SortStableFunc(ways, func(x, y way) int {
		return cmp.Or(cmp.Compare(x.kind, y.kind), cmp.Compare(x.exit, y.exit))
	})
	dirs := make([]r3.Vec, 0, len(ways))
	for _, x := range ways {
		if !slices.ContainsFunc(dirs, func(d r3.Vec) bool { return d.Dot(x.dir) > 0.95 }) {
			dirs = append(dirs, x.dir)
		}
	}
	return dirs
}

// exit is about how far p travels along the unit direction d to leave the widened box. It orders the directions only.
func (w *escapeWalk) exit(p, d r3.Vec) float64 {
	far := math.Inf(1)
	for _, c := range [3][4]float64{{p.X, d.X, w.lo.X, w.hi.X}, {p.Y, d.Y, w.lo.Y, w.hi.Y}, {p.Z, d.Z, w.lo.Z, w.hi.Z}} {
		if c[1] > 0 {
			far = min(far, (c[3]-c[0])/c[1])
		} else if c[1] < 0 {
			far = min(far, (c[2]-c[0])/c[1])
		}
	}
	return far
}

// escapeDirections are the unit directions a free path tries from p: the six axis directions, and both ways along
// each edge of the held triangle nearest p, which follows a bore's or a slot's wall out of it. The choice only
// steers the search; every chain is checked exactly.
func escapeDirections(p r3.Vec, verts []r3.Vec, tris [][3]int) []r3.Vec {
	nearest, best := -1, math.Inf(1)
	for i, t := range tris {
		if lb := boxDistanceSquaredLower(p, verts[t[0]], verts[t[1]], verts[t[2]]); lb < best {
			nearest, best = i, lb
		}
	}
	return directionsBeside(verts, tris, nearest)
}

// directionsBeside are both ways along each edge of the triangle nearest, if there is one, and the six axis directions.
func directionsBeside(verts []r3.Vec, tris [][3]int, nearest int) []r3.Vec {
	var dirs []r3.Vec
	if nearest >= 0 {
		t := tris[nearest]
		for k := range 3 {
			if d, ok := verts[t[(k+1)%3]].Sub(verts[t[k]]).Normalize(); ok {
				dirs = append(dirs, d, d.Scale(-1))
			}
		}
	}
	return append(dirs, []r3.Vec{{X: 1}, {X: -1}, {Y: 1}, {Y: -1}, {Z: 1}, {Z: -1}}...)
}
