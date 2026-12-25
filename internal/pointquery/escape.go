package pointquery

import (
	"cmp"
	"context"
	"math"
	"math/big"
	"slices"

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
	maxPreparedEscapeScans = 32
	// escapeShrink abandons a direction whose ball shrinks below this fraction of the first one: the chain then
	// runs into the boundary, and its balls would only shrink further.
	escapeShrink = 1.0 / 8
)

// clearRadius is a lower bound on L − B, L the distance whose square is distanceSquared and B the boundary bound.
// Both roundings point downward.
func clearRadius(distanceSquared *big.Rat, boundaryBound float64) float64 {
	return proof.NextDown(proofbound.RatSqrtDown(distanceSquared) - boundaryBound)
}

// escapeWalk is one point's search for a free path. The walk reads exact squared distances to the held mesh through
// distanceSquared and at most scans of them.
type escapeWalk struct {
	// bound is the two-sided Hausdorff bound B between the held and the true boundaries.
	bound float64
	// lo and hi are the held mesh's box widened by B, rounded outward.
	lo, hi r3.Vec
	scans  int
	// distanceSquared is the exact squared distance from a point to the held mesh.
	distanceSquared func(context.Context, r3.Vec) (*big.Rat, error)
}

// newEscapeWalk starts a walk over a held mesh inside the box [lo, hi].
func newEscapeWalk(lo, hi r3.Vec, bound float64, scans int,
	distanceSquared func(context.Context, r3.Vec) (*big.Rat, error)) *escapeWalk {
	down := func(x float64) float64 { return proof.NextDown(x - bound) }
	up := func(x float64) float64 { return proof.NextUp(x + bound) }
	return &escapeWalk{bound: bound, scans: scans, distanceSquared: distanceSquared,
		lo: r3.NewVec(down(lo.X), down(lo.Y), down(lo.Z)), hi: r3.NewVec(up(hi.X), up(hi.Y), up(hi.Z))}
}

// beyond reports whether q lies strictly outside the widened box on some axis.
func (w *escapeWalk) beyond(q r3.Vec) bool {
	return q.X < w.lo.X || q.X > w.hi.X || q.Y < w.lo.Y || q.Y > w.hi.Y || q.Z < w.lo.Z || q.Z > w.hi.Z
}

// outside reports whether a free path along one of dirs proves p outside the held solid and the true one.
// distanceSquared is p's own exact squared distance to the held mesh.
func (w *escapeWalk) outside(ctx context.Context, p r3.Vec, distanceSquared *big.Rat, dirs []r3.Vec) (bool, error) {
	r0 := clearRadius(distanceSquared, w.bound)
	if !(r0 > 0) {
		return false, nil
	}
	for _, d := range dirs {
		q, r := p, r0
		for range maxEscapeSteps {
			if w.beyond(q) {
				return true, nil
			}
			if w.scans <= 0 {
				return false, nil
			}
			next := q.Add(d.Scale(r * (1 - 0x1p-10)))
			ds, err := w.distanceSquared(ctx, next)
			if err != nil {
				return false, err
			}
			w.scans--
			rn := clearRadius(ds, w.bound)
			if !(rn > r0*escapeShrink) {
				break
			}
			if !ballsOverlap(q, r, next, rn) {
				break
			}
			q, r = next, rn
		}
	}
	return false, nil
}

// ballsOverlap reports whether |b − a| < ra + rb, compared exactly.
func ballsOverlap(a r3.Vec, ra float64, b r3.Vec, rb float64) bool {
	gap := subtract(exactVec(b), exactVec(a))
	reach := new(big.Rat).Add(proof.FloatRat(ra), proof.FloatRat(rb))
	return dot(gap, gap).Cmp(new(big.Rat).Mul(reach, reach)) < 0
}

// escapeOutside walks over every triangle of the held mesh. distanceSquared is p's exact squared distance to it.
func escapeOutside(ctx context.Context, p r3.Vec, verts []r3.Vec, tris [][3]int, boundaryBound float64,
	distanceSquared *big.Rat) (bool, error) {
	if len(verts) == 0 {
		return false, nil
	}
	lo, hi := verts[0], verts[0]
	for _, v := range verts[1:] {
		lo = r3.NewVec(math.Min(lo.X, v.X), math.Min(lo.Y, v.Y), math.Min(lo.Z, v.Z))
		hi = r3.NewVec(math.Max(hi.X, v.X), math.Max(hi.Y, v.Y), math.Max(hi.Z, v.Z))
	}
	w := newEscapeWalk(lo, hi, boundaryBound, maxEscapeScans, func(ctx context.Context, q r3.Vec) (*big.Rat, error) {
		return MeshDistanceSquared(ctx, q, verts, tris)
	})
	return w.outside(ctx, p, distanceSquared, escapeDirections(p, verts, tris))
}

// escapeOutside walks through the distance index, whose root box holds the whole mesh. A mesh without a clean index
// gives no answer, because every distance would then read every triangle.
func (m *PreparedMesh) escapeOutside(ctx context.Context, p r3.Vec, boundaryBound float64,
	distanceSquared *big.Rat, axes [3]r3.Vec) (bool, error) {
	index, err := m.cleanDistanceIndex(ctx)
	if err != nil || index == nil {
		return false, err
	}
	r := clearRadius(distanceSquared, boundaryBound)
	if !(r > 0) {
		return false, nil
	}
	_, nearest, err := index.nearest(ctx, p, m.tris)
	if err != nil {
		return false, err
	}
	root := &index.nodes[0]
	w := newEscapeWalk(r3.NewVec(root.lo[0], root.lo[1], root.lo[2]), r3.NewVec(root.hi[0], root.hi[1], root.hi[2]),
		boundaryBound, maxPreparedEscapeScans, func(ctx context.Context, q r3.Vec) (*big.Rat, error) {
			return index.distanceSquared(ctx, q, m.tris)
		})
	return w.outside(ctx, p, distanceSquared, w.ordered(p, r, axes, m.verts, m.tris[nearest]))
}

// reachesDeep reports whether a free path leads from p, which the held mesh puts inside, to a ball whose volume alone
// exceeds symDiffBound. Both solids give p the membership they give that whole ball, so they cannot differ on it. The
// path runs along the directions of ordered and turns away from the nearest triangle wherever that makes the ball
// grow. It drops a direction once the ball falls below 9/10 of the first.
func (m *PreparedMesh) reachesDeep(ctx context.Context, p r3.Vec, boundaryBound, symDiffBound float64,
	distanceSquared *big.Rat, axes [3]r3.Vec) (bool, error) {
	index, err := m.cleanDistanceIndex(ctx)
	if err != nil || index == nil {
		return false, err
	}
	r0 := clearRadius(distanceSquared, boundaryBound)
	if !(r0 > 0) {
		return false, nil
	}
	_, first, err := index.nearest(ctx, p, m.tris)
	if err != nil {
		return false, err
	}
	root, needed := &index.nodes[0], proof.FloatRat(symDiffBound)
	w := newEscapeWalk(r3.NewVec(root.lo[0], root.lo[1], root.lo[2]), r3.NewVec(root.hi[0], root.hi[1], root.hi[2]),
		boundaryBound, maxPreparedEscapeScans, nil)
	for _, along := range w.ordered(p, r0, axes, m.verts, m.tris[first]) {
		q, r, nearest := p, r0, first
		for turn := true; ; {
			d := along
			if turn {
				d = awayFrom(q, m.verts, m.tris[nearest])
			}
			if w.scans <= 0 {
				return false, nil
			}
			w.scans--
			next := q.Add(d.Scale(r * (1 - 0x1p-10)))
			ds, near, err := index.nearest(ctx, next, m.tris)
			if err != nil {
				return false, err
			}
			rn := clearRadius(ds, boundaryBound)
			if turn && !(rn > 1.1*r) {
				turn = false
				continue
			}
			if !(rn > 0.9*r0) || !ballsOverlap(q, r, next, rn) {
				break
			}
			// The ball's volume 4πR³/3 exceeds 4R³.
			ball := proof.FloatRat(rn)
			volume := new(big.Rat).Mul(new(big.Rat).Mul(ball, ball), ball)
			if volume.Mul(volume, big.NewRat(4, 1)).Cmp(needed) > 0 {
				return true, nil
			}
			q, r, nearest, turn = next, rn, near, true
		}
	}
	return false, nil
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
// leaves the box within two or three balls of radius r, then the one away from the triangle, then its long edges, which
// run along a bore's wall, then the other directions in the triangle's plane, which keep their distance from it, then
// the rest. Within each kind the nearest side of the box comes first. A direction close to an earlier one is left out,
// because its balls would end where the earlier ones did.
func (w *escapeWalk) ordered(p r3.Vec, r float64, axes [3]r3.Vec, verts []r3.Vec, nearest [3]int) []r3.Vec {
	a, b, c := verts[nearest[0]], verts[nearest[1]], verts[nearest[2]]
	longest := max(b.Sub(a).Len(), c.Sub(b).Len(), a.Sub(c).Len())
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
	for _, e := range [3]r3.Vec{b.Sub(a), c.Sub(b), a.Sub(c)} {
		if d, ok := e.Normalize(); ok {
			kind := 3
			if e.Len() > longest/2 {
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
