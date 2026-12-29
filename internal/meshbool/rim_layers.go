package meshbool

import (
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// A move of layerReading leads layerSide of its length along the seam's plane and layerRise of it up or down, and at least
// layerLean of it straight out of every wall.
const (
	layerRise = 0.15
	layerSide = 0.9886859966642595 // √(1 − layerRise²)
	layerLean = 0.2
	// layerMove is how long a move is, in the coarsest facet bound δ of the operands: it ends 3δ off the walls and 2.25δ off
	// the flat faces. layerReach is the farthest that any part of the proof looks from the edge's window: the 2δ by which a
	// point may lie outside it, the 3δ from there to the wall where a move may start, and the move.
	layerMove  = 15
	layerReach = 2 + 3 + layerMove
)

const (
	layerWays = 16
	layerAll  = 1<<layerWays - 1
	layerRead = 1 << layerWays // marks a mask that is set
)

// layerReading proves for a Union of two stacked operands that the held and the true boundary stay close together along an
// edge. One plane parts the held operands and holds a true face of each, proven without any rounding. The flat faces, on
// planes parallel to it, cut the space into layers. One way along the plane that leads out of every wall near the edge then
// proves the edge, and which ways lead out of a wall does not depend on the edge
// (agent-docs/faceted-vertex-bounds-design.md §3.2.5, "Layer reading").
type layerReading struct {
	pair  [2]*cornerMesh
	seam  TrueSurface
	up    r3.Vec
	ways  [layerWays]r3.Vec
	flat  [2][]bool
	masks [2][]uint32 // the ways that lead out of a wall, a bit each, and layerRead
	reach float64
}

// newLayerReading returns nil where the operands do not stand like that at the edge ask, or where a charge is refused.
func newLayerReading(pair [2]*cornerMesh, ask creaseAsk) *layerReading {
	if pair[0].op != OpUnion || pair[0].bm.DecidedBound != nil || pair[1].bm.DecidedBound != nil {
		return nil
	}
	f, ok := layerSeam(pair, ask)
	if !ok || !layersPart(pair, TriCorners(pair[0].bm, f)) {
		return nil
	}
	l := &layerReading{pair: pair, seam: pair[0].bm.provenPlane(f), up: pair[0].unitNormal(f)}
	delta := max(pair[0].coarsest, pair[1].coarsest)
	slack := 64 * cornerSlack * max(pair[0].size, pair[1].size, largestCoordinate(ask.s[0]))
	l.reach = proofbound.AbsSumUpper(layerReach*delta, slack/layerRise)
	if math.IsInf(l.reach, 1) || !l.layFlat() {
		return nil
	}
	u, v := squareTo(l.up)
	for i := range l.ways {
		sin, cos := math.Sincos(2 * math.Pi * float64(i) / layerWays)
		l.ways[i] = u.Scale(cos).Add(v.Scale(sin))
	}
	return l
}

// squareTo returns two unit vectors square to the unit vector e and to one another.
func squareTo(e r3.Vec) (r3.Vec, r3.Vec) {
	u := e.Cross(r3.Vec{X: 1})
	if math.Abs(e.X) > 0.7 {
		u = e.Cross(r3.Vec{Y: 1})
	}
	u, _ = u.Normalize()
	return u, e.Cross(u)
}

// provenPlane is the plane that holds facet f's true piece, or none where that is not proven without any rounding. The
// tag of a wall drawn from a frame may be a rounded plane though it states no departure. Two true faces it holds together
// may then lie a rounding step apart.
func (bm *BoolMesh) provenPlane(f int) TrueSurface {
	if bm.ExactSurfaceOf == nil {
		return TrueSurface{}
	}
	if s := bm.ExactSurfaceOf(f); s.same(s) && s.Plane != nil && onRecord(s, TriCorners(bm, f)) {
		return s
	}
	return TrueSurface{}
}

// layerSeam finds a facet of the first operand near the edge that faces one of the second, both proven to lie on one plane.
func layerSeam(pair [2]*cornerMesh, ask creaseAsk) (int, bool) {
	near := pair[1].nearSegment(ask.s, ask.radius)
	for _, f := range pair[0].nearSegment(ask.s, ask.radius) {
		s := pair[0].bm.provenPlane(f)
		if s.Plane == nil {
			continue
		}
		if pair[0].spend(len(near)); pair[0].err != nil {
			return 0, false
		}
		n := pair[0].unitNormal(f)
		for _, g := range near {
			if n.Dot(pair[1].unitNormal(g)) < -0.999 && s.same(pair[1].bm.provenPlane(g)) {
				return f, true
			}
		}
	}
	return 0, false
}

// layersPart reports that the first operand lies on the plane of t or below it, and the second on it or above, exactly.
// It speaks of the held operands: a true wall may still reach across the plane, by less than a move ends away from it.
func layersPart(pair [2]*cornerMesh, t [3]r3.Vec) bool {
	for k, wrong := range [2]int{1, -1} {
		m := pair[k]
		for i, v := range m.bm.Verts {
			if i%alongPoll == 0 && !m.pay(min(alongPoll, len(m.bm.Verts)-i)) {
				return false
			}
			if proof.OrientSign(t[0], t[1], t[2], v) == wrong {
				return false
			}
		}
	}
	return true
}

// layFlat finds the flat facets: those that lie exactly on a plane square to up that their record names. On the seam that
// plane must be proven to hold the true face (provenPlane), because a gap between two true faces there has no held boundary
// near. Elsewhere the bound of the facet is enough. It reports false where two such planes are not parallel, or so close
// that a move from one could come to the other, or where a charge is refused.
func (l *layerReading) layFlat() bool {
	type plane struct {
		surface TrueSurface
		held    [3]r3.Vec
		height  float64
	}
	var planes []plane
	find := func(m *cornerMesh, f int, tri [3]r3.Vec) int {
		s := m.surfaceOf(f)
		if s.Plane == nil {
			return -1
		}
		for i, p := range planes {
			if s.same(p.surface) {
				return i
			}
		}
		if !s.same(s) || !onRecord(s, tri) {
			return -1
		}
		planes = append(planes, plane{s, tri, l.up.Dot(tri[0])})
		return len(planes) - 1
	}
	for k, m := range l.pair {
		l.flat[k], l.masks[k] = make([]bool, len(m.bm.Tris)), make([]uint32, len(m.bm.Tris))
		of := map[int]int{} // the plane of each face, or -1
		for f := range m.bm.Tris {
			if f%alongPoll == 0 && !m.pay(min(alongPoll, len(m.bm.Tris)-f)) {
				return false
			}
			if math.Abs(m.unitNormal(f).Dot(l.up)) < 0.999 {
				continue
			}
			tri, face := TriCorners(m.bm, f), m.bm.Src[f]
			i, ok := of[face]
			if !ok {
				if !m.pay(1 + len(planes)) {
					return false
				}
				if i = find(m, f, tri); i >= 0 && planes[i].surface.same(l.seam) && m.bm.provenPlane(f).Plane == nil {
					i = -1
				}
				of[face] = i
			}
			if i >= 0 {
				t := planes[i].held
				l.flat[k][f] = proof.OrientSign(t[0], t[1], t[2], tri[0]) == 0 && proof.OrientSign(t[0], t[1], t[2], tri[1]) == 0 &&
					proof.OrientSign(t[0], t[1], t[2], tri[2]) == 0
			}
		}
	}
	if !l.pair[0].pay(len(planes) * len(planes)) {
		return false
	}
	for i, p := range planes {
		if !proof.DvIsZero(proof.DvCross(p.surface.Plane.plane.n, planes[0].surface.Plane.plane.n)) {
			return false
		}
		for _, q := range planes[:i] {
			if math.Abs(p.height-q.height) < 4*l.reach {
				return false
			}
		}
	}
	return true
}

// onRecord reports that tri lies exactly on the plane s records.
func onRecord(s TrueSurface, tri [3]r3.Vec) bool {
	p := s.Plane.plane
	for _, v := range tri {
		if !proof.DvDot(p.n, proof.DvSub(proof.DyVec(v), p.o)).IsZero() {
			return false
		}
	}
	return true
}

// mask names the ways that lead out of the facet, both rising and falling. A flat one is never met.
func (l *layerReading) mask(k, f int) uint32 {
	if l.flat[k][f] {
		return layerAll
	}
	m := &l.masks[k][f]
	if *m != 0 {
		return *m
	}
	*m = layerRead
	n := l.pair[k].unitNormal(f)
	// The margin is far above the rounding of the normals and the ways.
	least := layerLean + 0x1p-30 + layerRise*math.Abs(n.Dot(l.up))
	for i, way := range l.ways {
		if layerSide*n.Dot(way) >= least {
			*m |= 1 << i
		}
	}
	return *m
}

// proves reports that one way leads out of every wall near the edge. Then both boundaries lie within a move and 3 facet
// bounds of one another there.
func (l *layerReading) proves(ask creaseAsk) bool {
	around := proofbound.AbsSumUpper(ask.radius, l.reach)
	left := uint32(layerAll)
	for k, m := range l.pair {
		found := m.overlapsWithin(m.beside.found[:0], segmentBox(ask.s, around), tubeOf(ask.s, around))
		m.beside.found = found
		if !m.pay(len(found)) {
			return false
		}
		near := m.nearFacet(ask.s, around)
		for _, f := range found {
			if by := l.mask(k, f); left&^by != 0 && near(f) {
				if left &= by; left == 0 {
					return false
				}
			}
		}
	}
	return true
}

// settleLayers is Settle for edges that a layerReading proves, all of them. pair must be planted, loaded and measured, and
// what the reading takes is not charged to it.
func settleLayers(pair [2]*cornerMesh, asks []creaseAsk) (float64, bool) {
	if len(asks) == 0 {
		return 0, false
	}
	charge := workLimit(pair[0].ctx, maxReadWork)
	var own [2]*cornerMesh
	for k, m := range pair {
		c := *m
		c.charge = charge
		own[k] = &c
	}
	l := newLayerReading(own, asks[0])
	if l == nil {
		return 0, false
	}
	for _, ask := range asks {
		if !l.proves(ask) {
			return 0, false
		}
	}
	area := 0.0
	for i, ask := range asks {
		by := tubeArea(own, ask)
		if math.IsInf(by, 1) {
			return 0, false
		}
		if i == 0 {
			area = by // A sum with 0 would round up once more than the patches' own.
			continue
		}
		area = proofbound.AbsSumUpper(area, by)
	}
	return area, true
}
