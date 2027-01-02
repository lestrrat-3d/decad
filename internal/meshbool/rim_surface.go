package meshbool

import (
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

const (
	// maxGraphSteps bounds the search of moveDirection.
	maxGraphSteps = 256
	// maxGraphReads is how many times graphBound widens the window it reads before it gives up.
	maxGraphReads = 4
)

// CornerSurface is what the mesh pass found about the surface near the corners of the rim. A corner's own bound says how
// far the true corner may lie from it. Where that corner only slid along a crease, the two surfaces are much closer.
type CornerSurface struct {
	// Bound is how far apart the held and the true boundary lie at most along the rim.
	Bound float64
	// Rims holds the bound of each rim point settleRimCorners raised, as it was before, by its key.
	Rims map[string]float64
	// Slid holds the held places of the corners, as true, and of the points a corner may have passed (FacetSlabs).
	Slid    map[r3.Vec]bool
	reaches []CornerReach // of the corners read (Clear)
	// near, when set, collects each rim point's figure with its segments' near bounds, for lowerClearRims.
	near map[string]float64
	late *lateRim // for lateSurface
}

// slide records that the bound of the rim point at the position at covers a slide along the rim, and whether the point is a corner.
func (c *CornerSurface) slide(at r3.Vec, corner bool) {
	if c.Slid == nil {
		c.Slid = map[r3.Vec]bool{}
	}
	c.Slid[at] = c.Slid[at] || corner
}

// before records the bound a rim point had before settleRimCorners raised it.
func (c *CornerSurface) before(key string, rim float64) {
	if c.Rims == nil {
		c.Rims = map[string]float64{}
	}
	if _, ok := c.Rims[key]; !ok {
		c.Rims[key] = rim
	}
}

// surfaceNear bounds how far apart the held and the true boundary lie along the rim, where worst is the largest bound of
// a segment's own line and raised the largest bound raisePassed gave a point. Away from the corners worst covers it. A
// true corner lies within its bound of the held one, so graphBound around each corner covers the rest.
func surfaceNear(pair [2]*cornerMesh, points []rimPoint, worst, raised float64) float64 {
	bound := worst
	for i := range points {
		p := &points[i]
		if !p.corner || p.rim <= worst {
			continue
		}
		slack := cornerSlack * largestCoordinate(p.at)
		around := proofbound.AbsSumUpper(p.moved, worst, 2*slack)
		near, ok := graphBound(pair, p.at, around, worst)
		if !ok {
			// raisePassed gives no point more than either of these for the corner.
			near = min(raised, proofbound.AbsSumUpper(around, p.moved))
		}
		bound = max(bound, near)
	}
	return bound
}

// graphBound bounds how far apart the boundaries of the held and the true result lie within around of at. It reads the
// facets as far out as a bound of guess needs, and farther where the bound comes out larger.
//
// The result, or for a Union what it leaves out, is what two sets X and Y share: an operand, or what an operand leaves
// out. A point where the held and the true result differ lies within the operands' bounds of both, and the two surfaces
// are as close there as the shortest move into both X and Y takes (agent-docs/faceted-vertex-bounds-design.md §3.2.3). Two
// readings of a set give the moves that lead into it (surfaceSide), and every choice they leave open must have one.
func graphBound(pair [2]*cornerMesh, at r3.Vec, around, guess float64) (float64, bool) {
	for range maxGraphReads {
		// A move into a face ends within the bound of its start. A move against every normal also needs room for the
		// operand's own bound around its end, which is no more than the bound.
		bound := math.Inf(1)
		for _, room := range [2]float64{guess, 2 * guess} {
			bound = min(bound, graphWithin(pair, at, proofbound.AbsSumUpper(around, room), room > guess))
			if bound <= guess {
				return bound, pair[0].err == nil && pair[1].err == nil
			}
		}
		if proofbound.IsNonFinite(bound) {
			return 0, false
		}
		// A little more room makes up for what a wider window adds to the bound.
		guess = bound * (1 + 0x1p-5)
	}
	return 0, false
}

// graphWithin is graphBound for the facets within reach of at, or +Inf. With whole it also reads the moves against every
// normal of a set.
func graphWithin(pair [2]*cornerMesh, at r3.Vec, reach float64, whole bool) float64 {
	var sides [2]surfaceSide
	for k, m := range pair {
		// The sets are the operands of an Intersect, the target and what the tool leaves out for a Cut, and what the two
		// operands leave out for a Union.
		side, ok := m.sideNear(at, reach, m.op == OpUnion || m.op == OpCut && k == 1)
		if !ok {
			return math.Inf(1)
		}
		sides[k] = side
	}
	pair[0].spend(rimCornerWork * (len(sides[0].normals) + len(sides[1].normals)))
	bound := math.Inf(1)
	for _, mode := range [4][2]bool{{false, false}, {true, false}, {false, true}, {true, true}} {
		if !whole && (mode[0] || mode[1]) {
			break
		}
		far := 0.0
		for way := range 2 {
			far = max(far, farthestMove(sides[0].choices(mode[0], way), sides[1].choices(mode[1], way), bound))
		}
		bound = min(bound, far)
	}
	return proofbound.AbsSumUpper(bound, cornerSlack*largestCoordinate(at))
}

// surfaceSide is one of the two sets graphWithin reads, near a corner: the normals of its facets, out of the set, and the
// largest distance delta between its held and its true boundary there.
//
// A move m with n·m ≤ −delta for every normal n leads from any point of the true set into the held one, and from any
// point of the held set into the true one: no way against every normal leaves the set.
//
// Where the set is hollow, as around a solid whose near faces bulge, one of faces is enough, but it may be any of them
// (hollowFaces).
type surfaceSide struct {
	normals []r3.Vec
	delta   float64
	// faces holds the moves from the true set into the held one, and those from the held set into the true one.
	faces [2][]surfaceMove
}

// surfaceMove asks for a move of at least by along normal.
type surfaceMove struct {
	normal r3.Vec
	by     float64
}

// choices lists the moves that lead into the set, one of the two ways of faces: all normals at once when whole is set, or
// one of the faces, which may be any of them. It has none where the set is not hollow.
func (s *surfaceSide) choices(whole bool, way int) [][]surfaceMove {
	if whole {
		moves := make([]surfaceMove, len(s.normals))
		for i, n := range s.normals {
			moves[i] = surfaceMove{n, s.delta}
		}
		return [][]surfaceMove{moves}
	}
	moves := make([][]surfaceMove, len(s.faces[way]))
	for i, f := range s.faces[way] {
		moves[i] = []surfaceMove{f}
	}
	return moves
}

// sideNear reads the surfaceSide of m, or of what m leaves out, from the facets within reach of at.
func (m *cornerMesh) sideNear(at r3.Vec, reach float64, without bool) (surfaceSide, bool) {
	facets := m.near(at, reach)
	if len(facets) == 0 {
		return surfaceSide{}, false
	}
	side := surfaceSide{}
	for _, f := range facets {
		n, ok := m.bm.Norms[f].Vec().Normalize()
		if !ok {
			return surfaceSide{}, false
		}
		if without {
			n = n.Scale(-1)
		}
		side.normals, side.delta = append(side.normals, n), max(side.delta, m.bm.FacetBound[f])
	}
	if own := m.bm.surfaceMost(); own > 0 {
		side.delta = min(side.delta, own)
	}
	side.faces = m.hollowFaces(at, reach, without, facets, side)
	return side, m.err == nil
}

// maxHollowFaces bounds the true faces hollowFaces reads together.
const maxHollowFaces = 8

// hollowFace is what hollowFaces reads of one true face near a corner, all relative to the corner. The plane lies at
// height along normal, which points out of the set. No point of the face's held facets lies more than over above it, and no
// point of its true piece more than trueOver. under is how far the held facets of all faces reach below it, and trueUnder
// how far their true pieces do.
type hollowFace struct {
	normal                           r3.Vec
	height                           float64
	over, under, trueOver, trueUnder float64
	// exact marks a plane that stands for the exact surface of the face, which lies within half of it.
	exact bool
	half  float64
}

// hollowFaces returns, for each true face of the set near at, the move that leads into the set from any point below that
// face, or none where the set is not shown to be hollow there.
//
// All boundary points near the corner lie on the listed faces. The part of the window more than over above every plane
// therefore holds none, so one point there outside the set tells that all of it is outside, and each point of the set lies
// at most over above some plane. The part more than under below one plane holds none either, so one point there in the set
// tells that all of it belongs to the set. A move of over + under into a face then leads from any such point into the set.
// It leads from the true set into the held one with the over of the true one and the under of the held one, and back with
// the other two.
func (m *cornerMesh) hollowFaces(at r3.Vec, reach float64, without bool, facets []int, side surfaceSide) [2][]surfaceMove {
	var none, moves [2][]surfaceMove
	// A facet that runs far off is clipped, and its plane placed, to the rounding of its own size.
	size := largestCoordinate(at) + reach
	for _, f := range facets {
		for _, v := range TriCorners(m.bm, f) {
			size = max(size, largestCoordinate(v.Sub(at)))
		}
	}
	slack := 4 * cornerSlack * size
	index, faces := map[int]int{}, []hollowFace{}
	var parts [][][]r3.Vec
	for i, f := range facets {
		k, ok := index[m.bm.trueFace(f)]
		if !ok {
			if len(faces) == maxHollowFaces {
				return none
			}
			k = len(faces)
			index[m.bm.trueFace(f)] = k
			faces, parts = append(faces, m.hollowPlane(f, at, reach, side.normals[i])), append(parts, nil)
		}
		tri := TriCorners(m.bm, f)
		for c := range tri {
			tri[c] = tri[c].Sub(at)
		}
		parts[k] = append(parts[k], clipToCube(tri, reach+side.delta+slack))
	}
	m.spend(len(facets) * len(faces))
	above, tight := r3.Vec{}, len(faces) == 2
	for k := range faces {
		f := &faces[k]
		for g := range faces {
			for _, part := range parts[g] {
				for _, v := range part {
					up := f.normal.Dot(v) - f.height
					f.under = max(f.under, -up)
					if g == k {
						f.over = max(f.over, up)
					}
				}
			}
		}
		f.over, f.under = f.over+slack, f.under+slack
		f.trueOver, f.trueUnder = proofbound.AbsSumUpper(f.over, side.delta), proofbound.AbsSumUpper(f.under, side.delta)
		if f.exact {
			f.trueOver = min(f.trueOver, f.half)
		}
		above, tight = above.Add(f.normal), tight && f.exact
	}
	out, ok := above.Normalize()
	if !ok {
		return none
	}
	// The points tried lie farther than delta from every held facet, so the true set answers there as the held one does.
	out = out.Scale(0.9 * reach)
	for _, f := range faces {
		if f.normal.Dot(out)-f.height <= max(f.over, f.trueOver)+2*side.delta+slack {
			return none
		}
	}
	if !m.holds(at.Add(out), !without) {
		return none
	}
	for k := range faces {
		f := &faces[k]
		if len(faces) == 1 && f.exact {
			f.trueUnder = min(f.trueUnder, f.half)
		} else if tight && m.endsAt(faces[k], faces[1-k], at, reach, facets) {
			f.trueUnder = min(f.trueUnder, proofbound.AbsSumUpper(f.half, 4*faces[1-k].half))
		}
		deep := f.normal.Scale(-0.9 * reach)
		if f.normal.Dot(deep)-f.height >= -max(f.under, f.trueUnder)-2*side.delta-slack || !m.holds(at.Add(deep), without) {
			return none
		}
		moves[0] = append(moves[0], surfaceMove{f.normal, proofbound.AbsSumUpper(f.trueOver, f.under)})
		moves[1] = append(moves[1], surfaceMove{f.normal, proofbound.AbsSumUpper(f.over, f.trueUnder)})
	}
	return moves
}

// hollowPlane places the plane hollowFaces reads the true face of facet f against: the tangent plane of its exact surface
// at the corner, or the facet's own where none is known. normal is the facet's, out of the set.
func (m *cornerMesh) hollowPlane(f int, at r3.Vec, reach float64, normal r3.Vec) hollowFace {
	if m.bm.DecidedBound == nil {
		if near, ok := m.surfaceOf(f).near(at); ok {
			if s, ok := near(r3.Vec{}, reach); ok && math.Abs(s.normal.Dot(normal)) > 0.5 {
				turn := math.Copysign(1, s.normal.Dot(normal))
				return hollowFace{normal: s.normal.Scale(turn), height: turn * s.height, exact: true, half: s.half}
			}
		}
	}
	return hollowFace{normal: normal, height: normal.Dot(TriCorners(m.bm, f)[0].Sub(at))}
}

// endsAt reports that the true piece of face g near the corner keeps above the plane of f, but for the bends of the two
// surfaces. They are the only faces near, so below the surface of f nothing ends the piece of g: its surface there belongs
// to the boundary all over or not at all, and one point of it farther from every held facet than the facet's bound shows
// that it does not. A way between two points of a surface strays from the straight one by at most twice its bend.
func (m *cornerMesh) endsAt(f, g hollowFace, at r3.Vec, reach float64, facets []int) bool {
	down, ok := g.normal.Scale(f.normal.Dot(g.normal)).Sub(f.normal).Normalize()
	if !ok || g.half > 0x1p-4*reach {
		return false
	}
	y := g.normal.Scale(g.height).Add(down.Scale(0.75 * reach))
	if y.Len() > 0.9*reach || f.normal.Dot(y)-f.height >= -proofbound.AbsSumUpper(f.half, 4*g.half) {
		return false
	}
	slack := 4 * cornerSlack * (largestCoordinate(at) + reach)
	for _, t := range facets {
		if !pointTriDistanceExceeds(at.Add(y), TriCorners(m.bm, t), proofbound.AbsSumUpper(m.bm.FacetBound[t], 2*g.half, slack)) {
			return false
		}
	}
	return true
}

// holds reports that p is proven to lie in m, or outside it when without is set.
func (m *cornerMesh) holds(p r3.Vec, without bool) bool {
	inside, known := m.contains(p)
	return known && inside != without
}

// contains reports whether p is proven to lie in m, or, where inside is not set, outside it.
func (m *cornerMesh) contains(p r3.Vec) (inside, known bool) {
	m.spend(rimCornerWork)
	if m.part != nil {
		return m.containsNear(p)
	}
	if !m.metered && m.edgeOn == nil && !m.bm.Parity.allIndexed() {
		// Without an index the test reads every facet. A pass that can be replayed keeps its one charge.
		m.spend(len(m.bm.Tris))
	}
	if m.err != nil {
		return false, false
	}
	var on bool
	var err error
	if m.edgeOn != nil {
		inside, on, err = treeParity(m.ctx, p, m.tree, m.bm.Parity, m.edgeOn)
	} else {
		inside, on, err = MeshParityAllFloatContext(m.ctx, p, m.bm.Parity)
	}
	if err != nil {
		// A point no ray can place proves nothing. Only the caller's own stop is an error.
		m.err = m.ctx.Err()
		return false, false
	}
	return inside, !on
}

// clipToCube returns the corners of the part of t with no coordinate past half, or none.
func clipToCube(t [3]r3.Vec, half float64) []r3.Vec {
	part := t[:]
	for _, out := range [6]r3.Vec{{X: 1}, {X: -1}, {Y: 1}, {Y: -1}, {Z: 1}, {Z: -1}} {
		var next []r3.Vec
		for i, v := range part {
			w := part[(i+1)%len(part)]
			a, b := out.Dot(v)-half, out.Dot(w)-half
			if a <= 0 {
				next = append(next, v)
			}
			if a < 0 && b > 0 || a > 0 && b < 0 {
				next = append(next, v.Add(w.Sub(v).Scale(a/(a-b))))
			}
		}
		part = next
	}
	return part
}

// farthestMove bounds the length of the shortest move that answers one choice of a and one of b, for the worst two
// choices. It gives up with +Inf once that passes most, or where a set has no choice.
func farthestMove(a, b [][]surfaceMove, most float64) float64 {
	if len(a) == 0 || len(b) == 0 {
		return math.Inf(1)
	}
	far := 0.0
	for _, x := range a {
		for _, y := range b {
			// A pair seen to need more than most ends the reading as its length would.
			if far = max(far, shortestMoveWithin(x, y, most, nil)); far >= most {
				return math.Inf(1)
			}
		}
	}
	return far
}

// shortestMove bounds the length of the shortest move that does what a and b ask.
func shortestMove(a, b []surfaceMove) float64 {
	return shortestMoveWithin(a, b, math.Inf(1), nil)
}

// shortestMoveWithin is shortestMove for a caller that has no use for a move longer than most, and may get +Inf for one. pay
// is asked before each reading of the two lists, with their length, and ends the search with +Inf where it says no. nil
// always says yes.
func shortestMoveWithin(a, b []surfaceMove, most float64, pay func(int) bool) float64 {
	if len(a) == 1 && len(b) == 1 {
		return pairMove(a[0], b[0])
	}
	u, ok := moveDirection(a, b, most, pay)
	if !ok || pay != nil && !pay(len(a)+len(b)) {
		return math.Inf(1)
	}
	length := 0.0
	for _, moves := range [2][]surfaceMove{a, b} {
		for _, m := range moves {
			along := m.normal.Dot(u) - cornerSlack
			if along <= 0 {
				return math.Inf(1)
			}
			length = max(length, proofbound.DivUpper(m.by, along))
		}
	}
	return length
}

// pairMove is shortestMove for one plane each: straight along one normal where that also answers the other, or else to
// the line the two planes share.
func pairMove(a, b surfaceMove) float64 {
	cos := a.normal.Dot(b.normal)
	if low := cos - cornerSlack; max(a.by, b.by)*low >= min(a.by, b.by) {
		return max(a.by, b.by)
	}
	sin := a.normal.Cross(b.normal).Len() - cornerSlack
	if sin <= 0 {
		return math.Inf(1)
	}
	// |x|² = a² + b² − 2ab·cos, written so that rounding keeps it from below zero.
	apart := max(a.by, b.by) - min(a.by, b.by)
	square := proofbound.AbsSumUpper(proofbound.ProductUpper(apart, apart),
		proofbound.ProductUpper(proofbound.ProductUpper(2*a.by, b.by), max(0, 1-cos)+cornerSlack))
	return proofbound.DivUpper(proofbound.UpRound(math.Sqrt(square)), sin)
}

// moveDirection looks for the direction of the shortest move that does what a and b ask: that of the point nearest the
// origin in the hull of the vectors normal/by. shortestMove reads what the direction gives, so a poor one only costs
// tightness. It reports false where it sees that every such move is longer than most, that there is none, or where pay
// (shortestMoveWithin) says no.
func moveDirection(a, b []surfaceMove, most float64, pay func(int) bool) (r3.Vec, bool) {
	// The two readings before the steps.
	if pay != nil && !pay(2*(len(a)+len(b))) {
		return r3.Vec{}, false
	}
	largest, smallest := 0.0, math.Inf(1)
	for _, moves := range [2][]surfaceMove{a, b} {
		for _, m := range moves {
			largest, smallest = max(largest, m.by), min(smallest, m.by)
		}
	}
	if !(largest > 0) {
		return r3.Vec{}, false
	}
	// A much shorter move only has to go the right way.
	weigh := func(m surfaceMove) float64 { return largest / max(m.by, largest*0x1p-4) }
	// The weights do not change from step to step, and a window may ask for hundreds of moves.
	var few [64]float64
	weights := few[:0]
	for _, moves := range [2][]surfaceMove{a, b} {
		for _, m := range moves {
			weights = append(weights, weigh(m))
		}
	}
	x := a[0].normal.Scale(weights[0])
	// x is a mean of the vectors normal·weigh, so in any direction u one of them reaches no farther than |x| along u. The
	// move along u that this one asks for is by/(normal·u) long, no less than by·weigh/|x|, and by·weigh is no less than
	// shortest. The two margins cover the rounding of x and of this test.
	shortest := min(largest, 0x1p4*smallest) * (1 - 0x1p-20)
	// No move is longer than an infinite most, so the length of x need not be read at each step.
	bounded := !math.IsInf(most, 1)
	for range maxGraphSteps {
		if bounded && shortest > most*(x.Len()+0x1p-30) || pay != nil && !pay(len(a)+len(b)) {
			return r3.Vec{}, false
		}
		var lowest *surfaceMove
		least, weight := math.Inf(1), 0.0
		for k, moves := range [2][]surfaceMove{a, b} {
			of := weights[k*len(a):]
			for i := range moves {
				if d := moves[i].normal.Dot(x) * of[i]; d < least {
					least, lowest, weight = d, &moves[i], of[i]
				}
			}
		}
		var low r3.Vec
		if lowest != nil {
			low = lowest.normal.Scale(weight)
		}
		way := x.Sub(low)
		if gap := x.Dot(way); !(gap > 0x1p-20*x.Dot(x)) {
			break
		}
		x = x.Sub(way.Scale(min(1, x.Dot(way)/way.Dot(way))))
	}
	return x.Normalize()
}

// surfaceBound bounds how far apart the boundary of the kept facets and the true boundary of the result lie, where the
// vertex bounds overstate it: at the corners of the rim, and on an operand that states a surface bound of its own
// (BoolMesh.Surface). It is 0 where neither applies. A vertex takes its bound of the kept facets otherwise.
func (bm *BoolMesh) surfaceBound(other *BoolMesh, kept []KeptFacet, rims map[string]float64) float64 {
	raised := bm.Corners.Rims
	own := [2]float64{bm.Surface, other.Surface}
	if len(raised) == 0 && (rims == nil || own == [2]float64{}) {
		return 0
	}
	bound := bm.Corners.Bound
	most := 0.0
	for _, rim := range raised {
		most = max(most, rim)
	}
	for i := range kept {
		f := &kept[i]
		side := own[0]
		if f.Second {
			side = own[1]
		}
		for k, beta := range f.Beta {
			// A corner no larger than the bound can raise it only to its point's raised figure.
			if beta <= bound && most <= bound {
				continue
			}
			if key := f.Keys[k]; key != "" {
				if rim, ok := raised[key]; ok {
					beta = rim
				} else if _, ok := rims[key]; rims != nil && !ok && side > 0 {
					beta = min(beta, side)
				}
			}
			bound = max(bound, beta)
		}
	}
	return bound
}
