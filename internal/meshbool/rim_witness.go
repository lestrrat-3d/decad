package meshbool

import (
	"cmp"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

const (
	// maxWitnessParts bounds how many parts witnessBound reads one edge in, and maxWitnessTries how many points of one part
	// it places in the other operand.
	maxWitnessParts = 64
	maxWitnessTries = 192
	// maxWitnessWrong is how many points of one facet along one way from one foot may lie on the wrong side of the other
	// operand before the rest of that way is left out. Where a crease ends on the other operand's face, most ways from
	// it stay on the wrong side for as far as they are read, and the few that do not must still get their turn.
	maxWitnessWrong = 3
	// witnessSortWork is what ordering one candidate point counts for.
	witnessSortWork = 4
)

// witnessBound bounds how far apart the held and the true boundary lie within the edge's radius of it, from one point per
// part of the edge that both boundaries are known to pass near (agent-docs/faceted-vertex-bounds-design.md §3.2.5, "Witness
// reading"). It needs no reading of the faces in the window, so it answers where the windows of the other readings hold
// too many of them. It is +Inf where it finds no such point.
func witnessBound(pair [2]*cornerMesh, ask creaseAsk) float64 {
	if ask.memo != nil {
		if e, ok := ask.memo[pair[0]]; ok {
			return e
		}
	}
	e := witnessRead(pair, ask)
	if ask.memo != nil && pair[0].err == nil && pair[1].err == nil {
		ask.memo[pair[0]] = e
	}
	return e
}

func witnessRead(pair [2]*cornerMesh, ask creaseAsk) float64 {
	s, around := ask.s, ask.radius
	thick := thickness(pair, s, around)
	if pair[0].err != nil || pair[1].err != nil {
		return math.Inf(1)
	}
	length := s[1].Sub(s[0]).Len()
	size := max(pair[0].size, pair[1].size, largestCoordinate(s[0]), largestCoordinate(s[1]))
	// A point that far from the edge has room to lie clear of the other operand, which comes within around of the edge.
	step := proofbound.AbsSumUpper(around, 2*thick, 64*cornerSlack*size)
	parts := 1
	if length > 2*step {
		parts = int(min(maxWitnessParts, math.Ceil(length/(2*step))))
	}
	worst := 0.0
	for i := range parts {
		a := s[0].Add(s[1].Sub(s[0]).Scale(float64(i) / float64(parts)))
		b := s[0].Add(s[1].Sub(s[0]).Scale(float64(i+1) / float64(parts)))
		if i == 0 {
			a = s[0]
		}
		if i == parts-1 {
			b = s[1]
		}
		e := witnessPart(pair, [2]r3.Vec{a, b}, around, step, size)
		if math.IsInf(e, 1) {
			return e
		}
		// The parts' ends are rounded, so each window is read a little longer than its part.
		worst = max(worst, proofbound.AbsSumUpper(e, 8*cornerSlack*size))
	}
	return worst
}

// witnessPoint is a point of one operand's held facet, and how far the farther end of the part lies from it.
type witnessPoint struct {
	at    r3.Vec
	side  int
	facet int
	// way numbers the foot and the direction from it that the point lies along (appendWitnessPoints).
	way int
	far float64
}

// witnessPart is witnessBound for one part of the edge. A witness q lies on a held facet t of one operand and is proven
// to lie in the other operand's set, farther from each of its facets g than δ(t) + δ(g). Then q is a point of the held
// result's boundary. The true piece of t has a point p within δ(t) of q, the way from q to p stays clear of every facet
// of the other operand by more than that facet's bound, so p lies in the other true set as q does, and off its boundary:
// p is a point of the true result's boundary. Every point within around of the part lies within far + around of q, so
// both boundaries pass within that of it, and of one another's point within δ(t) more.
func witnessPart(pair [2]*cornerMesh, s [2]r3.Vec, around, step, size float64) float64 {
	mid := s[0].Add(s[1]).Scale(0.5)
	half := s[1].Sub(s[0]).Len() / 2
	slack := 8 * cornerSlack * size
	// Where one operand has no facet within its own bound of the part's window, neither its held nor its true boundary
	// passes there: the window lies wholly inside it or wholly outside it, held and true alike, and the result's
	// boundary there is the other operand's or none. The two then differ by that operand's own facet bounds only, as in
	// segmentBound.
	for _, m := range pair {
		if len(m.nearSegment(s, around)) == 0 {
			if pair[0].err != nil || pair[1].err != nil {
				return math.Inf(1)
			}
			return 0
		}
	}
	for _, wide := range [2]float64{6, 24} {
		reach := proofbound.AbsSumUpper(half, wide*step)
		var points []witnessPoint
		for k, m := range pair {
			facets := m.near(mid, reach)
			for _, f := range facets {
				// Charged facet by facet, so that a long list stops with the caller.
				if m.spend(rimCornerWork); m.err != nil {
					return math.Inf(1)
				}
				points = appendWitnessPoints(points, m, k, f, s, mid, reach, step)
			}
		}
		// Sorting the points, and looking each one up among the points that wait, is charged before it is done.
		if pair[0].spend(witnessSortWork * len(points)); pair[0].err != nil {
			return math.Inf(1)
		}
		slices.SortFunc(points, func(x, y witnessPoint) int {
			return cmp.Or(cmp.Compare(x.far, y.far), cmp.Compare(x.side, y.side), cmp.Compare(x.facet, y.facet),
				cmp.Compare(x.at.X, y.at.X), cmp.Compare(x.at.Y, y.at.Y), cmp.Compare(x.at.Z, y.at.Z))
		})
		tries := 0
		// Around a point on the wrong side of the other operand its facet mostly lies there too, so the points beside it wait.
		wrong := map[[2]int][]r3.Vec{}
		spent := map[[3]int]int{}
		// The facet that ruled out one point mostly rules out the next one too, so it is read before the tree is.
		blocker := [2]int{-1, -1}
		for _, q := range points {
			if tries == maxWitnessTries {
				break
			}
			if spent[[3]int{q.side, q.facet, q.way}] >= maxWitnessWrong {
				continue
			}
			waits := wrong[[2]int{q.side, q.facet}]
			if len(waits) > 0 {
				if pair[0].spend(len(waits)); pair[0].err != nil {
					return math.Inf(1)
				}
			}
			if slices.ContainsFunc(waits, func(w r3.Vec) bool { return w.Sub(q.at).Len() < 2*step }) {
				continue
			}
			own, other := pair[q.side], pair[1-q.side]
			delta := own.bm.FacetBound[q.facet]
			// The point is a rounded mix of the facet's corners, so a point of the facet lies within slack of it.
			need := proofbound.AbsSumUpper(delta, slack)
			if g := blocker[1-q.side]; g >= 0 {
				if other.spend(1); other.err != nil {
					return math.Inf(1)
				}
				other.reach = max(other.reach, need)
				if witnessStillBlocked(other, q.at, need, g) {
					continue
				}
			}
			if g, free := witnessClear(other, q.at, need, true); !free {
				blocker[1-q.side] = g
				continue
			}
			if _, free := witnessClear(other, q.at, need, false); !free {
				continue
			}
			tries++
			without := other.op == OpUnion || other.op == OpCut && q.side == 0
			if !other.holds(q.at, without) {
				if other.err != nil {
					return math.Inf(1)
				}
				wrong[[2]int{q.side, q.facet}] = append(wrong[[2]int{q.side, q.facet}], q.at)
				spent[[3]int{q.side, q.facet, q.way}]++
				continue
			}
			return proofbound.AbsSumUpper(proofbound.ProductUpper(q.far, 1+0x1p-40), around, delta, 2*slack)
		}
		if pair[0].err != nil || pair[1].err != nil {
			return math.Inf(1)
		}
	}
	return math.Inf(1)
}

// witnessOffsets are the distances from the part, in steps, at which appendWitnessPoints places points.
var witnessOffsets = [...]float64{1, 1.25, 1.5, 1.75, 2, 2.5, 3, 3.5, 4, 5, 6, 8, 10, 12, 16, 20, 24}

// appendWitnessPoints appends points of facet f of m beside the part: in the facet's plane, straight across the part from
// its middle and from each end, at the offsets no farther than reach. A point is a mix of the facet's corners, so it lies
// on the facet whatever rounding its weights took.
func appendWitnessPoints(points []witnessPoint, m *cornerMesh, side, f int, s [2]r3.Vec, mid r3.Vec, reach, step float64) []witnessPoint {
	t := TriCorners(m.bm, f)
	n := m.unitNormal(f)
	if n == (r3.Vec{}) {
		return points
	}
	e0, e1 := t[1].Sub(t[0]), t[2].Sub(t[0])
	d00, d01, d11 := e0.Dot(e0), e0.Dot(e1), e1.Dot(e1)
	den := d00*d11 - d01*d01
	if !(den > 0) {
		return points
	}
	along := s[1].Sub(s[0])
	across, ok := n.Cross(along).Normalize()
	if !ok {
		// The part runs square to the facet, or has no length: any way in the plane serves.
		across, _ = n.Cross(r3.Vec{X: n.Y, Y: n.Z, Z: -n.X}).Normalize()
	}
	ways := [4]r3.Vec{across, across.Scale(-1)}
	count := 2
	if w, ok := n.Cross(across).Normalize(); ok {
		ways[2], ways[3], count = w, w.Scale(-1), 4
	}
	// The weights of a point are, but for rounding, those of the foot plus the offset times those of the way. An offset
	// whose sum of the two lies clearly outside the facet needs no reading, and most do.
	weights := func(rel r3.Vec) (float64, float64) {
		p0, p1 := rel.Dot(e0), rel.Dot(e1)
		return (d11*p0 - d01*p1) / den, (d00*p1 - d01*p0) / den
	}
	widest := max(d00, d11)
	for i, from := range [3]r3.Vec{mid, s[0], s[1]} {
		foot := from.Sub(n.Scale(n.Dot(from.Sub(t[0]))))
		// Where this holds, the rounding of a point's coordinates and of its weights moves a weight by less than 2⁻⁸,
		// and so does that of each of the two terms. On a sliver, or far from the facet or from the origin, it may be
		// more, and every offset is read.
		size := foot.Len() + t[0].Len() + reach
		sure := size*size*widest*widest*widest < 0x1p70*den*den
		u0, v0 := weights(foot.Sub(t[0]))
		for k, way := range ways[:count] {
			du, dv := weights(way)
			for _, off := range witnessOffsets {
				if off*step > reach {
					break
				}
				if u, v := u0+du*(off*step), v0+dv*(off*step); sure && (u < -0x1p-5 || v < -0x1p-5 || u+v > 1+0x1p-4) {
					continue
				}
				rel := foot.Add(way.Scale(off * step)).Sub(t[0])
				u, v := weights(rel)
				// Points on the facet's rim lie on its neighbours too, and seldom clear of anything.
				if !(u >= 0x1p-6 && v >= 0x1p-6 && u+v <= 1-0x1p-6) {
					continue
				}
				at := t[0].Scale(1 - u - v).Add(t[1].Scale(u)).Add(t[2].Scale(v))
				points = append(points, witnessPoint{at: at, side: side, facet: f, way: 4*i + k, far: max(at.Sub(s[0]).Len(), at.Sub(s[1]).Len())})
			}
		}
	}
	return points
}

// witnessClear reports that q lies farther than need from every facet of m, past the facet's own bound, or a facet that
// denies it, -1 where the search stopped. quick answers from float distances, and may say no where the proof would say yes.
func witnessClear(m *cornerMesh, q r3.Vec, need float64, quick bool) (int, bool) {
	facets := m.boxesNear(q, need)
	if m.err != nil {
		return -1, false
	}
	for _, g := range facets {
		if quick {
			if witnessBlocked(m, q, need, g) {
				return g, false
			}
			continue
		}
		if !pointTriDistanceExceeds(q, TriCorners(m.bm, g), proofbound.AbsSumUpper(need, m.bm.FacetBound[g])) {
			return g, false
		}
	}
	return -1, true
}

// witnessBlocked reports that facet g of m comes too near q, by the float distance.
func witnessBlocked(m *cornerMesh, q r3.Vec, need float64, g int) bool {
	by := proofbound.AbsSumUpper(need, m.bm.FacetBound[g])
	return !(PointTriDistance(q, TriCorners(m.bm, g)) > by*(1+0x1p-20))
}

// witnessStillBlocked reports that facet g, which another point met, denies q as well: the search near q would list g
// (boxesNear), and witnessBlocked rules q out over it. The float distance alone does not say that the search lists g.
func witnessStillBlocked(m *cornerMesh, q r3.Vec, need float64, g int) bool {
	return BoxesOverlap(growBox(m.bm.Boxes[g], m.bm.FacetBound[g]), growBox([2]r3.Vec{q, q}, need)) &&
		witnessBlocked(m, q, need, g)
}

// farWitnessGrowth is how much wider each further search of farWitness is than the one before.
const farWitnessGrowth = 8

// farWitness is witnessBound for an edge that no point near it bounds: the same proof, with a point at any distance. Steps
// 1 to 4 of the witness reading never use that the point lies near the edge, only how far it lies from the edge's farther
// end. It tries the points of appendWitnessPoints and the middles of the facets around the edge, nearest first, with a
// step that grows from search to search until one holds both operands whole. It is +Inf where no such point lies clear
// of the other operand on the side the result keeps.
func farWitness(pair [2]*cornerMesh, ask creaseAsk) float64 {
	s, around := ask.s, ask.radius
	thick := thickness(pair, s, around)
	if pair[0].err != nil || pair[1].err != nil {
		return math.Inf(1)
	}
	mid := s[0].Add(s[1]).Scale(0.5)
	half := s[1].Sub(s[0]).Len() / 2
	size := max(pair[0].size, pair[1].size, largestCoordinate(s[0]), largestCoordinate(s[1]))
	slack := 8 * cornerSlack * size
	// A search this wide holds every facet of both operands.
	whole := proofbound.AbsSumUpper(half, 2*size, 2*mid.Len())
	last := witnessOffsets[len(witnessOffsets)-1]
	for step := farWitnessGrowth * proofbound.AbsSumUpper(around, 2*thick, 64*cornerSlack*size); ; step *= farWitnessGrowth {
		reach := proofbound.AbsSumUpper(half, last*step)
		var points []witnessPoint
		for k, m := range pair {
			for _, f := range m.near(mid, reach) {
				if m.spend(rimCornerWork); m.err != nil {
					return math.Inf(1)
				}
				points = appendWitnessPoints(points, m, k, f, s, mid, reach, step)
				t := TriCorners(m.bm, f)
				at := t[0].Add(t[1]).Add(t[2]).Scale(1.0 / 3)
				points = append(points, witnessPoint{at: at, side: k, facet: f, far: max(at.Sub(s[0]).Len(), at.Sub(s[1]).Len())})
			}
		}
		if pair[0].err != nil || pair[1].err != nil {
			return math.Inf(1)
		}
		if pair[0].spend(witnessSortWork * len(points)); pair[0].err != nil {
			return math.Inf(1)
		}
		slices.SortFunc(points, func(x, y witnessPoint) int {
			return cmp.Or(cmp.Compare(x.far, y.far), cmp.Compare(x.side, y.side), cmp.Compare(x.facet, y.facet),
				cmp.Compare(x.at.X, y.at.X), cmp.Compare(x.at.Y, y.at.Y), cmp.Compare(x.at.Z, y.at.Z))
		})
		tries := 0
		for _, q := range points {
			if tries == maxWitnessTries {
				break
			}
			own, other := pair[q.side], pair[1-q.side]
			delta := own.bm.FacetBound[q.facet]
			// The point is a rounded mix of the facet's corners, so a point of the facet lies within slack of it.
			need := proofbound.AbsSumUpper(delta, slack)
			free := false
			if _, free = witnessClear(other, q.at, need, true); free {
				_, free = witnessClear(other, q.at, need, false)
			}
			if other.err != nil {
				return math.Inf(1)
			}
			if !free {
				continue
			}
			tries++
			without := other.op == OpUnion || other.op == OpCut && q.side == 0
			if !other.holds(q.at, without) {
				if other.err != nil {
					return math.Inf(1)
				}
				continue
			}
			return proofbound.AbsSumUpper(proofbound.ProductUpper(q.far, 1+0x1p-40), around, delta, 2*slack)
		}
		if pair[0].err != nil || pair[1].err != nil || !(reach < whole) {
			return math.Inf(1)
		}
	}
}
