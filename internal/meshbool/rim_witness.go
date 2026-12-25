package meshbool

import (
	"cmp"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

const (
	// maxWitnessParts bounds how many parts witnessBound reads one edge in, maxWitnessGrid how finely it lays points over
	// one facet, and maxWitnessTries how many points of one part it tests.
	maxWitnessParts = 64
	maxWitnessGrid  = 12
	maxWitnessTries = 48
)

// witnessBound bounds how far apart the held and the true boundary lie within the edge's radius of it, from one point per
// part of the edge that both boundaries are known to pass near (agent-docs/faceted-vertex-bounds-design.md §3.2.5, "Witness
// reading"). It needs no reading of the faces in the window, so it answers where the windows of the other readings hold
// too many of them. It is +Inf where it finds no such point.
func witnessBound(pair [2]*cornerMesh, ask creaseAsk) float64 {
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
	far   float64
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
	for _, wide := range [3]float64{3, 8, 24} {
		reach := proofbound.AbsSumUpper(half, wide*step)
		var points []witnessPoint
		for k, m := range pair {
			facets := m.near(mid, reach)
			if m.spend(rimCornerWork * len(facets)); m.err != nil {
				return math.Inf(1)
			}
			for _, f := range facets {
				points = appendWitnessPoints(points, m, k, f, s, mid, reach, step)
			}
		}
		slices.SortFunc(points, func(x, y witnessPoint) int {
			return cmp.Or(cmp.Compare(x.far, y.far), cmp.Compare(x.side, y.side), cmp.Compare(x.facet, y.facet),
				cmp.Compare(x.at.X, y.at.X), cmp.Compare(x.at.Y, y.at.Y), cmp.Compare(x.at.Z, y.at.Z))
		})
		tries := 0
		// Around a point on the wrong side of the other operand its facet mostly lies there too, so the points beside it wait.
		wrong := map[[2]int][]r3.Vec{}
		for _, q := range points {
			if tries == maxWitnessTries {
				break
			}
			if slices.ContainsFunc(wrong[[2]int{q.side, q.facet}], func(w r3.Vec) bool { return w.Sub(q.at).Len() < 2*step }) {
				continue
			}
			own, other := pair[q.side], pair[1-q.side]
			delta := own.bm.FacetBound[q.facet]
			// The point is a rounded mix of the facet's corners, so a point of the facet lies within slack of it.
			need := proofbound.AbsSumUpper(delta, slack)
			if !witnessClear(other, q.at, need, true) {
				continue
			}
			if !witnessClear(other, q.at, need, false) {
				continue
			}
			tries++
			without := other.op == OpUnion || other.op == OpCut && q.side == 0
			if !other.holds(q.at, without) {
				if other.err != nil {
					return math.Inf(1)
				}
				wrong[[2]int{q.side, q.facet}] = append(wrong[[2]int{q.side, q.facet}], q.at)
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

// appendWitnessPoints lays points over facet f of m, about step apart, and appends those within reach of mid.
func appendWitnessPoints(points []witnessPoint, m *cornerMesh, side, f int, s [2]r3.Vec, mid r3.Vec, reach, step float64) []witnessPoint {
	t := TriCorners(m.bm, f)
	longest := max(t[1].Sub(t[0]).Len(), t[2].Sub(t[1]).Len(), t[0].Sub(t[2]).Len())
	n := 1
	if longest > step {
		n = int(min(maxWitnessGrid, math.Ceil(longest/step)))
	}
	// Points on the facet's rim lie on its neighbours too, and seldom clear of anything. The grid keeps off it.
	for i := range n {
		for j := range n - i {
			for _, shift := range [2]float64{1, 2} {
				if shift == 2 && j == n-i-1 {
					continue
				}
				u, v := (float64(i)+shift/3)/float64(n), (float64(j)+shift/3)/float64(n)
				at := t[0].Scale(1 - u - v).Add(t[1].Scale(u)).Add(t[2].Scale(v))
				if at.Sub(mid).Len() > reach {
					continue
				}
				points = append(points, witnessPoint{at: at, side: side, facet: f, far: max(at.Sub(s[0]).Len(), at.Sub(s[1]).Len())})
			}
		}
	}
	return points
}

// witnessClear reports that q lies farther than need from every facet of m, past the facet's own bound. quick answers
// from float distances, and may say no where the proof would say yes.
func witnessClear(m *cornerMesh, q r3.Vec, need float64, quick bool) bool {
	facets := m.boxesNear(q, need)
	if m.err != nil {
		return false
	}
	for _, g := range facets {
		t := TriCorners(m.bm, g)
		by := proofbound.AbsSumUpper(need, m.bm.FacetBound[g])
		if quick {
			if !(PointTriDistance(q, t) > by*(1+0x1p-20)) {
				return false
			}
			continue
		}
		if !pointTriDistanceExceeds(q, t, by) {
			return false
		}
	}
	return true
}
