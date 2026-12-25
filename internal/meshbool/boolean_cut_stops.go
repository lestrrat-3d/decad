package meshbool

import (
	"math"
	"math/big"
)

// cutStops chooses the stop lines (cutStop) of the facets one operand's keep
// side cuts: it holds the float box of the other operand, whose vertices are
// floats, so the box is exact.
type cutStops struct {
	lo, hi [3]float64
	// strips holds the pairs findStrips made, by their first facet.
	strips map[int]cutStrip
}

// stopThin is how many times wider than the facet the other operand's box
// must be for the facet to get stop lines. A contact then runs over many such
// facets side by side and leaves a needle on each; over a few wide facets the
// stop lines would add more facets than the needles cost later cuts. Limits
// from 1 to 8 gave the same facets on nearly every chain measured, so the limit
// is in the middle. A limit of 16 or more left the needles of a coarsely
// chorded wall. At 64 one shaft read as touching itself in Verify, which takes
// corners within their position bounds of each other as one: stop lines then
// fell on old needles, and not on the wall facets those needles came from.
const stopThin = 4

// newCutStops returns the chooser for the facets cut against other, or nil
// when nothing is cut.
func newCutStops(other *BoolMesh, cut int) *cutStops {
	if cut == 0 || len(other.Verts) == 0 {
		return nil
	}
	s := &cutStops{}
	for k := range 3 {
		s.lo[k], s.hi[k] = math.Inf(1), math.Inf(-1)
	}
	for _, v := range other.Verts {
		for k, x := range [3]float64{v.X, v.Y, v.Z} {
			s.lo[k], s.hi[k] = math.Min(s.lo[k], x), math.Max(s.hi[k], x)
		}
	}
	return s
}

// of returns the stop lines of facet i of m, or nil when it gets none.
//
// A facet gets them when it is thin against the other operand's box
// (stopThin) and runs, along the axis it is longest on, past that box by more
// than the box's own extent there.
// The lines stand a quarter of that extent outside the box. Every facet cut
// by one operand reads the same box, so two facets that share an edge and
// choose the same axis put the same exact points on it; where they do not,
// the stitch's edge scan splits the neighbour at the exact point.
func (s *cutStops) of(m *BoolMesh, i int) *cutStop {
	if s == nil {
		return nil
	}
	t := m.Tris[i]
	a, b, c := m.Verts[t[0]], m.Verts[t[1]], m.Verts[t[2]]
	lo := [3]float64{min(a.X, b.X, c.X), min(a.Y, b.Y, c.Y), min(a.Z, b.Z, c.Z)}
	hi := [3]float64{max(a.X, b.X, c.X), max(a.Y, b.Y, c.Y), max(a.Z, b.Z, c.Z)}
	axis := 0
	for k := 1; k < 3; k++ {
		if hi[k]-lo[k] > hi[axis]-lo[axis] {
			axis = k
		}
	}
	long := hi[axis] - lo[axis]
	span := s.hi[axis] - s.lo[axis]
	if !(span > 0) || math.IsInf(span, 0) {
		return nil
	}
	// Twice the area over the length is the width.
	if area2 := b.Sub(a).Cross(c.Sub(a)).Len(); !(span*long >= stopThin*area2) {
		return nil
	}
	below, above := s.lo[axis]-span/4, s.hi[axis]+span/4
	stop := &cutStop{Axis: axis}
	if below < s.lo[axis] && lo[axis] < below-span {
		stop.Lo = new(big.Rat).SetFloat64(below)
	}
	if above > s.hi[axis] && hi[axis] > above+span {
		stop.Hi = new(big.Rat).SetFloat64(above)
	}
	if stop.Lo == nil && stop.Hi == nil {
		return nil
	}
	return stop
}
