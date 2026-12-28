package rimbevel

import (
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// tally sums what the cells of a mesh depart from the true surface. round bounds how far each held vertex lies from the
// station it stands for.
type tally struct {
	m     *Mesh
	round float64
	strip float64 // the area between the caps' true borders and their held polygons
}

// cell charges one quad of a wall or a bevel. v names its corners: the lower ring's two, then the upper ring's two.
// bendLo and bendHi bound the second derivatives of the two curves over the cell.
//
// A curve P over unit time with |P”| at most b lies within b/8 of its chord at the same time, and |P' - chord| is at
// most b/2. With the held corners in place of the true stations, the first grows by round. That moves the ruled surface
// of the two curves onto the bilinear patch of the held corners. diagonalGap carries the patch onto the two triangles.
func (t *tally) cell(v [4]int, bendLo, bendHi float64, atStart, atEnd bool) error {
	a, b, c, d := t.m.Verts[v[0]], t.m.Verts[v[1]], t.m.Verts[v[2]], t.m.Verts[v[3]]
	gap := diagonalGap(a, b, c, d)
	if !convexAcross(a, b, d, c) {
		return declined("a cell of the bevel folds over itself")
	}
	curve := max(bendLo, bendHi) / 8
	matched := proofbound.AbsSumUpper(curve, t.round)
	t.m.Bound = max(t.m.Bound, proofbound.AbsSumUpper(matched, gap))

	speedLo := proofbound.AbsSumUpper(proofbound.CellSpanUpper(a, b), bendLo/2, 2*t.round)
	speedHi := proofbound.AbsSumUpper(proofbound.CellSpanUpper(c, d), bendHi/2, 2*t.round)
	allows := proofbound.CellAllowsOf(a, b, c, d, speedLo, speedHi, matched)
	t.m.Volume = proofbound.AbsSumUpper(t.m.Volume, proofbound.ProductUpper(matched, allows.ChordCurveAreaUpper),
		allows.TwistVolumeAllow)
	t.m.Area = proofbound.AbsSumUpper(t.m.Area, allows.TwistAreaAllow,
		proofbound.CellChordCurveAreaAllow(a, b, c, d, speedLo, speedHi, curve,
			proofbound.ProductUpper(bendLo/2, bendLo/2), proofbound.ProductUpper(bendHi/2, bendHi/2)),
		proofbound.CellStationShiftAreaAllow(a, b, c, d, speedLo, speedHi, matched, t.round))
	// A cap ends on the curve and its held polygon on the chord. The strip between them is at most matched wide.
	if atStart {
		t.strip = proofbound.AbsSumUpper(t.strip, proofbound.ProductUpper(matched, speedLo))
	}
	if atEnd {
		t.strip = proofbound.AbsSumUpper(t.strip, proofbound.ProductUpper(matched, speedHi))
	}
	return nil
}

// finish charges the caps, whose held corners stand up to round off the true cap plane, and states the sums on the mesh.
// A cap's facets sweep at most round times their area as they move into the plane, and the wall's edge beside it sweeps
// at most round times the strip.
func (t *tally) finish(caps int) error {
	t.m.Area = proofbound.AbsSumUpper(t.m.Area, t.strip)
	swept := t.strip
	for i, tri := range t.m.Tris {
		if t.m.Face[i] != caps && t.m.Face[i] != caps+1 {
			continue
		}
		a, b, c := t.m.Verts[tri[0]], t.m.Verts[tri[1]], t.m.Verts[tri[2]]
		swept = proofbound.AbsSumUpper(swept, proofbound.PerturbedTriangleAreaUpper(a, b, c, t.round))
		t.m.Area = proofbound.AbsSumUpper(t.m.Area, proofbound.PerturbedTriangleAreaAllow(a, b, c, t.round))
	}
	t.m.Volume = proofbound.AbsSumUpper(t.m.Volume, proofbound.SweptVolumeAllow(t.round, swept))
	if proofbound.IsNonFinite(t.m.Bound + t.m.Volume + t.m.Area) {
		return declined("a cell has no finite bound")
	}
	return nil
}

// unfolded proves that the ruled bevel over one cell never turns back, seen along the prism's axis. The outline runs over
// the cell from a0 to a1, the offset from b0 to b1, and bendA and bendB bound their second derivatives.
//
// The bevel's point at fraction r of ruling s is (1-r)A(s) + rB(s). Its two derivatives have the cross product
// ((1-r)A' + rB') x (B - A), which is linear in r, so it is positive where A' x (B-A) and B' x (B-A) both are. Over the
// cell A' lies within bendA/2 of a1 - a0, and B - A within (bendA + bendB)/8 of the segment from b0 - a0 to b1 - a1.
//
// Where every cell passes, no point of the plane has two points of the bevel over it. A map with a positive cross product
// covers a point as often as the outline winds about it more than the offset does. Both are simple loops and the offset
// lies inside (Input), so that is once between them and never elsewhere. Hence every section of the bevel is a simple
// loop, and bevels, walls and caps bound one solid.
func unfolded(a0, a1, b0, b1 point, bendA, bendB float64) bool {
	near := func(p point, by float64) point {
		w := interval{Lo: -intervaljet.Up(by), Hi: intervaljet.Up(by)}
		return point{p[0].Add(w), p[1].Add(w)}
	}
	from, to := b0.sub(a0), b1.sub(a1)
	rule := near(point{from[0].Hull(to[0]), from[1].Hull(to[1])}, (bendA+bendB)/8)
	for _, run := range [2]point{near(a1.sub(a0), bendA/2), near(b1.sub(b0), bendB/2)} {
		if !(run[0].Mul(rule[1]).Sub(run[1].Mul(rule[0])).Lo > 0) {
			return false
		}
	}
	return true
}

func points3(v r3.Vec) [3]interval {
	return [3]interval{intervaljet.Point(v.X), intervaljet.Point(v.Y), intervaljet.Point(v.Z)}
}

func minus3(a, b r3.Vec) [3]interval {
	x, y := points3(a), points3(b)
	return [3]interval{x[0].Sub(y[0]), x[1].Sub(y[1]), x[2].Sub(y[2])}
}

// diagonalGap bounds the distance, either way, between the bilinear patch on corners a, b (lower) and c, d (upper) and
// its two triangles on the diagonal a-d. It holds where convexAcross does.
//
// Take the unit normal n of both diagonals, a-d and b-c. Along n each diagonal has one height, and both surfaces lie
// between the two heights. Seen along n, both surfaces cover the same quad: the patch because its sides are straight and
// the quad is convex, the triangles because they tile it. So each point of one has a point of the other straight above
// or below it, no farther than the heights are apart, which is |(b - a)·n|.
func diagonalGap(a, b, c, d r3.Vec) float64 {
	n := intervaljet.Cross3V(minus3(d, a), minus3(c, b))
	size, ok := intervaljet.Dot3V(n, n).Sqrt()
	if !ok || !(size.Lo > 0) {
		return math.Inf(1)
	}
	gap, ok := intervaljet.Dot3V(minus3(b, a), n).Div(size)
	if !ok {
		return math.Inf(1)
	}
	return gap.Abs()
}

// convexAcross reports that the quad p, q, r, s, in that cyclic order, is strictly convex seen along the common normal of
// its two diagonals p-r and q-s. False also means the test cannot tell.
func convexAcross(p, q, r, s r3.Vec) bool {
	n := intervaljet.Cross3V(minus3(r, p), minus3(s, q))
	sign := 0
	quad := [4]r3.Vec{p, q, r, s}
	for i := range quad {
		u, v, w := quad[i], quad[(i+1)%4], quad[(i+2)%4]
		turn := intervaljet.Dot3V(intervaljet.Cross3V(minus3(v, u), minus3(w, v)), n)
		switch {
		case turn.Lo > 0 && sign >= 0:
			sign = 1
		case turn.Hi < 0 && sign <= 0:
			sign = -1
		default:
			return false
		}
	}
	return true
}
