// Package jointcheck holds the plain-data readings the structural joint check
// of agent-docs/parts-design.md §7.2 is built from: box gaps, interval
// verdicts, line comparisons and the overlap witness of two planar faces. It
// touches no body.
package jointcheck

import (
	"math"

	"github.com/lestrrat-3d/r3"
)

// Box is an axis-aligned box.
type Box struct{ Min, Max r3.Vec }

// Grow returns b grown by g on every side.
func (b Box) Grow(g float64) Box {
	d := r3.Vec{X: g, Y: g, Z: g}
	return Box{Min: b.Min.Sub(d), Max: b.Max.Add(d)}
}

// Enclose is b grown by g on every side with each end rounded outward, so it
// holds every point within g of b. A g that is not positive leaves b as it is.
func (b Box) Enclose(g float64) Box {
	if !(g > 0) {
		return b
	}
	down := func(v float64) float64 { return math.Nextafter(v-g, math.Inf(-1)) }
	up := func(v float64) float64 { return math.Nextafter(v+g, math.Inf(1)) }
	return Box{
		Min: r3.Vec{X: down(b.Min.X), Y: down(b.Min.Y), Z: down(b.Min.Z)},
		Max: r3.Vec{X: up(b.Max.X), Y: up(b.Max.Y), Z: up(b.Max.Z)},
	}
}

// Meets reports whether two boxes touch or overlap.
func (b Box) Meets(o Box) bool {
	return b.Min.X <= o.Max.X && o.Min.X <= b.Max.X &&
		b.Min.Y <= o.Max.Y && o.Min.Y <= b.Max.Y &&
		b.Min.Z <= o.Max.Z && o.Min.Z <= b.Max.Z
}

// Overlap returns the box two boxes share, and false when they do not meet.
func (b Box) Overlap(o Box) (Box, bool) {
	if !b.Meets(o) {
		return Box{}, false
	}
	return Box{
		Min: r3.Vec{X: math.Max(b.Min.X, o.Min.X), Y: math.Max(b.Min.Y, o.Min.Y), Z: math.Max(b.Min.Z, o.Min.Z)},
		Max: r3.Vec{X: math.Min(b.Max.X, o.Max.X), Y: math.Min(b.Max.Y, o.Max.Y), Z: math.Min(b.Max.Z, o.Max.Z)},
	}, true
}

// GapLow is the lower end of the gap between two bodies lying inside boxes a and
// b: the greatest separation along one axis, less slack (the boxes' bounds),
// and zero when the boxes meet. It is sound because a body lies inside its box.
func GapLow(a, b Box, slack float64) float64 {
	gap := math.Max(0, math.Max(
		math.Max(a.Min.X-b.Max.X, b.Min.X-a.Max.X),
		math.Max(math.Max(a.Min.Y-b.Max.Y, b.Min.Y-a.Max.Y), math.Max(a.Min.Z-b.Max.Z, b.Min.Z-a.Max.Z))))
	return math.Max(0, gap-slack)
}

// GapHigh is the largest distance between any point of box a and any point of
// box b: an upper end of the gap between two bodies only when their points are
// unknown. It rounds to nearest; GapHighUp is the reading for boxes with a bound.
func GapHigh(a, b Box) float64 {
	far := func(lo1, hi1, lo2, hi2 float64) float64 { return math.Max(math.Abs(hi1-lo2), math.Abs(hi2-lo1)) }
	return math.Sqrt(math.Pow(far(a.Min.X, a.Max.X, b.Min.X, b.Max.X), 2) +
		math.Pow(far(a.Min.Y, a.Max.Y, b.Min.Y, b.Max.Y), 2) + math.Pow(far(a.Min.Z, a.Max.Z, b.Min.Z, b.Max.Z), 2))
}

// residualFloor keeps math.FMA's residual trustworthy: the error of a product under it can itself round to zero.
const residualFloor = 0x1p-960

// GapHighUp is GapHigh with every step rounded up; a step that is exact keeps
// its value, except a square or root too small to tell, which takes the next float up.
func GapHighUp(a, b Box) float64 {
	far := func(lo1, hi1, lo2, hi2 float64) float64 { return math.Max(addUp(hi1, -lo2), addUp(hi2, -lo1)) }
	square := func(x float64) float64 {
		p := float64(x * x)
		if x != 0 && p < residualFloor {
			return math.Nextafter(p, math.Inf(1))
		}
		return up(p, math.FMA(x, x, -p))
	}
	sum := addUp(addUp(square(far(a.Min.X, a.Max.X, b.Min.X, b.Max.X)), square(far(a.Min.Y, a.Max.Y, b.Min.Y, b.Max.Y))),
		square(far(a.Min.Z, a.Max.Z, b.Min.Z, b.Max.Z)))
	root := math.Sqrt(sum)
	if sum != 0 && sum < residualFloor {
		return math.Nextafter(root, math.Inf(1))
	}
	return up(root, -math.FMA(root, root, -sum))
}

// GapLowDown is GapLow for two boxes with bounds ba and bb, every step rounded
// down; a step that is exact keeps its value. It is 0 where computing a
// separation overflows a float.
func GapLowDown(a, b Box, ba, bb float64) float64 {
	apart := func(x, y float64) float64 { return -addUp(y, -x) } // x - y, rounded down
	sep := math.Max(
		math.Max(apart(a.Min.X, b.Max.X), apart(b.Min.X, a.Max.X)),
		math.Max(math.Max(apart(a.Min.Y, b.Max.Y), apart(b.Min.Y, a.Max.Y)),
			math.Max(apart(a.Min.Z, b.Max.Z), apart(b.Min.Z, a.Max.Z))))
	// A difference that overflows leaves no rounding to read, so it proves nothing.
	if math.IsInf(sep, 1) {
		return 0
	}
	return math.Max(0, apart(math.Max(0, sep), addUp(ba, bb)))
}

// HalfWidth is the half-width that puts both lo and hi within it of mid. It is
// (hi-lo)/2 where that already does.
func HalfWidth(lo, mid, hi float64) float64 {
	return math.Max((hi-lo)/2, math.Max(addUp(mid, -lo), addUp(hi, -mid)))
}

// up is the float at or above the value whose nearest float is s and whose
// rounding left err of it out.
func up(s, err float64) float64 {
	if err > 0 {
		return math.Nextafter(s, math.Inf(1))
	}
	return s
}

// addUp is a+b rounded up, the exact sum's error read by the two-sum.
func addUp(a, b float64) float64 {
	s := a + b
	bv := s - a
	av := s - bv
	return up(s, (a-av)+(b-bv))
}

// PointDistance is the distance from p to the box: zero inside it.
func (b Box) PointDistance(p r3.Vec) float64 {
	d := func(v, lo, hi float64) float64 { return math.Max(0, math.Max(lo-v, v-hi)) }
	return math.Sqrt(math.Pow(d(p.X, b.Min.X, b.Max.X), 2) + math.Pow(d(p.Y, b.Min.Y, b.Max.Y), 2) +
		math.Pow(d(p.Z, b.Min.Z, b.Max.Z), 2))
}

// Verdict is how a reading with a bound stands against an allowed interval.
type Verdict int

const (
	Inside   Verdict = iota // the whole reading lies inside the interval
	Outside                 // the whole reading lies outside it
	Straddle                // the reading crosses an end of the interval
)

// Within judges the reading [m − b, m + b] against [lo, hi] (G4).
func Within(m, b, lo, hi float64) Verdict {
	switch {
	case m-b >= lo && m+b <= hi:
		return Inside
	case m+b < lo || m-b > hi:
		return Outside
	}
	return Straddle
}

// Line is a point and a unit direction.
type Line struct{ Point, Dir r3.Vec }

// LineOffset returns the angle in radians between two lines' directions, taken
// as undirected, and the distance between them measured from l's point to m's
// line.
func LineOffset(l, m Line) (float64, float64) {
	c := math.Abs(l.Dir.Dot(m.Dir))
	angle := math.Acos(math.Min(1, c))
	d := l.Point.Sub(m.Point).Cross(m.Dir).Len()
	return angle, d
}

// OverlapWitness looks for proof that two planar faces, given as mesh triangles,
// share area. n is the plane's unit normal; a witness is the centroid of a
// triangle of one face that lies inside a triangle of the other in projection
// onto the plane, farther than margin from that triangle's edges, tried both
// ways round. It reports the witness point (on the first face's plane) and
// whether one was found. Finding none proves nothing.
func OverlapWitness(a, b [][3]r3.Vec, n r3.Vec, margin float64) (r3.Vec, bool) {
	eu, ev := planeBasis(n)
	if p, ok := centroidInside(a, b, eu, ev, margin); ok {
		return p, true
	}
	return centroidInside(b, a, eu, ev, margin)
}

func planeBasis(n r3.Vec) (r3.Vec, r3.Vec) {
	ref := r3.Vec{X: 1}
	if math.Abs(n.X) > 0.9 {
		ref = r3.Vec{Y: 1}
	}
	eu, _ := n.Cross(ref).Normalize()
	return eu, n.Cross(eu)
}

type tri2 struct {
	p          [3][2]float64
	minU, maxU float64
	minV, maxV float64
}

func project(ts [][3]r3.Vec, eu, ev r3.Vec) []tri2 {
	out := make([]tri2, 0, len(ts))
	for _, t := range ts {
		var q tri2
		q.minU, q.minV = math.Inf(1), math.Inf(1)
		q.maxU, q.maxV = math.Inf(-1), math.Inf(-1)
		for i, v := range t {
			u, w := v.Dot(eu), v.Dot(ev)
			q.p[i] = [2]float64{u, w}
			q.minU, q.maxU = math.Min(q.minU, u), math.Max(q.maxU, u)
			q.minV, q.maxV = math.Min(q.minV, w), math.Max(q.maxV, w)
		}
		out = append(out, q)
	}
	return out
}

func centroidInside(a, b [][3]r3.Vec, eu, ev r3.Vec, margin float64) (r3.Vec, bool) {
	pa, pb := project(a, eu, ev), project(b, eu, ev)
	for i, t := range pa {
		cu := (t.p[0][0] + t.p[1][0] + t.p[2][0]) / 3
		cv := (t.p[0][1] + t.p[1][1] + t.p[2][1]) / 3
		for _, o := range pb {
			if cu < o.minU+margin || cu > o.maxU-margin || cv < o.minV+margin || cv > o.maxV-margin {
				continue
			}
			if insideBy(o, cu, cv, margin) {
				c := a[i][0].Add(a[i][1]).Add(a[i][2]).Scale(1.0 / 3)
				return c, true
			}
		}
	}
	return r3.Vec{}, false
}

// insideBy reports whether (u, v) lies inside triangle t, farther than margin
// from each edge.
func insideBy(t tri2, u, v, margin float64) bool {
	sign := 0.0
	for i := range 3 {
		a, b := t.p[i], t.p[(i+1)%3]
		ex, ey := b[0]-a[0], b[1]-a[1]
		length := math.Hypot(ex, ey)
		if length == 0 {
			return false
		}
		d := (ex*(v-a[1]) - ey*(u-a[0])) / length // signed distance from the edge's line
		if sign == 0 {
			sign = math.Copysign(1, d)
			if d == 0 {
				return false
			}
		}
		if d*sign <= margin {
			return false
		}
	}
	return true
}
