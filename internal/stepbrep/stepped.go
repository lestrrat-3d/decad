package stepbrep

import (
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"
)

// steppedLimit caps a stepped wall's ring points, since cutting it costs their square.
const steppedLimit = 1 << 14

// stepped triangulates a cylinder wall whose one bound is made of straight lines along the axis and arcs across it at
// any heights, as a wall beside a keyway is. In the chart of angle and height every step of such a ring keeps one of
// the two. The ring is cut ear by ear, narrowest in angle first, and no triangle may be wider in angle than the widest
// step of an arc, so each lies on the cylinder within the chord tolerance the arcs were cut to. Only the ring's own
// points are used. A ring of any other shape, and one that cannot be cut so, is refused.
func stepped(f frame, ring []r3.Vec, angles []float64) ([][3]r3.Vec, error) {
	n := len(ring)
	if n > steppedLimit {
		return nil, fmt.Errorf("the wall's bound has more than %d points", steppedLimit)
	}
	u := slices.Clone(angles)
	z := make([]float64, n)
	for i, p := range ring {
		z[i] = p.Sub(f.o).Dot(f.z)
	}
	eps := 1e-7 * math.Max(1, slices.Max(z)-slices.Min(z))
	// Points that agree within rounding take one value, so that three on one line have no area exactly.
	snap(u, angleSnap)
	snap(z, eps)
	// The width is measured on the points' own angles, since the facets join the points themselves.
	width := 0.0
	for i := range n {
		j := (i + 1) % n
		switch {
		case u[i] == u[j]:
		case z[i] == z[j]:
			width = math.Max(width, math.Abs(angles[j]-angles[i]))
		default:
			return nil, fmt.Errorf("the wall is not bounded by arcs across its axis and lines along it")
		}
	}
	if !(width > 0 && width < math.Pi/2) {
		return nil, fmt.Errorf("the wall's arcs are not cut finely enough")
	}
	ears := newEars(f, ring, angles, u, z, width+angleSnap)
	out := make([][3]r3.Vec, 0, n-2)
	for range n - 2 {
		a, b, c, ok := ears.clip()
		if !ok {
			return nil, fmt.Errorf("the wall cannot be cut into triangles as narrow as its arcs' steps")
		}
		out = append(out, [3]r3.Vec{ring[a], ring[b], ring[c]})
	}
	return out, nil
}

// angleSnap is how far apart, in radians, two angles of one line along the axis may lie by rounding.
const angleSnap = 1e-9

// snap gives every run of values within eps of the run's first that first value.
func snap(v []float64, eps float64) {
	order := make([]int, len(v))
	for i := range order {
		order[i] = i
	}
	slices.SortFunc(order, func(a, b int) int {
		switch {
		case v[a] < v[b]:
			return -1
		case v[a] > v[b]:
			return 1
		}
		return 0
	})
	first := math.Inf(-1)
	for _, i := range order {
		if v[i]-first <= eps {
			v[i] = first
		} else {
			first = v[i]
		}
	}
}

// ears is a simple polygon in the chart being cut ear by ear.
type ears struct {
	f          frame
	ring       []r3.Vec
	angles     []float64 // the points' own angles
	u, z       []float64
	prev, next []int
	span       []float64 // the angle width of the ear at a point, +Inf when it is none
	width      float64
	turn       float64 // +1 when the polygon runs counter-clockwise, -1 otherwise
}

func newEars(f frame, ring []r3.Vec, angles, u, z []float64, width float64) *ears {
	n := len(u)
	e := &ears{f: f, ring: ring, angles: angles, u: u, z: z, prev: make([]int, n), next: make([]int, n), span: make([]float64, n), width: width, turn: 1}
	area := 0.0
	for i := range n {
		e.prev[i], e.next[i] = (i+n-1)%n, (i+1)%n
		j := (i + 1) % n
		area += (u[i]-u[0])*(z[j]-z[0]) - (u[j]-u[0])*(z[i]-z[0])
	}
	if area < 0 {
		e.turn = -1
	}
	for i := range n {
		e.update(i)
	}
	return e
}

// side is positive when c lies to the polygon's inner side of a→b.
func (e *ears) side(a, b, c int) float64 {
	return e.turn * ((e.u[b]-e.u[a])*(e.z[c]-e.z[a]) - (e.z[b]-e.z[a])*(e.u[c]-e.u[a]))
}

// faces reports that the triangle abc lies the same way round on the cylinder as it does in the chart. A thin one in
// the chart need not, since its chords are not the chart's straight lines: its normal would then point the other way
// and the facets would fold. The radial part of the normal is linear over the triangle, so its corners answer for all
// of it, and each must clear facingSlack of the edges' lengths, far above the rounding of the products.
func (e *ears) faces(a, b, c int) bool {
	first, second := e.ring[b].Sub(e.ring[a]), e.ring[c].Sub(e.ring[a])
	normal := first.Cross(second)
	for _, i := range [3]int{a, b, c} {
		radial := e.ring[i].Sub(e.f.o)
		radial = radial.Sub(e.f.z.Scale(radial.Dot(e.f.z)))
		if !(e.turn*normal.Dot(radial) > facingSlack*first.Len()*second.Len()*radial.Len()) {
			return false
		}
	}
	return true
}

// facingSlack is how far a facet's normal, as a part of its edges' lengths, must stand from tangent to the cylinder.
const facingSlack = 1e-9

// update rereads whether b is an ear: a convex corner whose triangle is narrow enough, faces the cylinder's way and
// holds no other point.
func (e *ears) update(b int) {
	a, c := e.prev[b], e.next[b]
	e.span[b] = math.Inf(1)
	span := max(e.angles[a], e.angles[b], e.angles[c]) - min(e.angles[a], e.angles[b], e.angles[c])
	if span > e.width || e.side(a, b, c) <= 0 || !e.faces(a, b, c) {
		return
	}
	for p := e.next[c]; p != a; p = e.next[p] {
		if e.side(a, b, p) >= 0 && e.side(b, c, p) >= 0 && e.side(c, a, p) >= 0 {
			return
		}
	}
	e.span[b] = span
}

// clip cuts off the narrowest ear and returns its corners. A removed point's span stays +Inf.
func (e *ears) clip() (int, int, int, bool) {
	best := 0
	for i, s := range e.span {
		if s < e.span[best] {
			best = i
		}
	}
	if math.IsInf(e.span[best], 1) {
		return 0, 0, 0, false
	}
	a, c := e.prev[best], e.next[best]
	e.next[a], e.prev[c] = c, a
	e.span[best] = math.Inf(1)
	e.update(a)
	e.update(c)
	return a, best, c, true
}
