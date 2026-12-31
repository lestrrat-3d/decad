package stepbrep

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
)

// Another kernel cuts a sphere face open along a seam: the face's one loop walks an arc from the rim into the face and
// walks it straight back. The arc bounds nothing, so a cap with such a seam is the cap its rim states. It is looked for
// only after the loop as written has been refused.

// cutSeam finds the seam in a sphere cap's loop. edges[at] walks it out and the next edge, cyclically, walks it back.
// The edge is an arc, the other edges, rim, are arcs of one circle that go once round it from where the seam starts, so
// no other edge of the loop can be the seam's again. Every edge of the loop ends at the vertex the next one starts at:
// the same VERTEX_POINT, since a distance cannot tell a join from a short gap. Each reader holds every edge of the face
// to the sphere, the seam with them.
func cutSeam(edges []walkedEdge, radius float64) (at int, rim []int, ok bool) {
	n := len(edges)
	eps := 1e-7 * math.Max(1, radius)
	at = -1
	for i, out := range edges {
		next := edges[(i+1)%n]
		if out.to == 0 || out.to != next.from {
			return 0, nil, false
		}
		if out.id == next.id && out.circle != nil && out.from != out.to {
			at = i
		}
	}
	if at < 0 || n < 3 {
		return 0, nil, false
	}
	for k := 2; k < n; k++ {
		rim = append(rim, (at+k)%n)
	}
	first := edges[rim[0]].circle
	for _, i := range rim {
		c := edges[i].circle
		if c == nil || c.f.o.Sub(first.f.o).Len() > eps || math.Abs(c.radius-first.radius) > eps ||
			c.f.z.Cross(first.f.z).Len() > 1e-7 {
			return 0, nil, false
		}
	}
	if !onceRound(edges, rim) {
		return 0, nil, false
	}
	return at, rim, true
}

// onceRound reports whether the arcs of one circle named by rim, which meet end to start, all run the same way round
// and make one turn: no part walked back and no second turn.
func onceRound(edges []walkedEdge, rim []int) bool {
	axis := edges[rim[0]].circle.f.z
	turn := 0.0
	for _, i := range rim {
		e := edges[i]
		sweep := e.sweep * math.Copysign(1, e.circle.f.z.Dot(axis))
		if sweep == 0 || sweep*turn < 0 {
			return false
		}
		turn += sweep
	}
	return math.Abs(turn) > math.Pi && math.Abs(turn) < 3*math.Pi
}

// seamEntersCap reports whether a seam that starts on the rim runs into the cap and stays there. The cap is the side of
// the rim's plane, through origin, that axis points to. Along the arc the height over that plane is a sinusoid that is
// zero at the start, so an arc that starts upward and ends above the plane never crosses it: an arc with two ends is
// less than a turn.
func seamEntersCap(seam walkedEdge, origin, axis r3.Vec, radius float64) bool {
	eps := 1e-7 * math.Max(1, radius)
	start, end := seam.points[0], seam.points[len(seam.points)-1]
	heading := seam.circle.f.z.Cross(start.Sub(seam.circle.f.o)).Scale(math.Copysign(1, seam.sweep))
	return heading.Dot(axis) > eps && end.Sub(origin).Dot(axis) > eps
}

// seamlessRing is the rim of a cap whose loop holds a seam into the side of the rim axis points to, as one ring of
// points in walk order.
func (r *reader) seamlessRing(surface stepread.Entity, edges []walkedEdge, axis r3.Vec) ([]r3.Vec, bool) {
	_, radius, err := r.sphereOf(surface)
	if err != nil {
		return nil, false
	}
	at, rim, ok := cutSeam(edges, radius)
	if !ok || !seamEntersCap(edges[at], edges[rim[0]].circle.f.o, axis, radius) {
		return nil, false
	}
	var ring []r3.Vec
	for _, i := range rim {
		ring = append(ring, edges[i].points[:len(edges[i].points)-1]...)
	}
	if r.seams == nil {
		r.seams = map[int]bool{}
	}
	r.seams[edges[at].id] = true
	return ring, true
}
