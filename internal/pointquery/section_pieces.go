package pointquery

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
)

// This file encloses the least distance between two pieces of outlines. That distance is reached at an end of one piece,
// where the two meet, or where the line between the two points is square to both pieces.

// outlineDistance encloses the least distance found so far.
type outlineDistance struct{ lo, hi float64 }

// reach is whether a candidate point lies on its piece.
type reach int

const (
	offPiece reach = iota
	mayLie
	onPiece
)

// take adds a candidate. d is the distance between two points of the supporting line or circle, and counts toward the
// upper end only where both certainly lie on their pieces.
func (o *outlineDistance) take(d intervaljet.Interval, on reach) {
	if on == offPiece {
		return
	}
	o.lo = min(o.lo, max(0, d.Lo))
	if on == onPiece && d.FiniteOrdered() {
		o.hi = min(o.hi, d.Hi)
	}
}

// unread leaves the pair unproven.
func (o *outlineDistance) unread() { o.lo = 0 }

// takeEnd adds the distance of an end of one piece from the other piece.
func (o *outlineDistance) takeEnd(end nearPoint, to outlinePiece) {
	var d pieceDistance
	switch {
	case to.line:
		d = end.toSegment(*to.a.near, *to.b.near)
	case to.full:
		d = end.toCircle(to.arc.disk)
	default:
		d = end.toArc(to.arc)
	}
	low, ok := intervaljet.Point(max(0, d.least)).Sqrt()
	if !ok {
		o.unread()
		return
	}
	o.lo = min(o.lo, low.Lo)
	if high, ok := d.square.Sqrt(); ok && high.FiniteOrdered() {
		o.hi = min(o.hi, high.Hi)
	}
}

func (p outlinePiece) ends() []nearPoint {
	switch {
	case p.line:
		return []nearPoint{*p.a.near, *p.b.near}
	case p.full:
		return nil
	}
	return []nearPoint{*p.arc.start.near, *p.arc.end.near}
}

// box encloses the piece, an arc by its whole circle.
func (p outlinePiece) box() (u, v intervaljet.Interval) {
	if p.line {
		return between(p.a.near.u, p.b.near.u), between(p.a.near.v, p.b.near.v)
	}
	r := intervaljet.Interval{Lo: -p.radius.Hi, Hi: p.radius.Hi}
	return p.arc.center.near.u.Add(r), p.arc.center.near.v.Add(r)
}

func between(a, b intervaljet.Interval) intervaljet.Interval {
	return intervaljet.Interval{Lo: min(a.Lo, b.Lo), Hi: max(a.Hi, b.Hi)}
}

func (o *outlineDistance) pieces(p, q outlinePiece) {
	pu, pv := p.box()
	qu, qv := q.box()
	du, dv := max(0, pu.Lo-qu.Hi, qu.Lo-pu.Hi), max(0, pv.Lo-qv.Hi, qv.Lo-pv.Hi)
	// Boxes farther apart than a distance already found hold nothing nearer.
	if math.Hypot(du, dv)*(1-0x1p-40) > o.hi {
		return
	}
	pair := outlineDistance{lo: math.Inf(1), hi: o.hi}
	for _, end := range p.ends() {
		pair.takeEnd(end, q)
	}
	for _, end := range q.ends() {
		pair.takeEnd(end, p)
	}
	switch {
	case p.line && q.line:
		if du == 0 && dv == 0 {
			pair.crossing(p, q)
		}
	case p.line:
		pair.lineArc(p, q)
	case q.line:
		pair.lineArc(q, p)
	default:
		pair.arcArc(p, q)
	}
	// The interval boxes contain the whole pieces. Even when an endpoint
	// projection is inconclusive, their separation still bounds this pair.
	boxLower := max(0, intervaljet.Down(du), intervaljet.Down(dv))
	if boxLower > pair.lo {
		pair.lo = boxLower
	}
	o.lo = min(o.lo, pair.lo)
	o.hi = pair.hi
}

// sideNear encloses (b − a) × (q − a).
func sideNear(a, b, q nearPoint) intervaljet.Interval {
	return b.u.Sub(a.u).Mul(q.v.Sub(a.v)).Sub(b.v.Sub(a.v).Mul(q.u.Sub(a.u)))
}

func sameSide(a, b intervaljet.Interval) bool {
	return (a.Lo > 0 && b.Lo > 0) || (a.Hi < 0 && b.Hi < 0)
}

// crossing marks two segments that may meet: neither lies wholly to one side of the other's line.
func (o *outlineDistance) crossing(p, q outlinePiece) {
	a, b, c, d := *p.a.near, *p.b.near, *q.a.near, *q.b.near
	if sameSide(sideNear(a, b, c), sideNear(a, b, d)) || sameSide(sideNear(c, d, a), sideNear(c, d, b)) {
		return
	}
	o.unread()
}

// onArc reports whether q, a point of p's circle, lies on p.
func (p outlinePiece) onArc(q nearPoint) reach {
	if p.full {
		return onPiece
	}
	side := sideNear(*p.arc.start.near, *p.arc.end.near, q)
	switch {
	case side.Hi < 0:
		return onPiece
	case side.Lo > 0:
		return offPiece
	}
	return mayLie
}

// within reports whether the parameter t of a segment lies in [0, 1].
func within(t intervaljet.Interval) reach {
	switch {
	case t.Lo >= 0 && t.Hi <= 1:
		return onPiece
	case t.Hi < 0 || t.Lo > 1:
		return offPiece
	}
	return mayLie
}

func apartness(a, b nearPoint) (intervaljet.Interval, bool) {
	return a.u.Sub(b.u).Sq().Add(a.v.Sub(b.v).Sq()).Sqrt()
}

// lineArc adds the candidates inside both a segment and an arc: along the normal through the center, and where they meet.
func (o *outlineDistance) lineArc(line, arc outlinePiece) {
	a, c := *line.a.near, *arc.arc.center.near
	du, dv := line.b.near.u.Sub(a.u), line.b.near.v.Sub(a.v)
	length := du.Sq().Add(dv.Sq())
	t, ok := c.u.Sub(a.u).Mul(du).Add(c.v.Sub(a.v).Mul(dv)).Div(length)
	if !ok {
		o.unread()
		return
	}
	foot := nearPoint{u: a.u.Add(du.Mul(t)), v: a.v.Add(dv.Mul(t))}
	height, ok := apartness(foot, c)
	if !ok {
		o.unread()
		return
	}
	if height.Hi >= arc.radius.Lo && within(t) != offPiece {
		u, v, known := unitDirection(foot.u.Sub(c.u), foot.v.Sub(c.v), height, arc.radius.Hi)
		if !known {
			o.unread()
			return
		}
		on := min(within(t), arc.onArc(nearPoint{u: c.u.Add(u.Mul(arc.radius)), v: c.v.Add(v.Mul(arc.radius))}))
		// The foot may lie on either side of the circle, so the difference is read without its sign.
		o.take(magnitude(height.Sub(arc.radius)), on)
	}
	rest := arc.radius.Sq().Sub(height.Sq())
	if rest.Hi < 0 {
		return
	}
	rest.Lo = max(0, rest.Lo)
	half, ok := rest.Sqrt()
	step, okStep := length.Sqrt()
	if ok && okStep {
		half, ok = half.Div(step)
	}
	if !ok || !okStep {
		o.unread()
		return
	}
	for _, at := range []intervaljet.Interval{t.Sub(half), t.Add(half)} {
		meet := nearPoint{u: a.u.Add(du.Mul(at)), v: a.v.Add(dv.Mul(at))}
		if min(within(at), arc.onArc(meet)) != offPiece {
			o.unread()
		}
	}
}

// arcArc adds the candidates inside both arcs: along the line of the centers, where the arcs meet, and for one center the
// difference of the radii over the angles both arcs hold.
func (o *outlineDistance) arcArc(p, q outlinePiece) {
	c, d := *p.arc.center.near, *q.arc.center.near
	if p.arc.center.equal(q.arc.center) {
		difference := magnitude(p.radius.Sub(q.radius))
		if p.arc.radiusSquared.Cmp(q.arc.radiusSquared) == 0 {
			difference = intervaljet.Point(0)
		}
		o.take(difference, sharedAngle(p, q))
		return
	}
	gap, ok := apartness(c, d)
	if !ok || !(gap.Lo > 0) {
		o.unread()
		return
	}
	u, okU := d.u.Sub(c.u).Div(gap)
	v, okV := d.v.Sub(c.v).Div(gap)
	if !okU || !okV {
		o.unread()
		return
	}
	at := func(center nearPoint, along intervaljet.Interval) nearPoint {
		return nearPoint{u: center.u.Add(u.Mul(along)), v: center.v.Add(v.Mul(along))}
	}
	for _, r := range []intervaljet.Interval{p.radius, p.radius.Neg()} {
		for _, s := range []intervaljet.Interval{q.radius, q.radius.Neg()} {
			x, y := at(c, r), at(d, s)
			between, ok := apartness(x, y)
			if !ok {
				o.unread()
				return
			}
			o.take(between, min(p.onArc(x), q.onArc(y)))
		}
	}
	if gap.Lo > p.radius.Add(q.radius).Hi || gap.Hi < magnitude(p.radius.Sub(q.radius)).Lo {
		return
	}
	along, ok := gap.Sq().Add(p.radius.Sq()).Sub(q.radius.Sq()).Div(gap.Mul(intervaljet.Point(2)))
	if !ok {
		o.unread()
		return
	}
	rest := p.radius.Sq().Sub(along.Sq())
	rest.Lo, rest.Hi = max(0, rest.Lo), max(0, rest.Hi)
	height, ok := rest.Sqrt()
	if !ok {
		o.unread()
		return
	}
	mid := at(c, along)
	for _, h := range []intervaljet.Interval{height, height.Neg()} {
		meet := nearPoint{u: mid.u.Sub(v.Mul(h)), v: mid.v.Add(u.Mul(h))}
		if min(p.onArc(meet), q.onArc(meet)) != offPiece {
			o.unread()
		}
	}
}

// sharedAngle reports whether two arcs about one center hold a common direction: they do exactly where an end of one
// lies within the other.
func sharedAngle(p, q outlinePiece) reach {
	if p.full || q.full {
		return onPiece
	}
	best := offPiece
	for _, pair := range [2][2]outlinePiece{{p, q}, {q, p}} {
		from, to := pair[0], pair[1]
		c := *from.arc.center.near
		scale, ok := to.radius.Div(from.radius)
		if !ok {
			return mayLie
		}
		for _, end := range from.ends() {
			best = max(best, to.onArc(nearPoint{u: c.u.Add(end.u.Sub(c.u).Mul(scale)), v: c.v.Add(end.v.Sub(c.v).Mul(scale))}))
		}
	}
	return best
}

// magnitude encloses the absolute value of x.
func magnitude(x intervaljet.Interval) intervaljet.Interval {
	switch {
	case x.Lo >= 0:
		return x
	case x.Hi <= 0:
		return x.Neg()
	}
	return intervaljet.Interval{Hi: max(-x.Lo, x.Hi)}
}
