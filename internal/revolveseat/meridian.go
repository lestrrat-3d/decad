package revolveseat

import (
	"math/big"
	"slices"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/units"
)

// point is an exact plane point.
type point struct{ u, v *big.Rat }

func ratOf(f float64) *big.Rat { return proofarith.FloatRat(f) }

func pointOf(p sectionrecord.Point2) point { return point{u: ratOf(p.U), v: ratOf(p.V)} }

func (p point) ok() bool { return p.u != nil && p.v != nil }

func (p point) sub(q point) point {
	return point{u: new(big.Rat).Sub(p.u, q.u), v: new(big.Rat).Sub(p.v, q.v)}
}

func (p point) dot(q point) *big.Rat {
	return new(big.Rat).Add(new(big.Rat).Mul(p.u, q.u), new(big.Rat).Mul(p.v, q.v))
}

func (p point) cross(q point) *big.Rat {
	return new(big.Rat).Sub(new(big.Rat).Mul(p.u, q.v), new(big.Rat).Mul(p.v, q.u))
}

func (p point) norm2() *big.Rat { return p.dot(p) }

func natural(t0, t1 float64) bool { return t0 == 0 && t1 == 1 || t0 == 1 && t1 == 0 }

func order(a, b *big.Rat) (lo, hi *big.Rat) {
	if a.Cmp(b) > 0 {
		return b, a
	}
	return a, b
}

// end is one meridian segment end in loop order, read as an axis coordinate z and a distance r from the axis.
// natural marks an end at the segment's natural bound, which records point exactly; any other end is a cut end.
type end struct {
	z, r    *big.Rat
	natural bool
	point   sectionrecord.Point2
}

// mseg is one meridian segment: a line, or an arc read by its centre, at (cz, cr), and the squared radii of its two
// recorded ends, between which every point of its carrier circle lies. r2 is the squared radius the record denotes, that of
// the arc's Start. A circle is an arc whose ends are its seam.
type mseg struct {
	line, arc            bool
	whole                bool
	start, end           end
	cz, cr, rMin2, rMax2 *big.Rat
	r2                   *big.Rat
}

// meridian is a Revolve's outer loop read exactly against its axis, whose direction must be a unit vector so that
// (z, r) is an isometric chart of the meridian plane. The axis run walks from runStart, at segment axisFirst, to
// runEnd, at segment axisLast. A ring's meridian has no such run, and its axisFirst is -1. charge bounds a cut end's axial move (revolveplan.Payload.TrimEndCharge).
type meridian struct {
	au, av, du, dv      *big.Rat
	segs                []mseg
	axisFirst, axisLast int
	runStart, runEnd    end
	charge              *big.Rat
}

func readMeridian(rp revolveplan.Payload) (meridian, bool) {
	m, ok := readLoop(rp)
	return m, ok && m.axisFirst >= 0
}

// readLoop is readMeridian for a meridian that may stay off the axis.
func readLoop(rp revolveplan.Payload) (meridian, bool) {
	m := meridian{au: ratOf(rp.Ax.AU), av: ratOf(rp.Ax.AV), du: ratOf(rp.Ax.DU), dv: ratOf(rp.Ax.DV)}
	if m.au == nil || m.av == nil || m.du == nil || m.dv == nil ||
		(point{u: m.du, v: m.dv}).norm2().Cmp(big.NewRat(1, 1)) != 0 {
		return meridian{}, false
	}
	charge, err := rp.TrimEndCharge()
	if m.charge = ratOf(charge); err != nil || m.charge == nil {
		return meridian{}, false
	}
	m.segs = make([]mseg, len(rp.Profile.Outer.Segments))
	onAxis := make([]bool, len(m.segs))
	for i, seg := range rp.Profile.Outer.Segments {
		s, ok := m.readSeg(seg)
		if !ok {
			return meridian{}, false
		}
		m.segs[i] = s
		onAxis[i] = s.line && s.start.r.Sign() == 0 && s.end.r.Sign() == 0
	}
	// The axis run is the one cyclic run of segments on the axis. Its two outer ends must be exact natural ends;
	// its inner junctions may be cut, since the clip replaces the whole run by one whole segment.
	n := len(m.segs)
	m.axisFirst, m.axisLast = -1, -1
	for i := range n {
		prev, next := (i+n-1)%n, (i+1)%n
		if onAxis[i] && !onAxis[prev] {
			if m.axisFirst >= 0 {
				return meridian{}, false
			}
			m.axisFirst = i
		}
		if onAxis[i] && !onAxis[next] {
			m.axisLast = i
		}
	}
	if m.axisFirst < 0 {
		return m, !slices.Contains(onAxis, true)
	}
	if m.axisLast < 0 {
		return meridian{}, false
	}
	m.runStart, m.runEnd = m.segs[m.axisFirst].start, m.segs[m.axisLast].end
	return m, m.runStart.natural && m.runEnd.natural && m.runStart.z.Cmp(m.runEnd.z) != 0
}

// chart reads a plane point as its axis coordinate and distance from the axis.
func (m meridian) chart(p point) (z, r *big.Rat) {
	x, y := new(big.Rat).Sub(p.u, m.au), new(big.Rat).Sub(p.v, m.av)
	z = new(big.Rat).Add(new(big.Rat).Mul(x, m.du), new(big.Rat).Mul(y, m.dv))
	r = new(big.Rat).Sub(new(big.Rat).Mul(y, m.du), new(big.Rat).Mul(x, m.dv))
	return z, r
}

func (m meridian) readSeg(seg sectionrecord.CurveSegment) (mseg, bool) {
	switch s := seg.(type) {
	case sectionrecord.LineSeg:
		ps, pe := pointOf(s.Start), pointOf(s.End)
		ts, te := ratOf(s.TStart), ratOf(s.TEnd)
		if !ps.ok() || !pe.ok() || ts == nil || te == nil {
			return mseg{}, false
		}
		at := func(t float64, tr *big.Rat) end {
			d := pe.sub(ps)
			z, r := m.chart(point{u: new(big.Rat).Add(ps.u, new(big.Rat).Mul(tr, d.u)), v: new(big.Rat).Add(ps.v, new(big.Rat).Mul(tr, d.v))})
			e := end{z: z, r: r, natural: t == 0 || t == 1, point: s.Start}
			if t == 1 {
				e.point = s.End
			}
			return e
		}
		return mseg{line: true, whole: natural(s.TStart, s.TEnd), start: at(s.TStart, ts), end: at(s.TEnd, te)}, true
	case sectionrecord.ArcSeg:
		if natural(s.TStart, s.TEnd) {
			return m.readArc(s), true
		}
	case sectionrecord.CircleSeg:
		if natural(s.TStart, s.TEnd) {
			return m.readCircle(s), true
		}
	}
	// Another kind stays unread; a clip that keeps it whole needs no reading, and any other use refuses it.
	return mseg{}, true
}

// readArc reads an arc that may have cut ends. A cut end carries no coordinates: they need not be rational. The answer is
// an unread segment where a coordinate is not finite.
func (m meridian) readArc(s sectionrecord.ArcSeg) mseg {
	pc, ps, pe := pointOf(s.Center), pointOf(s.Start), pointOf(s.End)
	if !pc.ok() || !ps.ok() || !pe.ok() {
		return mseg{}
	}
	at := func(t float64) end {
		p, held := ps, s.Start
		if t == 1 {
			p, held = pe, s.End
		} else if t != 0 {
			return end{}
		}
		z, r := m.chart(p)
		return end{z: z, r: r, natural: true, point: held}
	}
	cz, cr := m.chart(pc)
	rMin2, rMax2 := order(ps.sub(pc).norm2(), pe.sub(pc).norm2())
	return mseg{arc: true, whole: natural(s.TStart, s.TEnd), cz: cz, cr: cr, rMin2: rMin2, rMax2: rMax2, r2: ps.sub(pc).norm2(), start: at(s.TStart), end: at(s.TEnd)}
}

// readCircle is readArc for a circle, whose parameter starts and ends at its point in the direction of u. That point
// need not be one of floats, so the ends hold its coordinates alone.
func (m meridian) readCircle(s sectionrecord.CircleSeg) mseg {
	c, r := pointOf(s.Center), ratOf(s.Radius.Mag())
	if s.Radius.Unit() != units.Millimeter || !c.ok() || r == nil || r.Sign() <= 0 {
		return mseg{}
	}
	at := func(t float64) end {
		if t != 0 && t != 1 {
			return end{}
		}
		z, r := m.chart(point{u: new(big.Rat).Add(c.u, r), v: c.v})
		return end{z: z, r: r, natural: true}
	}
	cz, cr := m.chart(c)
	r2 := new(big.Rat).Mul(r, r)
	return mseg{arc: true, whole: natural(s.TStart, s.TEnd), cz: cz, cr: cr, rMin2: r2, rMax2: r2, r2: r2, start: at(s.TStart), end: at(s.TEnd)}
}

// planePoint is the exact plane point on the axis at axis coordinate z.
func (m meridian) planePoint(z *big.Rat) (sectionrecord.Point2, bool) {
	u := new(big.Rat).Add(m.au, new(big.Rat).Mul(z, m.du))
	v := new(big.Rat).Add(m.av, new(big.Rat).Mul(z, m.dv))
	uf, _ := u.Float64()
	vf, _ := v.Float64()
	return sectionrecord.Point2{U: uf, V: vf},
		proofarith.RationalFloatError(u, uf) == 0 && proofarith.RationalFloatError(v, vf) == 0
}

// clip is the reading of the meridian against one prism cap level.
type clip struct {
	level, band *big.Rat
	depth       *big.Rat // the near chain's lowest gap, at most zero
	kept        []int
	near        []mseg
	foot, far   sectionrecord.Point2
	// axisFirst says the axis segment walks from the near side to the far side, so the kept chain follows it.
	axisFirst bool
}

// clip cuts the meridian at level, keeping its part where side·(z − level) > 0. The loop must leave the axis on one
// side and return on the other, meeting the level once at the foot: an exact natural end with r > 0. The near chain
// must be whole lines within the prism's span, which floor closes, and every far point other than the foot must lie
// strictly beyond the level, a cut end by more than its charge.
func (m meridian) clip(level, floor *big.Rat, side int) (clip, bool) {
	beyond := func(z *big.Rat) int { return gap(z, level, side).Sign() }
	s0, s1 := beyond(m.runStart.z), beyond(m.runEnd.z)
	if s0*s1 != -1 {
		return clip{}, false
	}
	out := clip{level: level, band: new(big.Rat), depth: new(big.Rat), axisFirst: s1 > 0, far: m.runEnd.point}
	nearEnd := m.runStart
	if !out.axisFirst {
		out.far, nearEnd = m.runStart.point, m.runEnd
	}
	inSpan := func(e end) bool { return gap(e.z, floor, side).Sign() >= 0 }
	if !inSpan(nearEnd) {
		return clip{}, false
	}
	n := len(m.segs)
	farPhase := out.axisFirst
	switched := false
	touches := 0
	for i := (m.axisLast + 1) % n; i != m.axisFirst; i = (i + 1) % n {
		s := m.segs[i]
		near, on := m.near(s, beyond, inSpan)
		far := m.far(s, func(z *big.Rat) *big.Rat { return gap(z, level, side) })
		touches += on
		switch {
		case near && !farPhase || far && farPhase:
		case !switched && (near && farPhase || far && !farPhase):
			// The near and far chains share the foot: an exact natural end at the level, off the axis.
			p, q := m.segs[(i+n-1)%n].end, s.start
			if !p.natural || !q.natural || p.point != q.point || beyond(p.z) != 0 || p.r.Sign() <= 0 {
				return clip{}, false
			}
			out.foot, switched, farPhase = p.point, true, !farPhase
		default:
			return clip{}, false
		}
		if far {
			out.kept = append(out.kept, i)
			continue
		}
		out.near = append(out.near, s)
		for _, e := range []end{s.start, s.end} {
			if e.r.Cmp(out.band) > 0 {
				out.band = e.r
			}
			if d := gap(e.z, level, side); d.Cmp(out.depth) < 0 {
				out.depth = d
			}
		}
	}
	return out, switched && touches == 1 && len(out.kept) != 0
}

// near reports a whole line on the near side within the prism's span. It returns how many of its ends lie on the
// level; the caller allows one, the foot.
func (m meridian) near(s mseg, beyond func(*big.Rat) int, inSpan func(end) bool) (bool, int) {
	if !s.line || !s.whole || !inSpan(s.start) || !inSpan(s.end) {
		return false, 0
	}
	on := 0
	for _, e := range []end{s.start, s.end} {
		switch beyond(e.z) {
		case 1:
			return false, 0
		case 0:
			on++
		}
	}
	return true, on
}

// gap is side·(z − level).
func gap(z, level *big.Rat, side int) *big.Rat {
	return new(big.Rat).Mul(big.NewRat(int64(side), 1), new(big.Rat).Sub(z, level))
}

// far reports a segment strictly beyond the level apart from at most one natural end on it. A cut end must clear
// the level by more than the charge; a whole arc's carrier circle must clear it entirely.
func (m meridian) far(s mseg, gap func(*big.Rat) *big.Rat) bool {
	if s.arc {
		d := gap(s.cz)
		return d.Sign() > 0 && new(big.Rat).Mul(d, d).Cmp(s.rMax2) > 0
	}
	if !s.line {
		return false
	}
	on := 0
	for _, e := range []end{s.start, s.end} {
		d := gap(e.z)
		switch {
		case e.natural && d.Sign() == 0:
			on++
		case e.natural && d.Sign() < 0, !e.natural && d.Cmp(m.charge) <= 0:
			return false
		}
	}
	return on <= 1
}
