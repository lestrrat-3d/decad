// Package tiltedcut cuts a straight prism of lines, arcs and circles by one plane that is neither parallel nor
// perpendicular to the sweep. It reads the volume, first moments and surface area of the piece from closed forms, and
// builds the piece's mesh from the prism's own (agent-docs/prism-boolean-design.md Part T).
package tiltedcut

import (
	"cmp"
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/circularbounds"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/momentline"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// Height is a linear function A·u + B·v + C of a section point.
type Height struct{ A, B, C *big.Rat }

func (h Height) at(u, v *big.Rat) *big.Rat {
	out := new(big.Rat).Mul(h.A, u)
	out.Add(out, new(big.Rat).Mul(h.B, v))
	return out.Add(out, h.C)
}

func (h Height) atInterval(u, v proofbound.RatInterval) proofbound.RatInterval {
	return proofbound.IntervalAdd(proofbound.IntervalAdd(proofbound.IntervalScale(u, h.A), proofbound.IntervalScale(v, h.B)),
		proofbound.PointInterval(h.C))
}

// less is h lowered by level.
func (h Height) less(level *big.Rat) Height {
	return Height{A: h.A, B: h.B, C: new(big.Rat).Sub(h.C, level)}
}

// slope bounds the gradient of h from both sides.
func (h Height) slope() (float64, float64) {
	sq := new(big.Rat).Add(new(big.Rat).Mul(h.A, h.A), new(big.Rat).Mul(h.B, h.B))
	return proofbound.RatSqrtDown(sq), proofbound.RatSqrtUp(sq)
}

// Piece is what the closed forms give for the points of the prism's section times [0, thickness] that lie under a
// Height, in the section's own coordinates with the third one measured from the base cap.
type Piece struct {
	Volume proofbound.RatInterval
	First  [3]proofbound.RatInterval
	Area   proofbound.RatInterval
}

// half is the part of the section where a height is positive: its area and moments to second order, and the integral
// of the height along its boundary.
type half struct {
	m    [6]proofbound.RatInterval
	wall proofbound.RatInterval
}

// Measure reads the piece of profile times [0, thickness] under h. ok is false where a reading cannot be proved.
//
// Write C0 for the part of the section with h > 0, and C1 for the part with h > thickness. The piece stands on C0 and is
// full height over C1, so each reading is one integral of h over C0 less the same integral of h - thickness over C1. The
// integrand is zero on the line that bounds each part, so an error in where the outline meets the line counts twice.
func Measure(ctx context.Context, profile momentinput.Profile, h Height, thickness *big.Rat) (Piece, bool, error) {
	low, up := h.slope()
	if !(low > 0) || proofbound.IsNonFinite(up) {
		return Piece{}, false, nil
	}
	reach, perimeter, ok := extent(profile)
	if !ok {
		return Piece{}, false, nil
	}
	var parts [2]half
	for i, level := range []*big.Rat{new(big.Rat), thickness} {
		if parts[i], ok = clip(profile, h.less(level), low, reach, perimeter); !ok {
			return Piece{}, false, nil
		}
		if err := ctx.Err(); err != nil {
			return Piece{}, false, err
		}
	}
	c0, c1 := parts[0], parts[1]
	add, sub, scale := proofbound.IntervalAdd, proofbound.IntervalSub, proofbound.IntervalScale
	// over integrates (h - level)·(u, v, 1) over a part.
	over := func(p half, h Height) (s, su, sv proofbound.RatInterval) {
		s = add(add(scale(p.m[1], h.A), scale(p.m[2], h.B)), scale(p.m[0], h.C))
		su = add(add(scale(p.m[3], h.A), scale(p.m[4], h.B)), scale(p.m[1], h.C))
		sv = add(add(scale(p.m[4], h.A), scale(p.m[5], h.B)), scale(p.m[2], h.C))
		return s, su, sv
	}
	top := h.less(thickness)
	v0, u0, w0 := over(c0, h)
	v1, u1, w1 := over(c1, top)
	// Twice the third moment is the integral of h^2 over C0 less that of h^2 - thickness^2 over C1.
	square := func(s, su, sv proofbound.RatInterval, h Height) proofbound.RatInterval {
		return add(add(scale(su, h.A), scale(sv, h.B)), scale(s, h.C))
	}
	third := sub(square(v0, u0, w0, h),
		add(square(v1, u1, w1, top), scale(v1, new(big.Rat).Mul(big.NewRat(2, 1), thickness))))
	out := Piece{Volume: sub(v0, v1)}
	out.First = [3]proofbound.RatInterval{sub(u0, u1), sub(w0, w1), scale(third, big.NewRat(1, 2))}
	stretch, ok := proofbound.IntervalSqrt(proofbound.PointInterval(new(big.Rat).Add(big.NewRat(1, 1),
		new(big.Rat).Add(new(big.Rat).Mul(h.A, h.A), new(big.Rat).Mul(h.B, h.B)))))
	if !ok {
		return Piece{}, false, nil
	}
	out.Area = add(add(c0.m[0], c1.m[0]), add(proofbound.IntervalMul(sub(c0.m[0], c1.m[0]), stretch), sub(c0.wall, c1.wall)))
	return out, out.Volume.Lo.Sign() > 0 && out.Area.Lo.Sign() > 0, nil
}

// extent bounds |u| + |v| over the profile, and the length of its boundary.
func extent(profile momentinput.Profile) (*big.Rat, *big.Rat, bool) {
	reach, perimeter := new(big.Rat), new(big.Rat)
	grow := func(u, v proofbound.RatInterval) {
		r := new(big.Rat).Add(proofbound.IntervalAbsUpper(u), proofbound.IntervalAbsUpper(v))
		if r.Cmp(reach) > 0 {
			reach.Set(r)
		}
	}
	for _, loop := range loopsOf(profile) {
		for _, seg := range loop.Segments {
			if line, ok := seg.(sectionrecord.LineSeg); ok {
				p, q := lineEnds(line)
				if p[0] == nil || q[0] == nil {
					return nil, nil, false
				}
				grow(proofbound.PointInterval(p[0]), proofbound.PointInterval(p[1]))
				grow(proofbound.PointInterval(q[0]), proofbound.PointInterval(q[1]))
				length, ok := lineLength(p, q)
				if !ok {
					return nil, nil, false
				}
				perimeter.Add(perimeter, length.Hi)
				continue
			}
			c, ok := circularOf(seg)
			if !ok {
				return nil, nil, false
			}
			length, ok := circularbounds.LengthInterval(c.seg)
			if !ok {
				return nil, nil, false
			}
			perimeter.Add(perimeter, length.Hi)
			r := proofbound.Interval(new(big.Rat).Neg(c.radius.Hi), c.radius.Hi)
			grow(proofbound.IntervalAdd(proofbound.PointInterval(c.u), r), proofbound.IntervalAdd(proofbound.PointInterval(c.v), r))
		}
	}
	return reach, perimeter, reach.Sign() > 0
}

func loopsOf(profile momentinput.Profile) []sectionrecord.LoopRecord {
	return append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...)
}

type ratPoint [2]*big.Rat

func lineEnds(line sectionrecord.LineSeg) (ratPoint, ratPoint) {
	at := func(t float64) ratPoint {
		return ratPoint{momentline.RatLerp(line.Start.U, line.End.U, t), momentline.RatLerp(line.Start.V, line.End.V, t)}
	}
	return at(line.TStart), at(line.TEnd)
}

func lineLength(p, q ratPoint) (proofbound.RatInterval, bool) {
	du, dv := new(big.Rat).Sub(q[0], p[0]), new(big.Rat).Sub(q[1], p[1])
	return proofbound.IntervalSqrt(proofbound.PointInterval(new(big.Rat).Add(du.Mul(du, du), dv.Mul(dv, dv))))
}

// circular is an arc or a circle of a section.
type circular struct {
	seg    circularbounds.CurveSegment
	u, v   *big.Rat
	radius proofbound.RatInterval
	// angle0 and sweep are the float angle at parameter 0 and its change to parameter 1.
	angle0, sweep float64
	t0, t1        float64
}

func circularOf(seg sectionrecord.CurveSegment) (circular, bool) {
	switch s := seg.(type) {
	case sectionrecord.CircleSeg:
		r := proofarith.FloatRat(s.Radius.Base())
		c := circular{seg: circularbounds.RecordSegment(s), u: proofarith.FloatRat(s.Center.U), v: proofarith.FloatRat(s.Center.V),
			sweep: 2 * math.Pi, t0: s.TStart, t1: s.TEnd}
		if r == nil || r.Sign() <= 0 || c.u == nil || c.v == nil {
			return circular{}, false
		}
		c.radius = proofbound.PointInterval(r)
		return c, true
	case sectionrecord.ArcSeg:
		c := circular{seg: circularbounds.RecordSegment(s), u: proofarith.FloatRat(s.Center.U), v: proofarith.FloatRat(s.Center.V),
			t0: s.TStart, t1: s.TEnd}
		su, sv := proofarith.FloatRat(s.Start.U), proofarith.FloatRat(s.Start.V)
		if c.u == nil || c.v == nil || su == nil || sv == nil {
			return circular{}, false
		}
		du, dv := su.Sub(su, c.u), sv.Sub(sv, c.v)
		radius, ok := proofbound.IntervalSqrt(proofbound.PointInterval(new(big.Rat).Add(du.Mul(du, du), dv.Mul(dv, dv))))
		if !ok || radius.Lo.Sign() <= 0 {
			return circular{}, false
		}
		c.radius = radius
		c.angle0 = math.Atan2(s.Start.V-s.Center.V, s.Start.U-s.Center.U)
		c.sweep = math.Atan2(s.End.V-s.Center.V, s.End.U-s.Center.U) - c.angle0
		if c.sweep <= 0 {
			c.sweep += 2 * math.Pi
		}
		return c, true
	default:
		return circular{}, false
	}
}

// trimmed is c walked from t0 to t1.
func (c circular) trimmed(t0, t1 float64) circular {
	switch s := c.seg.(type) {
	case circularbounds.CircleSeg:
		s.TStart, s.TEnd = t0, t1
		c.seg = s
	case circularbounds.ArcSeg:
		s.TStart, s.TEnd = t0, t1
		c.seg = s
	}
	c.t0, c.t1 = t0, t1
	return c
}

func (c circular) end(t float64) (proofbound.RatInterval, proofbound.RatInterval, bool) {
	return circularbounds.EndpointInterval(c.seg, proofarith.FloatRat(t))
}

// rootMargin is the share of a circle's own rise within which its extreme point may lie on either side of the line.
const rootMargin = 1e-12

// roots lists the parameters strictly inside c's walk where h is about zero, in the order of the walk. ok is false where
// the circle so nearly touches the line that floats do not tell whether it crosses.
func (c circular) roots(h Height) ([]float64, bool) {
	a, _ := h.A.Float64()
	b, _ := h.B.Float64()
	r, _ := c.radius.Hi.Float64()
	mid, _ := h.at(c.u, c.v).Float64()
	rise := r * math.Hypot(a, b)
	if math.Abs(mid) > rise*(1+rootMargin) {
		return nil, true
	}
	if !(math.Abs(mid) < rise*(1-rootMargin)) {
		return nil, false
	}
	turn := math.Acos(-mid / rise)
	toward := math.Atan2(b, a)
	lo, hi := min(c.t0, c.t1), max(c.t0, c.t1)
	var out []float64
	for _, angle := range []float64{toward - turn, toward + turn} {
		for k := -3; k <= 3; k++ {
			if t := (angle + float64(k)*2*math.Pi - c.angle0) / c.sweep; t > lo && t < hi {
				out = append(out, t)
			}
		}
	}
	slices.SortFunc(out, func(x, y float64) int {
		if c.t0 > c.t1 {
			x, y = y, x
		}
		return cmp.Compare(x, y)
	})
	return out, true
}

// maxMiss is the farthest, in millimetres, an outline end may lie from the line it was cut at.
const maxMiss = 1e-7

// clipper sums the integrals of one half of a section, loop by loop.
type clipper struct {
	h    Height
	low  *big.Rat
	out  half
	miss *big.Rat
	gap  *big.Rat
}

func (c *clipper) line(p, q ratPoint) {
	exact := momentline.ExactChordMoments(p[0], p[1], q[0], q[1], freeform.MomentSecondOrder)
	for i, v := range exact.Fields() {
		c.out.m[i] = proofbound.IntervalAdd(c.out.m[i], proofbound.PointInterval(v))
	}
}

// off charges an end whose height is at worst v past the line.
func (c *clipper) off(v *big.Rat) bool {
	if v.Sign() <= 0 {
		return true
	}
	far := new(big.Rat).Quo(v, c.low)
	if far.Cmp(new(big.Rat).SetFloat64(maxMiss)) > 0 {
		return false
	}
	c.miss.Add(c.miss, far)
	return true
}

// clip integrates over the part of profile where h is positive. Each loop is cut by itself, walked in its recorded
// direction and closed along the line h = 0. The sum of the signed loops is the integral over the part, whether or not
// that part is in one piece, so no outline of it is needed.
func clip(profile momentinput.Profile, h Height, low float64, reach, perimeter *big.Rat) (half, bool) {
	c := clipper{h: h, low: proofarith.FloatRat(low), miss: new(big.Rat), gap: new(big.Rat)}
	zero := proofbound.PointInterval(new(big.Rat))
	for i := range c.out.m {
		c.out.m[i] = zero
	}
	c.out.wall = zero
	for _, loop := range loopsOf(profile) {
		if !c.loop(loop) {
			return half{}, false
		}
	}
	// A cut end at most miss off the line leaves the closed loop within a strip that wide along it, and a gap between the
	// end and the chord that closes the loop there sweeps at most gap times the reach.
	four := big.NewRat(4, 1)
	area := new(big.Rat).Mul(new(big.Rat).Add(c.miss, c.gap), new(big.Rat).Mul(reach, four))
	for i, order := range []int{0, 1, 1, 2, 2, 2} {
		e := new(big.Rat).Set(area)
		for range order {
			e.Mul(e, reach)
		}
		c.out.m[i] = proofbound.IntervalWiden(c.out.m[i], e)
	}
	_, up := h.slope()
	c.out.wall = proofbound.IntervalWiden(c.out.wall, new(big.Rat).Mul(new(big.Rat).Mul(c.miss, proofarith.FloatRat(up)), perimeter))
	return c.out, true
}

// loop adds the kept walks of one loop, and the chords along the line that join them.
func (c *clipper) loop(loop sectionrecord.LoopRecord) bool {
	var first, last ratPoint
	open := false
	put := func(p, q ratPoint) {
		if open && (last[0].Cmp(p[0]) != 0 || last[1].Cmp(p[1]) != 0) {
			c.line(last, p)
		}
		if !open {
			first, open = p, true
		}
		last = q
	}
	for _, seg := range loop.Segments {
		if line, ok := seg.(sectionrecord.LineSeg); ok {
			p, q := lineEnds(line)
			if p[0] == nil || p[1] == nil || q[0] == nil || q[1] == nil {
				return false
			}
			hp, hq := c.h.at(p[0], p[1]), c.h.at(q[0], q[1])
			if hp.Sign() <= 0 && hq.Sign() <= 0 {
				continue
			}
			cross := func() ratPoint {
				t := new(big.Rat).Quo(hp, new(big.Rat).Sub(hp, hq))
				var at ratPoint
				for i := range at {
					at[i] = new(big.Rat).Sub(q[i], p[i])
					at[i].Add(p[i], at[i].Mul(at[i], t))
				}
				return at
			}
			if hp.Sign() < 0 {
				p, hp = cross(), new(big.Rat)
			} else if hq.Sign() < 0 {
				q, hq = cross(), new(big.Rat)
			}
			length, ok := lineLength(p, q)
			if !ok {
				return false
			}
			put(p, q)
			c.line(p, q)
			mean := new(big.Rat).Mul(new(big.Rat).Add(hp, hq), big.NewRat(1, 2))
			c.out.wall = proofbound.IntervalAdd(c.out.wall, proofbound.IntervalScale(length, mean))
			continue
		}
		arc, ok := circularOf(seg)
		if !ok {
			return false
		}
		roots, ok := arc.roots(c.h)
		if !ok {
			return false
		}
		cuts := append(append([]float64{arc.t0}, roots...), arc.t1)
		for i := range len(cuts) - 1 {
			p, q, kept, ok := c.arc(arc.trimmed(cuts[i], cuts[i+1]))
			if !ok {
				return false
			}
			if kept {
				put(p, q)
				if !c.addArc(arc.trimmed(cuts[i], cuts[i+1])) {
					return false
				}
			}
		}
	}
	if open && (last[0].Cmp(first[0]) != 0 || last[1].Cmp(first[1]) != 0) {
		c.line(last, first)
	}
	return true
}

// arc decides whether a walk with no root inside it is kept, charges what its ends lie past the line, and states the two
// points its neighbours join.
func (c *clipper) arc(a circular) (p, q ratPoint, kept, ok bool) {
	mu, mv, ok := a.end((a.t0 + a.t1) / 2)
	if !ok {
		return p, q, false, false
	}
	at := c.h.atInterval(mu, mv)
	switch {
	case at.Lo.Sign() > 0:
		kept = true
	case at.Hi.Sign() >= 0:
		return p, q, false, false
	}
	for i, t := range []float64{a.t0, a.t1} {
		u, v, ok := a.end(t)
		if !ok {
			return p, q, false, false
		}
		end := c.h.atInterval(u, v)
		past := end.Hi
		if kept {
			past = new(big.Rat).Neg(end.Lo)
		}
		if !c.off(past) {
			return p, q, false, false
		}
		point := ratPoint{middle(u), middle(v)}
		if i == 0 {
			p = point
		} else {
			q = point
		}
		if kept {
			c.gap.Add(c.gap, new(big.Rat).Add(new(big.Rat).Sub(u.Hi, u.Lo), new(big.Rat).Sub(v.Hi, v.Lo)))
			// A cut end of a kept walk also starts its chord off the line on the kept side.
			if t != 0 && t != 1 && end.Hi.Sign() > 0 && !c.off(end.Hi) {
				return p, q, false, false
			}
		}
	}
	return p, q, kept, true
}

func middle(v proofbound.RatInterval) *big.Rat {
	m := new(big.Rat).Add(v.Lo, v.Hi)
	f, _ := m.Mul(m, big.NewRat(1, 2)).Float64()
	return proofarith.FloatRat(f)
}

func (c *clipper) addArc(a circular) bool {
	origin := circularbounds.Point2{}
	area, ok := circularbounds.AreaInterval(a.seg, origin)
	if !ok {
		return false
	}
	mu, mv, ok := circularbounds.FirstMomentInterval(a.seg, origin)
	if !ok {
		return false
	}
	uu, uv, vv, ok := circularbounds.SecondMomentInterval(a.seg, origin)
	if !ok {
		return false
	}
	for i, v := range []proofbound.RatInterval{area, mu, mv, uu, uv, vv} {
		c.out.m[i] = proofbound.IntervalAdd(c.out.m[i], v)
	}
	length, ok := circularbounds.LengthInterval(a.seg)
	if !ok {
		return false
	}
	u0, v0, ok := a.end(a.t0)
	if !ok {
		return false
	}
	u1, v1, ok := a.end(a.t1)
	if !ok {
		return false
	}
	// Along the arc the height is that of the centre plus r·(A cos + B sin), whose integral is r times A·dv - B·du.
	swing := proofbound.IntervalSub(proofbound.IntervalScale(proofbound.IntervalSub(v1, v0), c.h.A),
		proofbound.IntervalScale(proofbound.IntervalSub(u1, u0), c.h.B))
	swing = proofbound.IntervalMul(swing, a.radius)
	if a.t0 > a.t1 {
		swing = proofbound.IntervalScale(swing, big.NewRat(-1, 1))
	}
	c.out.wall = proofbound.IntervalAdd(c.out.wall, proofbound.IntervalAdd(proofbound.IntervalScale(length, c.h.at(a.u, a.v)), swing))
	return true
}
