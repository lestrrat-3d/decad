package slantend

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/circularbounds"
	"github.com/lestrrat-3d/decad/internal/momentline"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// Point is an exact section point.
type Point [2]*big.Rat

// LineEnds are the exact ends of a line as it is walked, with nil coordinates off the float range.
func LineEnds(line sectionrecord.LineSeg) (Point, Point) {
	at := func(t float64) Point {
		return Point{momentline.RatLerp(line.Start.U, line.End.U, t), momentline.RatLerp(line.Start.V, line.End.V, t)}
	}
	return at(line.TStart), at(line.TEnd)
}

// LineLength encloses the distance from p to q.
func LineLength(p, q Point) (proofbound.RatInterval, bool) {
	du, dv := new(big.Rat).Sub(q[0], p[0]), new(big.Rat).Sub(q[1], p[1])
	return proofbound.IntervalSqrt(proofbound.PointInterval(new(big.Rat).Add(du.Mul(du, du), dv.Mul(dv, dv))))
}

// Circular is an arc or a circle of a section, walked from T0 to T1.
type Circular struct {
	Seg    circularbounds.CurveSegment
	U, V   *big.Rat // the centre
	Radius proofbound.RatInterval
	// Angle0 and Sweep are the float angle at parameter 0 and its change to parameter 1.
	Angle0, Sweep float64
	T0, T1        float64
}

// CircularOf reads an arc or a circle. ok is false for every other segment, and for one without a radius.
func CircularOf(seg sectionrecord.CurveSegment) (Circular, bool) {
	switch s := seg.(type) {
	case sectionrecord.CircleSeg:
		r := proofarith.FloatRat(s.Radius.Base())
		c := Circular{Seg: circularbounds.RecordSegment(s), U: proofarith.FloatRat(s.Center.U), V: proofarith.FloatRat(s.Center.V),
			Sweep: 2 * math.Pi, T0: s.TStart, T1: s.TEnd}
		if r == nil || r.Sign() <= 0 || c.U == nil || c.V == nil {
			return Circular{}, false
		}
		c.Radius = proofbound.PointInterval(r)
		return c, true
	case sectionrecord.ArcSeg:
		c := Circular{Seg: circularbounds.RecordSegment(s), U: proofarith.FloatRat(s.Center.U), V: proofarith.FloatRat(s.Center.V),
			T0: s.TStart, T1: s.TEnd}
		su, sv := proofarith.FloatRat(s.Start.U), proofarith.FloatRat(s.Start.V)
		if c.U == nil || c.V == nil || su == nil || sv == nil {
			return Circular{}, false
		}
		du, dv := su.Sub(su, c.U), sv.Sub(sv, c.V)
		radius, ok := proofbound.IntervalSqrt(proofbound.PointInterval(new(big.Rat).Add(du.Mul(du, du), dv.Mul(dv, dv))))
		if !ok || radius.Lo.Sign() <= 0 {
			return Circular{}, false
		}
		c.Radius = radius
		c.Angle0 = math.Atan2(s.Start.V-s.Center.V, s.Start.U-s.Center.U)
		c.Sweep = math.Atan2(s.End.V-s.Center.V, s.End.U-s.Center.U) - c.Angle0
		if c.Sweep <= 0 {
			c.Sweep += 2 * math.Pi
		}
		return c, true
	default:
		return Circular{}, false
	}
}

// Trimmed is c walked from t0 to t1.
func (c Circular) Trimmed(t0, t1 float64) Circular {
	switch s := c.Seg.(type) {
	case circularbounds.CircleSeg:
		s.TStart, s.TEnd = t0, t1
		c.Seg = s
	case circularbounds.ArcSeg:
		s.TStart, s.TEnd = t0, t1
		c.Seg = s
	}
	c.T0, c.T1 = t0, t1
	return c
}

// End encloses c's point at parameter t.
func (c Circular) End(t float64) (proofbound.RatInterval, proofbound.RatInterval, bool) {
	return circularbounds.EndpointInterval(c.Seg, proofarith.FloatRat(t))
}

// away is the point at parameter t as a vector from the centre.
func (c Circular) away(t float64) ([2]proofbound.RatInterval, bool) {
	u, v, ok := c.End(t)
	if !ok {
		return [2]proofbound.RatInterval{}, false
	}
	return [2]proofbound.RatInterval{proofbound.IntervalSub(u, proofbound.PointInterval(c.U)),
		proofbound.IntervalSub(v, proofbound.PointInterval(c.V))}, true
}

// arcParts is how many parts Greatest reads a walk in, unless it is a whole circle. One part is a quarter of a turn at most.
const arcParts = 4

// whole reports a circle walked all round.
func (c Circular) whole() bool {
	circle, ok := c.Seg.(circularbounds.CircleSeg)
	return ok && circle.TStart != circle.TEnd && math.Abs(c.T1-c.T0) >= 1
}

// passes reports whether a counterclockwise walk from p to q, vectors from the centre less than half a turn apart, passes
// the direction (a, b). hit is a proof that it does, miss one that it does not. Neither holds where the direction lies
// within rounding of p or q.
func passes(p, q [2]proofbound.RatInterval, a, b *big.Rat) (hit, miss bool) {
	first := proofbound.IntervalSub(proofbound.IntervalScale(p[0], b), proofbound.IntervalScale(p[1], a))
	last := proofbound.IntervalSub(proofbound.IntervalScale(q[1], a), proofbound.IntervalScale(q[0], b))
	return first.Lo.Sign() > 0 && last.Lo.Sign() > 0, first.Hi.Sign() < 0 || last.Hi.Sign() < 0
}

// Greatest encloses the plane's greatest level over segments, without Delta. It is exact over lines. ok is false for a
// segment that is no line, arc or circle.
func (e End) Greatest(segments []sectionrecord.CurveSegment) (proofbound.RatInterval, bool) {
	var out proofbound.RatInterval
	grow := func(lo, hi *big.Rat) {
		if lo != nil && (out.Lo == nil || lo.Cmp(out.Lo) > 0) {
			out.Lo = lo
		}
		if out.Hi == nil || hi.Cmp(out.Hi) > 0 {
			out.Hi = hi
		}
	}
	for _, seg := range segments {
		if line, ok := seg.(sectionrecord.LineSeg); ok {
			p, q := LineEnds(line)
			if p[0] == nil || p[1] == nil || q[0] == nil || q[1] == nil {
				return proofbound.RatInterval{}, false
			}
			for _, at := range [2]Point{p, q} {
				level := e.Level(at[0], at[1])
				grow(level, level)
			}
			continue
		}
		c, ok := CircularOf(seg)
		if !ok {
			return proofbound.RatInterval{}, false
		}
		// Every recorded arc and circle runs counterclockwise with its parameter.
		parts, crest := arcParts, c.whole()
		if crest {
			parts = 1
		}
		var before [2]proofbound.RatInterval
		for i := range parts + 1 {
			t := min(c.T0, c.T1) + math.Abs(c.T1-c.T0)*float64(i)/float64(parts)
			if i == parts {
				t = max(c.T0, c.T1)
			}
			at, ok := c.away(t)
			if !ok {
				return proofbound.RatInterval{}, false
			}
			level := e.LevelInterval(proofbound.IntervalAdd(at[0], proofbound.PointInterval(c.U)),
				proofbound.IntervalAdd(at[1], proofbound.PointInterval(c.V)))
			grow(level.Lo, level.Hi)
			if i > 0 && !c.whole() && !e.Flat() {
				hit, miss := passes(before, at, e.A, e.B)
				crest = crest || hit
				if !hit && !miss {
					// The highest point of the circle lies at a part's end, or beside it.
					rise, ok := e.crest(c)
					if !ok {
						return proofbound.RatInterval{}, false
					}
					grow(nil, rise.Hi)
				}
			}
			before = at
		}
		if crest && !e.Flat() {
			rise, ok := e.crest(c)
			if !ok {
				return proofbound.RatInterval{}, false
			}
			grow(rise.Lo, rise.Hi)
		}
	}
	return out, out.Hi != nil
}

// crest encloses the plane's greatest level over c's whole circle.
func (e End) crest(c Circular) (proofbound.RatInterval, bool) {
	rise, ok := proofbound.IntervalSqrt(proofbound.PointInterval(e.SlopeSquared()))
	if !ok {
		return proofbound.RatInterval{}, false
	}
	return proofbound.IntervalAdd(proofbound.PointInterval(e.Level(c.U, c.V)), proofbound.IntervalMul(rise, c.Radius)), true
}

// Least is Greatest's lower twin.
func (e End) Least(segments []sectionrecord.CurveSegment) (proofbound.RatInterval, bool) {
	out, ok := e.Neg().Greatest(segments)
	if !ok {
		return proofbound.RatInterval{}, false
	}
	return proofbound.IntervalNeg(out), true
}
