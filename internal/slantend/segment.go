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

// nearHalfTurn is the share of a turn within which a walk counts as neither shorter nor longer than half a turn.
const nearHalfTurn = 1e-6

// misses reports a proof that the direction (a, b) from the centre leaves c's walk aside.
func (c Circular) misses(a, b *big.Rat) bool {
	turn := math.Abs(c.Sweep*(c.T1-c.T0)) / (2 * math.Pi)
	if !(turn < 1-nearHalfTurn) {
		return false
	}
	// Every recorded arc and circle runs counterclockwise with its parameter.
	p, ok := c.away(min(c.T0, c.T1))
	if !ok {
		return false
	}
	q, ok := c.away(max(c.T0, c.T1))
	if !ok {
		return false
	}
	before := proofbound.IntervalSub(proofbound.IntervalScale(p[0], b), proofbound.IntervalScale(p[1], a)).Hi.Sign() < 0
	after := proofbound.IntervalSub(proofbound.IntervalScale(q[1], a), proofbound.IntervalScale(q[0], b)).Hi.Sign() < 0
	if turn < 0.5-nearHalfTurn {
		return before || after
	}
	return before && after
}

// Greatest is an upper bound on the plane's level over segments, without Delta. It is exact over lines. ok is false for a
// segment that is no line, arc or circle.
func (e End) Greatest(segments []sectionrecord.CurveSegment) (*big.Rat, bool) {
	var out *big.Rat
	grow := func(x *big.Rat) {
		if out == nil || x.Cmp(out) > 0 {
			out = x
		}
	}
	for _, seg := range segments {
		if line, ok := seg.(sectionrecord.LineSeg); ok {
			p, q := LineEnds(line)
			if p[0] == nil || p[1] == nil || q[0] == nil || q[1] == nil {
				return nil, false
			}
			grow(e.Level(p[0], p[1]))
			grow(e.Level(q[0], q[1]))
			continue
		}
		c, ok := CircularOf(seg)
		if !ok {
			return nil, false
		}
		for _, t := range [2]float64{c.T0, c.T1} {
			u, v, ok := c.End(t)
			if !ok {
				return nil, false
			}
			grow(e.LevelInterval(u, v).Hi)
		}
		if !e.Flat() && !c.misses(e.A, e.B) {
			rise, ok := proofbound.IntervalSqrt(proofbound.PointInterval(e.SlopeSquared()))
			if !ok {
				return nil, false
			}
			grow(new(big.Rat).Add(e.Level(c.U, c.V), new(big.Rat).Mul(rise.Hi, c.Radius.Hi)))
		}
	}
	return out, out != nil
}

// Least is Greatest's lower twin.
func (e End) Least(segments []sectionrecord.CurveSegment) (*big.Rat, bool) {
	out, ok := e.Neg().Greatest(segments)
	if !ok {
		return nil, false
	}
	return out.Neg(out), true
}
