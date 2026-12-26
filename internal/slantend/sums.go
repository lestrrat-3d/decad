package slantend

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/circularbounds"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentline"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// Sums are integrals along a run of segments. Over a closed run Moments are the area and the moments u, v, uu, uv, vv of
// the region inside, positive where the run turns counterclockwise. Wall is the area between the run and an end over it.
type Sums struct {
	Moments [6]proofbound.RatInterval
	Wall    proofbound.RatInterval
}

// NewSums is an empty run.
func NewSums() Sums {
	zero := proofbound.PointInterval(new(big.Rat))
	out := Sums{Wall: zero}
	for i := range out.Moments {
		out.Moments[i] = zero
	}
	return out
}

// Chord adds the straight step from p to q, with no wall over it.
func (s *Sums) Chord(p, q Point) {
	exact := momentline.ExactChordMoments(p[0], p[1], q[0], q[1], freeform.MomentSecondOrder)
	for i, v := range exact.Fields() {
		s.Moments[i] = proofbound.IntervalAdd(s.Moments[i], proofbound.PointInterval(v))
	}
}

// Line adds the straight step from p to q and the wall under e over it.
func (s *Sums) Line(e End, p, q Point) bool {
	length, ok := LineLength(p, q)
	if !ok {
		return false
	}
	s.Chord(p, q)
	mean := new(big.Rat).Add(e.Level(p[0], p[1]), e.Level(q[0], q[1]))
	s.wall(e, proofbound.IntervalScale(length, mean.Mul(mean, big.NewRat(1, 2))), length)
	return true
}

// Arc adds a circular walk and the wall under e over it.
func (s *Sums) Arc(e End, a Circular) bool {
	origin := circularbounds.Point2{}
	area, ok := circularbounds.AreaInterval(a.Seg, origin)
	if !ok {
		return false
	}
	mu, mv, ok := circularbounds.FirstMomentInterval(a.Seg, origin)
	if !ok {
		return false
	}
	uu, uv, vv, ok := circularbounds.SecondMomentInterval(a.Seg, origin)
	if !ok {
		return false
	}
	length, ok := circularbounds.LengthInterval(a.Seg)
	if !ok {
		return false
	}
	u0, v0, ok := a.End(a.T0)
	if !ok {
		return false
	}
	u1, v1, ok := a.End(a.T1)
	if !ok {
		return false
	}
	for i, v := range []proofbound.RatInterval{area, mu, mv, uu, uv, vv} {
		s.Moments[i] = proofbound.IntervalAdd(s.Moments[i], v)
	}
	// Along the arc the height is that of the centre plus r·(A cos + B sin), whose integral is r times A·dv - B·du.
	swing := proofbound.IntervalSub(proofbound.IntervalScale(proofbound.IntervalSub(v1, v0), e.A),
		proofbound.IntervalScale(proofbound.IntervalSub(u1, u0), e.B))
	swing = proofbound.IntervalMul(swing, a.Radius)
	if a.T0 > a.T1 {
		swing = proofbound.IntervalScale(swing, big.NewRat(-1, 1))
	}
	s.wall(e, proofbound.IntervalAdd(proofbound.IntervalScale(length, e.Level(a.U, a.V)), swing), length)
	return true
}

// wall adds a wall of a run of the given length. A shift of the end by Delta moves its area by Delta times the length.
func (s *Sums) wall(e End, area, length proofbound.RatInterval) {
	if e.Delta != 0 {
		area = proofbound.IntervalWiden(area, new(big.Rat).Mul(e.delta(), length.Hi))
	}
	s.Wall = proofbound.IntervalAdd(s.Wall, area)
}

// Segment adds one recorded line, arc or circle.
func (s *Sums) Segment(e End, seg sectionrecord.CurveSegment) bool {
	if line, ok := seg.(sectionrecord.LineSeg); ok {
		p, q := LineEnds(line)
		return p[0] != nil && p[1] != nil && q[0] != nil && q[1] != nil && s.Line(e, p, q)
	}
	c, ok := CircularOf(seg)
	return ok && s.Arc(e, c)
}

// Under integrates e's level times (1, u, v) over the region of s, without Delta.
func (s Sums) Under(e End) (volume, mu, mv proofbound.RatInterval) {
	add, scale := proofbound.IntervalAdd, proofbound.IntervalScale
	volume = add(add(scale(s.Moments[1], e.A), scale(s.Moments[2], e.B)), scale(s.Moments[0], e.C))
	mu = add(add(scale(s.Moments[3], e.A), scale(s.Moments[4], e.B)), scale(s.Moments[1], e.C))
	mv = add(add(scale(s.Moments[4], e.A), scale(s.Moments[5], e.B)), scale(s.Moments[2], e.C))
	return volume, mu, mv
}

// Solid is the volume between the section and an end over it, and its first moments along u, v and the sweep.
type Solid struct {
	Volume proofbound.RatInterval
	First  [3]proofbound.RatInterval
}

// Solid reads the solid under e. s must be a closed run round a region of one sign, over which e's level has one sign, and
// reach must bound |u| and |v| there. Delta moves the end by at most itself over that region, which bounds what it adds.
func (s Sums) Solid(e End, reach *big.Rat) Solid {
	add, scale := proofbound.IntervalAdd, proofbound.IntervalScale
	volume, mu, mv := s.Under(e)
	third := scale(add(add(scale(mu, e.A), scale(mv, e.B)), scale(volume, e.C)), big.NewRat(1, 2))
	out := Solid{Volume: volume, First: [3]proofbound.RatInterval{mu, mv, third}}
	if e.Delta == 0 {
		return out
	}
	d := e.delta()
	shell := new(big.Rat).Mul(d, proofbound.IntervalAbsUpper(s.Moments[0]))
	out.Volume = proofbound.IntervalWiden(volume, shell)
	side := new(big.Rat).Mul(shell, reach)
	out.First[0], out.First[1] = proofbound.IntervalWiden(mu, side), proofbound.IntervalWiden(mv, side)
	// Half the change of the squared level: Delta times the level, and half of Delta squared.
	up := new(big.Rat).Mul(d, proofbound.IntervalAbsUpper(volume))
	out.First[2] = proofbound.IntervalWiden(third, up.Add(up, new(big.Rat).Mul(new(big.Rat).Mul(shell, d), big.NewRat(1, 2))))
	return out
}
