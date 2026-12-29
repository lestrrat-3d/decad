package chamferarea

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// point is an exact point or direction of a section's plane.
type point [2]*big.Rat

// section is a prism's recorded profile in exact numbers.
type section struct {
	// corners walks the outer loop; holes are whole circles.
	corners []point
	holes   []struct {
		centre point
		radius *big.Rat
	}
	// area is the area inside the outer loop.
	area *big.Rat
}

// sectionOf reads p where it denotes the exact extrusion of its recorded
// floats: unmoved, with no displacement, on a frame of signed coordinate axes,
// with a line-only outer loop and whole circles for holes.
func sectionOf(p prismrecord.Payload) (section, bool) {
	var s section
	if p.SurfaceResult || p.Xform != r3.Identity() || p.SectionDelta != 0 || p.Z0Delta != 0 || p.Z1Delta != 0 ||
		p.Carriers != nil || p.ExactCarriers != nil || p.Rounded != nil || !signedAxes(p.Frame) || !(p.Z1 > p.Z0) ||
		proofbound.IsNonFinite(p.Z0) || proofbound.IsNonFinite(p.Z1) ||
		len(p.Profile.Outer.Segments) < 3 || len(p.Profile.Outer.Segments) > loopLimit || len(p.Profile.Holes) > loopLimit {
		return s, false
	}
	for _, level := range [2]struct {
		held    float64
		denoted *big.Rat
	}{{p.Z0, p.DenotedZ0()}, {p.Z1, p.DenotedZ1()}} {
		if level.denoted == nil || level.denoted.Cmp(proof.FloatRat(level.held)) != 0 {
			return s, false
		}
	}
	var ok bool
	if s.corners, ok = cornersOf(p.Profile.Outer); !ok {
		return s, false
	}
	twice := new(big.Rat)
	for i, q := range s.corners {
		twice.Add(twice, cross(q, s.corners[(i+1)%len(s.corners)]))
	}
	s.area = twice.Abs(twice).Quo(twice, big.NewRat(2, 1))
	for _, loop := range p.Profile.Holes {
		if len(loop.Segments) != 1 {
			return s, false
		}
		c, ok := loop.Segments[0].(sectionrecord.CircleSeg)
		if !ok || !whole(c.TStart, c.TEnd) || c.Radius.Unit() != units.Millimeter {
			return s, false
		}
		centre, ok := pointOf(c.Center)
		radius := proof.FloatRat(c.Radius.Base())
		if !ok || radius == nil || radius.Sign() <= 0 {
			return s, false
		}
		s.holes = append(s.holes, struct {
			centre point
			radius *big.Rat
		}{centre, radius})
	}
	return s, true
}

// cornersOf is the corners a loop of whole line segments walks.
func cornersOf(loop sectionrecord.LoopRecord) ([]point, bool) {
	out := make([]point, 0, len(loop.Segments))
	var first, last sectionrecord.Point2
	for i, seg := range loop.Segments {
		line, ok := seg.(sectionrecord.LineSeg)
		if !ok || !whole(line.TStart, line.TEnd) {
			return nil, false
		}
		from, to := line.Start, line.End
		if line.TStart == 1 {
			from, to = to, from
		}
		q, ok := pointOf(from)
		if !ok || from == to || i > 0 && from != last {
			return nil, false
		}
		if i == 0 {
			first = from
		}
		out, last = append(out, q), to
	}
	return out, last == first
}

func whole(start, end float64) bool { return start == 0 && end == 1 || start == 1 && end == 0 }

func pointOf(p sectionrecord.Point2) (point, bool) {
	q := point{proof.FloatRat(p.U), proof.FloatRat(p.V)}
	return q, q[0] != nil && q[1] != nil
}

// signedAxes reports whether f's axes are coordinate axes, so f maps exactly.
func signedAxes(f r3.Frame) bool {
	for _, v := range [3]r3.Vec{f.U(), f.V(), f.N()} {
		zeros := 0
		for _, x := range [3]float64{v.X, v.Y, v.Z} {
			switch x {
			case 0:
				zeros++
			case 1, -1:
			default:
				return false
			}
		}
		if zeros != 2 {
			return false
		}
	}
	o := f.Origin()
	return proofbound.FiniteVec(o)
}

func sub(a, b point) point { return point{new(big.Rat).Sub(a[0], b[0]), new(big.Rat).Sub(a[1], b[1])} }

func dot(a, b point) *big.Rat {
	return new(big.Rat).Add(new(big.Rat).Mul(a[0], b[0]), new(big.Rat).Mul(a[1], b[1]))
}

func cross(a, b point) *big.Rat {
	return new(big.Rat).Sub(new(big.Rat).Mul(a[0], b[1]), new(big.Rat).Mul(a[1], b[0]))
}

// prismArea encloses the area of the uncut prism.
func prismArea(p prismrecord.Payload) (proofbound.RatInterval, bool) {
	s, ok := sectionOf(p)
	if !ok {
		return proofbound.RatInterval{}, false
	}
	height := new(big.Rat).Sub(proof.FloatRat(p.Z1), proof.FloatRat(p.Z0))
	two := big.NewRat(2, 1)
	// 2·P + H·ΣL, and π·Σ(2·H·r − 2·r²) for the holes.
	area := proofbound.PointInterval(new(big.Rat).Mul(two, s.area))
	for i, q := range s.corners {
		e := sub(s.corners[(i+1)%len(s.corners)], q)
		length, _ := proofbound.SqrtFixed(dot(e, e))
		area = proofbound.IntervalAdd(area, proofbound.IntervalScale(length, height))
	}
	for _, h := range s.holes {
		k := new(big.Rat).Sub(height, h.radius)
		k.Mul(k, h.radius)
		area = proofbound.IntervalAdd(area, proofbound.IntervalScale(pi(), k.Mul(k, two)))
	}
	return area, true
}

// walls is Σ∫(ρ − b) along the outer loop, ρ the distance from at's axis, once
// at's axis lies inside the loop, every side's line is at least at.b from it
// and every hole lies strictly inside radius at.b.
func (s section) walls(at seat) (proofbound.RatInterval, bool) {
	inside := false
	sum := proofbound.PointInterval(new(big.Rat))
	b2 := square(at.b)
	for i, q0 := range s.corners {
		q1 := s.corners[(i+1)%len(s.corners)]
		e, v0, v1 := sub(q1, q0), sub(q0, at.axis), sub(q1, at.axis)
		if (v0[1].Sign() > 0) != (v1[1].Sign() > 0) {
			// The side crosses the axis's row; count it where it does so to the right.
			if cross(v0, v1).Sign() == v1[1].Cmp(v0[1]) {
				inside = !inside
			}
		}
		l2, k := dot(e, e), cross(v0, e)
		k.Abs(k)
		if k.Sign() == 0 || square(k).Cmp(new(big.Rat).Mul(b2, l2)) < 0 {
			return sum, false
		}
		length, _ := proofbound.SqrtFixed(l2)
		end := func(v point) proofbound.RatInterval {
			d := dot(v, e)
			r, _ := proofbound.SqrtFixed(dot(v, v))
			// d·r/(2L) = d·r·L/(2L²)
			head := proofbound.IntervalScale(proofbound.IntervalMul(r, length), new(big.Rat).Quo(d, new(big.Rat).Add(l2, l2)))
			u := proofbound.PointInterval(new(big.Rat).Quo(d, k))
			tail := proofbound.IntervalScale(proofbound.AsinhInterval(u), new(big.Rat).Quo(square(k), new(big.Rat).Add(l2, l2)))
			return proofbound.IntervalAdd(head, tail)
		}
		side := proofbound.IntervalSub(end(v1), end(v0))
		sum = proofbound.IntervalAdd(sum, proofbound.IntervalSub(side, proofbound.IntervalScale(length, at.b)))
	}
	for _, h := range s.holes {
		gap := new(big.Rat).Sub(at.b, h.radius)
		off := sub(h.centre, at.axis)
		if gap.Sign() <= 0 || dot(off, off).Cmp(square(gap)) >= 0 {
			return sum, false
		}
	}
	return sum, inside
}
