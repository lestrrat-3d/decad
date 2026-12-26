package classbgeom

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/freeform"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// This file reads a tool against round walls that run along its sweep
// (agent-docs/prism-boolean-design.md Part G §3 "Tool inside a round wall"). The
// box of a round boss's wall holds every tool inside the boss; its circle does not
// meet one.

// circleSide says where the tool's section lies against a circle.
type circleSide int

const (
	circleMet circleSide = iota // on the circle, or not proven off it
	circleInside
	circleOutside
)

// disk is a circle of the tool's own plane, its radius between lo and hi.
type disk struct {
	at     [2]*big.Rat
	lo, hi *big.Rat
}

func diskOf(seg sectionrecord.CurveSegment) (disk, bool, error) {
	w, err := boundarywalk.WalkOf(seg, freeform.NewFreeformWork())
	if err != nil {
		return disk{}, false, err
	}
	rat := proofarith.FloatRat
	r, bound := rat(w.Radius), rat(w.RadiusBound)
	d := disk{at: [2]*big.Rat{rat(w.CU), rat(w.CV)}}
	if r == nil || bound == nil || d.at[0] == nil || d.at[1] == nil {
		return disk{}, false, nil
	}
	d.lo, d.hi = new(big.Rat).Sub(r, bound), new(big.Rat).Add(r, bound)
	return d, d.lo.Sign() > 0, nil
}

// farther compares the distance between a and b with r, which must not be
// negative.
func farther(a, b [2]*big.Rat, r *big.Rat) int {
	sum := new(big.Rat)
	for i := range a {
		d := new(big.Rat).Sub(a[i], b[i])
		sum.Add(sum, d.Mul(d, d))
	}
	return sum.Cmp(new(big.Rat).Mul(r, r))
}

// side places the tool's section against the circle seg lies on, a segment of
// face f's plane, which lies across the tool's sweep. Every test is exact and
// strict. The section is inside when its outline is: a line by its two ends, a
// curve by its whole circle. It is outside when its box is, or, for one whole
// circle, when the two circles are apart.
func (t ToolRecord) side(f FaceRecord, seg sectionrecord.CurveSegment) (circleSide, error) {
	c, ok, err := diskOf(seg)
	if err != nil || !ok {
		return circleMet, err
	}
	// Both planes hold the same two reference axes, each with its own sign.
	var ref [3]*big.Rat
	for i, at := range c.at {
		ref[f.Axis[i]] = signed(at, f.Sign[i])
	}
	for i := range c.at {
		c.at[i] = signed(ref[t.Axis[i]], t.Sign[i])
	}
	inside := true
	var section Box2
	segments := t.Profile.Outer.Segments
	for i, s := range segments {
		b, err := SegmentBox(s)
		if err != nil {
			return circleMet, err
		}
		if i == 0 {
			section = b
		} else {
			section = Union(section, b)
		}
		if line, ok := s.(sectionrecord.LineSeg); ok {
			for _, p := range []sectionrecord.Point2{line.Start, line.End} {
				end := [2]*big.Rat{proofarith.FloatRat(p.U), proofarith.FloatRat(p.V)}
				inside = inside && farther(end, c.at, c.lo) < 0
			}
			continue
		}
		d, ok, err := diskOf(s)
		if err != nil || !ok {
			return circleMet, err
		}
		room := new(big.Rat).Sub(c.lo, d.hi)
		inside = inside && room.Sign() > 0 && farther(d.at, c.at, room) < 0
		if len(segments) == 1 && farther(d.at, c.at, new(big.Rat).Add(c.hi, d.hi)) > 0 {
			return circleOutside, nil
		}
	}
	if inside {
		return circleInside, nil
	}
	nearest := c.at
	for i := range nearest {
		if nearest[i].Cmp(section.Lo[i]) < 0 {
			nearest[i] = section.Lo[i]
		} else if nearest[i].Cmp(section.Hi[i]) > 0 {
			nearest[i] = section.Hi[i]
		}
	}
	if farther(nearest, c.at, c.hi) > 0 {
		return circleOutside, nil
	}
	return circleMet, nil
}

func signed(x *big.Rat, sign float64) *big.Rat {
	if sign < 0 {
		return new(big.Rat).Neg(x)
	}
	return x
}

// clearOf reports whether face f, which runs along or lies across the tool's
// sweep, is at a positive distance from the tool's tube by a circle of its own: a
// round wall with the section inside or outside its circle, a planar face with
// the section inside a round hole of it, or outside a round outline. A face marked
// Open is clear too: its plane holds the section inside a hole. False
// proves nothing. It is always false without ByCircle.
func (t ToolRecord) clearOf(f FaceRecord) (bool, error) {
	if !t.ByCircle || f.Axis[2] != t.Axis[2] {
		return false, nil
	}
	if f.Open {
		return true, nil
	}
	if f.Region == nil {
		if _, line := f.Wall.(sectionrecord.LineSeg); line {
			return false, nil
		}
		side, err := t.side(f, f.Wall)
		return side != circleMet, err
	}
	for i, loop := range f.loops() {
		side, err := t.loopSide(f, loop)
		if err != nil {
			return false, err
		}
		if i == 0 && side == circleOutside || i > 0 && side == circleInside {
			return true, nil
		}
	}
	return false, nil
}

// loopSide is side for a loop that is one whole circle, and circleMet for any
// other.
func (t ToolRecord) loopSide(f FaceRecord, loop sectionrecord.LoopRecord) (circleSide, error) {
	if len(loop.Segments) != 1 {
		return circleMet, nil
	}
	circle, ok := loop.Segments[0].(sectionrecord.CircleSeg)
	if !ok {
		return circleMet, nil
	}
	return t.side(f, circle)
}

// clearOfBand reports whether the tool is clear of the band b of face f: the
// loop's recorded outline and its contour on the face are whole circles, and the
// section lies inside both or outside both. The band lies between the two.
func (t ToolRecord) clearOfBand(f FaceRecord, b breprecord.LoopBand) (bool, error) {
	loops := f.loops()
	if b.Loop < 0 || b.Loop >= len(loops) {
		return false, nil
	}
	outline, err := t.loopSide(f, b.Orig)
	if err != nil || outline == circleMet {
		return false, err
	}
	contour, err := t.loopSide(f, loops[b.Loop])
	return contour == outline, err
}
