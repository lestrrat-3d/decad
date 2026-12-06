package saddlecanal

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// ProveExteriorAttachmentWindow checks the planar miter attachments against
// the same window as the pipe, after ProveExteriorWindow accepts it.
// The return value bounds their total area.
func (s ExteriorCollar) ProveExteriorAttachmentWindow(source ExteriorCapsuleDeparture, lo, hi r3.Vec) (float64, error) {
	var area float64
	for _, a := range source.joins {
		if a.reach == 0 {
			continue
		}
		move := intervaljet.Interval{Lo: -a.reach, Hi: a.reach}
		z := a.z.Add(move)
		if z.Lo > hi.Z {
			// This arm attachment is removed by the upper cap trim.
			continue
		}
		x := a.x.Add(move)
		if !(lo.Z < z.Lo && z.Hi < hi.Z && lo.X < x.Lo && x.Hi < hi.X &&
			lo.X < a.centreX.Lo && a.centreX.Hi < hi.X) {
			return 0, exteriorJoinRefusal()
		}
		// Their sweep level is the common ball centre's Y. The window
		// proof puts each base graph above lo.Y. Its outward offset
		// graph rises with the radius, and the cap extrema put it at
		// or below hi.Y. Both rails and the planar patch share that level.
		diameter := proofbound.ProductUpper(2, a.reach)
		area = proofbound.AbsSumUpper(area, proofbound.ProductUpper(diameter, diameter))
	}
	if proofbound.IsNonFinite(area) {
		return 0, exteriorJoinRefusal()
	}
	return area, nil
}

// ProveExteriorWindow checks the support inequalities for a local collar
// replacement. The builder must prove the two wall walks with
// ProveExteriorWallWalks and bind the held replacement to the reference rim.
//
// sectionError encloses both arm sections against the nominal capsule in XZ.
// The portion of either arm section at or below hi.Z lies strictly between the
// lateral window sides. The two nominal wall graphs cross the full window and
// stand above lo.Y. The builder checks the held base is above lo.Y separately.
func (s ExteriorCollar) ProveExteriorWindow(lo, hi r3.Vec, sectionError float64) error {
	if !s.admitted() || !proofbound.FiniteVec(lo) || !proofbound.FiniteVec(hi) ||
		!(lo.Y < hi.Y && lo.Z < hi.Z && lo.X < s.WallOrigins[0].X && s.WallOrigins[0].X < hi.X) ||
		!(sectionError >= 0 && sectionError < s.CapsuleRadius) {
		return fmt.Errorf("%w: invalid exterior collar replacement window", decaderr.ErrUnsupported)
	}
	if !s.clearsCaps(ExteriorCollarCaps{Bottom: lo.Z, Top: hi.Z, Front: hi.Y}) {
		return fmt.Errorf("%w: exterior collar cannot stay inside the cap planes", decaderr.ErrUnsupported)
	}
	for side, edge := range [2]float64{lo.X, hi.X} {
		p := intervaljet.Point
		o := s.WallOrigins[side]
		d := p(edge).Sub(p(o.X))
		h, ok := p(s.WallRadii[side]).Sq().Sub(d.Sq()).Sqrt()
		if !ok || !h.FiniteOrdered() || h.Lo <= 0 || h.Add(p(o.Y)).Lo <= lo.Y {
			return fmt.Errorf("%w: exterior collar wall %d leaves the back of the window", decaderr.ErrUnsupported, side)
		}
	}
	if !s.armSectionClearsSide(-1, -lo.X, hi.Z, sectionError) ||
		!s.armSectionClearsSide(1, hi.X, hi.Z, sectionError) {
		return fmt.Errorf("%w: exterior collar arm reaches a lateral side of the window", decaderr.ErrUnsupported)
	}
	return nil
}

// armSectionClearsSide bounds signed X over the capsule restricted to Z <= top.
// Any nonnegative slope k gives X <= k*top + support(1, -k) in that half-plane.
// Try the axis direction and the direction normal to the spine if it can use
// the clipping plane. The support of a capsule is an endpoint plus a disk.
func (s ExteriorCollar) armSectionClearsSide(sign, edge, top, sectionError float64) bool {
	p := intervaljet.Point
	a, b := s.SpineStart, s.SpineEnd
	dx := p(sign * b.X).Sub(p(sign * a.X))
	dz := p(b.Z).Sub(p(a.Z))
	var slope float64
	if r, ok := dx.Div(dz); ok && r.FiniteOrdered() && r.Lo > 0 {
		slope = r.Lo
	}
	for _, k := range [2]float64{0, slope} {
		ik := p(k)
		length, ok := p(1).Add(ik.Sq()).Sqrt()
		if !ok || !length.FiniteOrdered() {
			continue
		}
		reach := p(s.CapsuleRadius).Add(p(sectionError)).Mul(length)
		support := func(v r3.Vec) intervaljet.Interval {
			// Recenter the support plane on the cap level to reduce rounding
			// for a translated chart.
			return p(sign * v.X).Add(ik.Mul(p(top).Sub(p(v.Z)))).Add(reach)
		}
		if max(support(a).Hi, support(b).Hi) < edge {
			return true
		}
	}
	return false
}

// ExteriorRimChord is one edge of the original base's certified bottom rim.
// Walk is its source section index. Bound is the two-sided source face bound
// for the original swept wall, whose bottom rim is the chord.
type ExteriorRimChord struct {
	A, B  r3.Vec
	Walk  int
	Bound float64
}

// ProveExteriorWallWalks reads the exact portions of two outer arcs exposed in
// the XY window. The builder supplies the complete certified rim of the
// authenticated single-loop XY prism, including the walk index of each chord.
// arcs names the left and right arc indices in that loop.
func (s ExteriorCollar) ProveExteriorWallWalks(loop sectionrecord.LoopRecord, origin sectionrecord.Point2,
	arcs [2]int, rim []ExteriorRimChord, lo, hi r3.Vec,
) error {
	if arcs[0] == arcs[1] || len(rim) == 0 || !proofbound.FiniteVec(lo) || !proofbound.FiniteVec(hi) {
		return exteriorWalkRefusal()
	}
	for i, j := range arcs {
		if j < 0 || j >= len(loop.Segments) {
			return exteriorWalkRefusal()
		}
		arc, ok := loop.Segments[j].(sectionrecord.ArcSeg)
		if !ok || !s.exteriorWallWalk(arc, origin, i, lo, hi) {
			return exteriorWalkRefusal()
		}
	}
	for _, chord := range rim {
		if chord.Walk == arcs[0] || chord.Walk == arcs[1] {
			continue
		}
		if chord.Walk < 0 || chord.Walk >= len(loop.Segments) || !(chord.Bound >= 0) ||
			proofbound.IsNonFinite(chord.Bound) || !proofbound.FiniteVec(chord.A) || !proofbound.FiniteVec(chord.B) {
			return exteriorWalkRefusal()
		}
		d := intervaljet.Interval{Lo: -chord.Bound, Hi: chord.Bound}
		x := intervaljet.Point(chord.A.X).Hull(intervaljet.Point(chord.B.X)).Add(d)
		y := intervaljet.Point(chord.A.Y).Hull(intervaljet.Point(chord.B.Y)).Add(d)
		if x.Hi >= lo.X && x.Lo <= hi.X && y.Hi >= lo.Y && y.Lo <= hi.Y {
			return fmt.Errorf("%w: exterior collar window reaches another source walk", decaderr.ErrUnsupported)
		}
	}
	return nil
}

func (s ExteriorCollar) exteriorWallWalk(arc sectionrecord.ArcSeg, origin sectionrecord.Point2,
	side int, lo, hi r3.Vec,
) bool {
	for _, p := range [4]sectionrecord.Point2{arc.Center, arc.Start, arc.End, origin} {
		if proofbound.IsNonFinite(p.U) || proofbound.IsNonFinite(p.V) {
			return false
		}
	}
	o, radius := s.WallOrigins[side], s.WallRadii[side]
	if !proofbound.FiniteVec(o) || !(radius > 0) || proofbound.IsNonFinite(radius) ||
		!(lo.Y > o.Y) || arc.TStart != 0 || arc.TEnd != 1 {
		return false
	}
	atJoin, other, sign, edge := arc.Start, arc.End, -1.0, lo.X
	if side == 1 {
		atJoin, other, sign, edge = arc.End, arc.Start, 1, hi.X
	}
	rat := proofarith.FloatRat
	add := func(a, b float64) *big.Rat { return new(big.Rat).Add(rat(a), rat(b)) }
	if add(arc.Center.U, origin.U).Cmp(rat(o.X)) != 0 ||
		add(arc.Center.V, origin.V).Cmp(rat(o.Y)) != 0 ||
		atJoin.U != arc.Center.U || add(atJoin.V, origin.V).Cmp(add(o.Y, radius)) != 0 {
		return false
	}
	dx := new(big.Rat).Sub(rat(other.U), rat(arc.Center.U))
	dy := new(big.Rat).Sub(rat(other.V), rat(arc.Center.V))
	rr := new(big.Rat).Mul(rat(radius), rat(radius))
	squared := new(big.Rat).Add(new(big.Rat).Mul(dx, dx), new(big.Rat).Mul(dy, dy))
	if squared.Cmp(rr) != 0 || sign*float64(dx.Sign()) < 0 || atJoin == other {
		return false
	}
	// This exact CCW arc is one-sided. An end in the lower half means the
	// walk covers the whole upper quadrant. Otherwise the end's X must
	// reach the side of the window.
	return dy.Sign() <= 0 || sign*float64(add(other.U, origin.U).Cmp(rat(edge))) >= 0
}

func exteriorWalkRefusal() error {
	return fmt.Errorf("%w: exterior collar cannot authenticate its two circular wall walks", decaderr.ErrUnsupported)
}

// ProveExteriorCapOutsideWindow proves the two oriented held cap domains
// have the same winding outside the window. The two loops run in the same
// direction. Every edge not entirely within the window must be the very
// same directed chord in both loops. The remaining difference is a closed
// chain inside a convex rectangle, with zero winding outside it.
func ProveExteriorCapOutsideWindow(source, held []sectionrecord.Point2, lo, hi sectionrecord.Point2) error {
	if len(source) < 3 || len(held) < 3 || !(lo.U < hi.U && lo.V < hi.V) {
		return exteriorCapWindowRefusal()
	}
	inside := func(p sectionrecord.Point2) bool {
		return p.U >= lo.U && p.U <= hi.U && p.V >= lo.V && p.V <= hi.V
	}
	type edge [2]sectionrecord.Point2
	outside := make(map[edge]struct{}, len(source))
	for i, a := range source {
		b := source[(i+1)%len(source)]
		if inside(a) && inside(b) {
			continue
		}
		key := edge{a, b}
		if _, exists := outside[key]; exists {
			return exteriorCapWindowRefusal()
		}
		outside[key] = struct{}{}
	}
	for i, a := range held {
		b := held[(i+1)%len(held)]
		if inside(a) && inside(b) {
			continue
		}
		key := edge{a, b}
		if _, exists := outside[key]; !exists {
			return exteriorCapWindowRefusal()
		}
		delete(outside, key)
	}
	if len(outside) != 0 {
		return exteriorCapWindowRefusal()
	}
	return nil
}

func exteriorCapWindowRefusal() error {
	return fmt.Errorf("%w: exterior collar cap differs outside its replacement window", decaderr.ErrUnsupported)
}
