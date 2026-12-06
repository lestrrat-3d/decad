package saddlecanal

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// ProveExteriorWindow checks the support inequalities for a local collar
// replacement. The builder must identify both source arcs as the only outer
// boundary in the XY window and bind the held rim to those same walks.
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
