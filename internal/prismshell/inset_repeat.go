package prismshell

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

var errRepeatInset = fmt.Errorf("%w: cannot certify the two bands of an inward tube lining", decaderr.ErrUnsupported)

// repeatDelta adds the denoted cavity to the ordinary held-profile offset
// proof. ShellWallBands has reversed the dilation into a CCW outer rim.
func (in CapShellInput) repeatDelta(ctx context.Context, bands []momentinput.Profile, delta float64) (float64, error) {
	pp := in.Prism
	budget := proofbound.NewWorkBudget(ctx)
	inset, err := pp.InsetSection(budget)
	if err != nil {
		return 0, err
	}
	if inset == nil || in.KeptCaps != 0 || in.Sense != 1 || len(bands) != 2 || len(bands[1].Outer.Segments) != 8 {
		return 0, errRepeatInset
	}
	if err := budget.SpendWork(16); err != nil {
		return 0, err
	}
	// InsetSection checked both ordered four-line loops. Reversal fixes
	// corner zero, so arc i now lines outer corner i.
	var outer, hole [4]sectionrecord.Point2
	for i := range outer {
		side, ok := pp.Profile.Outer.Segments[i].(sectionrecord.LineSeg)
		wall, valid := pp.Profile.Holes[0].Segments[(4-i)%4].(sectionrecord.LineSeg)
		if !ok || !valid {
			return 0, errRepeatInset
		}
		outer[i], hole[i] = side.Start, wall.Start
	}
	exact := proofbound.ExactScalar
	e := inset.LocalBound()
	r := proofbound.MeasuredScalar(in.HeldThickness, in.ThicknessDelta)
	lo, hi := proofbound.BoundedEnds(r)
	if !(lo > 0) {
		return 0, errRepeatInset
	}
	twice := proofbound.ProductUpper(2, hi)
	rim := bands[1].Outer.Segments
	for i, p := range outer {
		q := outer[(i+2)%4]
		c := hole[i]
		wall := func(x, y float64) float64 {
			gap := proofbound.BoundedAbs(proofbound.BoundedSub(exact(x), exact(y)))
			lower, _ := proofbound.BoundedEnds(proofbound.BoundedSub(gap, exact(e)))
			return lower
		}
		if !(wall(p.U, c.U) > twice && wall(p.V, c.V) > twice) {
			return 0, errRepeatInset
		}
		arc, ok := rim[2*i].(sectionrecord.ArcSeg)
		prev, left := rim[(2*i+7)%8].(sectionrecord.LineSeg)
		next, right := rim[2*i+1].(sectionrecord.LineSeg)
		if !ok || !left || !right || arc.Center != c || arc.TStart != 0 || arc.TEnd != 1 ||
			next.TStart != 0 || next.TEnd != 1 {
			return 0, errRepeatInset
		}
		// The quadrant fixes the CCW start and end axes. Check both
		// representations of each junction, including reversal rounding.
		u, v := r, r
		if p.U < q.U {
			u = proofbound.BoundedNeg(u)
		}
		if p.V < q.V {
			v = proofbound.BoundedNeg(v)
		}
		start, end, before, after := arc.Start, arc.End, prev.End, next.Start
		if (p.U < q.U) != (p.V < q.V) {
			start, end, before, after = end, start, after, before
		}
		zero := exact(0)
		reach := max(radiusError(c, start, u, zero), radiusError(c, before, u, zero),
			radiusError(c, end, zero, v), radiusError(c, after, zero, v))
		if !(proofbound.ProductUpper(8, reach) < lo) {
			return 0, errRepeatInset
		}
		// Center translation plus radius and angular motion (modify §8).
		delta = max(delta, proofbound.AbsSumUpper(e, proofbound.ProductUpper(5, reach)))
	}
	mid := func(a, b float64) proofbound.BoundedScalar {
		return proofbound.BoundedMul(proofbound.BoundedAdd(exact(a), exact(b)), exact(0.5))
	}
	u, v := mid(outer[0].U, outer[2].U), mid(outer[0].V, outer[2].V)
	work := freeform.NewFreeformWork()
	for _, band := range bands {
		ig, err := band.EvaluatorIntegralsContext(ctx, freeform.MomentFirstOrder, work)
		if err != nil {
			return 0, err
		}
		if !(ig.Area > ig.AreaBound) {
			return 0, errRepeatInset
		}
		// stackedrecord.regionPart adds SectionDelta to each local
		// centroid coordinate after forming the held quotient.
		gap := func(moment float64, center proofbound.BoundedScalar) float64 {
			diff := proofbound.BoundedSub(exact(moment/ig.Area), center)
			return proofbound.AbsSumUpper(math.Abs(diff.Value), diff.Bound)
		}
		delta = max(delta, gap(ig.Mu, u), gap(ig.Mv, v))
	}
	if proofbound.IsNonFinite(delta) || delta <= 0 {
		return 0, errRepeatInset
	}
	return delta, nil
}

func radiusError(c, point sectionrecord.Point2, u, v proofbound.BoundedScalar) float64 {
	component := func(a, b float64, want proofbound.BoundedScalar) float64 {
		got := proofbound.BoundedSub(proofbound.ExactScalar(a), proofbound.ExactScalar(b))
		diff := proofbound.BoundedSub(got, want)
		return proofbound.AbsSumUpper(math.Abs(diff.Value), diff.Bound)
	}
	return proofbound.AbsSumUpper(component(point.U, c.U, u), component(point.V, c.V, v))
}
