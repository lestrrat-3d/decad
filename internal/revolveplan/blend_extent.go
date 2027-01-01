package revolveplan

import (
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/prismextent"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// blendKeepsFarEnd reports that a junction blend's rounding (BlendDelta) leaves the far end of the solid along g where
// the recorded meridian puts it. Along g the solid's far end is the meridian's maximum of f = gu·u + gv·v. It holds
// where an unmoved line (BlendHeld) of constant f states a level F, the recorded meridian reads exactly F, and every
// segment the rounding may move is one of two kinds. A line has two ends that each either lie on such a line at F, as
// the denoted ends then do, or stay below F by more than the rounding can move them. A fillet arc has one end on such a
// line, where the denoted circle is tangent to it, and a centre below F by more than the rounding, so that circle
// stays at or below F. An unmoved segment lies on its own curve, and its ends are ends of its neighbours. So F is the
// denoted maximum too. A false answer proves nothing.
func (rp Payload) blendKeepsFarEnd(ctx context.Context, g r3.Vec) bool {
	b := rp.Basis()
	c0, c1 := rp.Xform.ApplyDir(b.E0).Dot(g), rp.Xform.ApplyDir(b.E1).Dot(g)
	_, m := revolveangle.Extremes(c0, c1, rp.Phi0, rp.Phi1, rp.Full)
	gu, gv := rp.Ax.PlaneDirection(rp.Xform.ApplyDir(b.W).Dot(g), m)
	ru, rv, delta := proof.FloatRat(gu), proof.FloatRat(gv), proof.FloatRat(rp.BlendDelta)
	if ru == nil || rv == nil || delta == nil {
		return false
	}
	f := func(p sectionrecord.Point2) *big.Rat {
		u := new(big.Rat).Mul(ru, proof.FloatRat(p.U))
		return u.Add(u, new(big.Rat).Mul(rv, proof.FloatRat(p.V)))
	}
	type piece struct {
		start, end sectionrecord.Point2
		center     *sectionrecord.Point2 // a fillet arc's
	}
	var moved []piece
	var flat []sectionrecord.LineSeg
	var top *big.Rat
	for li, loop := range append([]sectionrecord.LoopRecord{rp.Profile.Outer}, rp.Profile.Holes...) {
		for i, seg := range loop.Segments {
			held := slices.ContainsFunc(rp.BlendHeld, func(h sectionrecord.CurveSegment) bool { return h == seg })
			line, ok := seg.(sectionrecord.LineSeg)
			whole := ok && min(line.TStart, line.TEnd) == 0 && max(line.TStart, line.TEnd) == 1
			switch {
			case !held && whole:
				moved = append(moved, piece{start: line.Start, end: line.End})
			case !held:
				arc, ok := seg.(sectionrecord.ArcSeg)
				connector := false
				if li < len(rp.BlendSegs) {
					_, connector = rp.BlendSegs[li][i]
				}
				if !ok || !connector || rp.BlendKind != "fillet" || min(arc.TStart, arc.TEnd) != 0 || max(arc.TStart, arc.TEnd) != 1 {
					return false
				}
				moved = append(moved, piece{start: arc.Start, end: arc.End, center: &arc.Center})
			case whole && f(line.Start).Cmp(f(line.End)) == 0:
				at := f(line.Start)
				if top == nil || at.Cmp(top) > 0 {
					top, flat = at, flat[:0]
				}
				if at.Cmp(top) == 0 {
					flat = append(flat, line)
				}
			}
		}
	}
	if top == nil {
		return false
	}
	// Each coordinate of a moved point lies within BlendDelta of the recorded one.
	reach := new(big.Rat).Add(new(big.Rat).Abs(ru), new(big.Rat).Abs(rv))
	reach.Mul(reach, delta)
	below := new(big.Rat).Sub(top, reach)
	onTop := func(p sectionrecord.Point2) bool {
		return slices.ContainsFunc(flat, func(l sectionrecord.LineSeg) bool { return p == l.Start || p == l.End })
	}
	low := func(p sectionrecord.Point2) bool { return f(p).Cmp(below) < 0 }
	for _, m := range moved {
		switch {
		case m.center != nil:
			if !low(*m.center) || !onTop(m.start) && !onTop(m.end) {
				return false
			}
		case !onTop(m.start) && !low(m.start), !onTop(m.end) && !low(m.end):
			return false
		}
	}
	// The held stop is the recorded meridian's own maximum, which a rounded arc can put past F.
	_, hi, bound, err := prismextent.ProfileBoundaryExtremes(ctx, rp.Profile, gu, gv, rp.WorkCounter(), nil)
	return err == nil && bound == 0 && proof.FloatRat(hi).Cmp(top) == 0
}
