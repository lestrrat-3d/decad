package revolveinset

import (
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/units"
)

// arcWalled reports that a circular arc stands before or after the disc at index disc of segs.
func arcWalled(segs []sectionrecord.CurveSegment, disc int) bool {
	n := len(segs)
	_, before := segs[(disc+n-1)%n].(sectionrecord.ArcSeg)
	_, after := segs[(disc+1)%n].(sectionrecord.ArcSeg)
	return before || after
}

// rimRewriteArc is rimRewrite for a wall that is an arc about a point of the axis and runs from a point of the axis to
// the rim, where the disc begins, as the pocket a ball cuts in the top of a box does. The corner is the exact meeting of
// the disc's line and the wall's circle. It takes an axis that runs exactly along V. The mirrored order, as a pocket in
// the bottom has, is declined: its blend's arc would state its radius from the rounded end on the wall, so the flat face
// could not be proven tangent to it. The results are rimRewrite's.
func rimRewriteArc(ctx context.Context, rp revolveplan.Payload, segs []sectionrecord.CurveSegment, disc int,
	corner CornerBlend) ([]sectionrecord.CurveSegment, int, float64, bool, error) {
	none := func(err error) ([]sectionrecord.CurveSegment, int, float64, bool, error) {
		return nil, 0, 0, false, err
	}
	ax, n := rp.Ax, len(segs)
	axial := ax.DU == 0 && math.Abs(ax.DV) == 1 && ax.AUBound == 0 && ax.DUBound == 0 && ax.DVBound == 0
	flat, line := segs[disc].(sectionrecord.LineSeg)
	// The axis run must be one line, which the rewrite states whole, from the disc's end to the wall's other end.
	at, axisAt := (disc+n-1)%n, (disc+1)%n
	arc, isArc := segs[at].(sectionrecord.ArcSeg)
	run, isRun := segs[axisAt].(sectionrecord.LineSeg)
	// The wall's other end is the arc's own end on the axis, which also gives the exact radius.
	base, level, pole, axisPt := ax.AU, flat.Start.V, arc.Start, flat.End
	if !axial || !line || !isArc || !isRun || n != 3 || flat.End.V != level || flat.TEnd != 1 ||
		arc.TStart != 0 || !(arc.TEnd > 0) || axisPt.U != base || arc.Center.U != base || pole.U != base ||
		run.Start.U != base || run.End.U != base || run.Start != pole && run.End != pole {
		return none(nil)
	}
	walk, err := boundarywalk.WalkOf(flat, freeform.NewFreeformWork())
	if err != nil || !(math.Abs(walk.StartU-base) > math.Abs(walk.EndU-base)) {
		return none(nil)
	}
	rat := func(x float64) *big.Rat { return new(big.Rat).SetFloat64(x) }
	radius := new(big.Rat).Abs(new(big.Rat).Sub(rat(pole.V), rat(arc.Center.V)))
	r, exact := radius.Float64()
	height := new(big.Rat).Sub(rat(level), rat(arc.Center.V))
	square := new(big.Rat).Sub(new(big.Rat).Mul(radius, radius), height.Mul(height, height))
	if !exact || !(r > 0) || square.Sign() <= 0 {
		return none(nil)
	}
	half, ok := proofbound.SqrtFixed(square)
	if !ok {
		return none(nil)
	}
	lo, hi := half.Lo, half.Hi
	if walk.StartU < base {
		lo, hi = new(big.Rat).Neg(half.Hi), new(big.Rat).Neg(half.Lo)
	}
	lo, hi = new(big.Rat).Add(rat(base), lo), new(big.Rat).Add(rat(base), hi)
	across, _ := new(big.Rat).Mul(new(big.Rat).Add(lo, hi), big.NewRat(1, 2)).Float64()
	off := math.Max(proofbound.RatFloatUp(new(big.Rat).Sub(rat(across), lo)), proofbound.RatFloatUp(new(big.Rat).Sub(hi, rat(across))))
	rim := sectionrecord.Point2{U: across, V: level}

	// The material lies outside the circle, beyond the flat face's line from it.
	toPole := sectionrecord.ArcSeg{Center: arc.Center, Start: arc.Start, End: rim, TStart: 1}
	wallWalk, err := boundarywalk.WalkOf(toPole, freeform.NewFreeformWork())
	if err != nil {
		return none(nil)
	}
	length := wallWalk.Length
	out := (across - base) * (length + r) / r
	farRim := sectionrecord.Point2{U: across + out, V: level}
	farPole := sectionrecord.Point2{U: base + out, V: pole.V}
	between := func(a, b sectionrecord.Point2) sectionrecord.LineSeg {
		return sectionrecord.LineSeg{Start: a, End: b, TEnd: 1}
	}
	loop := []sectionrecord.CurveSegment{between(farRim, rim), toPole, between(pole, farPole), between(farPole, farRim)}
	loops, err := offset2d.ProfileCornerLoopsBudget(proofbound.NewWorkBudget(ctx),
		momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: loop}})
	if err != nil || len(loops) != 1 || len(loops[0].Walks) != len(loop) {
		return none(err)
	}
	walks := loops[0].Walks
	// The corner is where the loop's second segment begins.
	ci := slices.IndexFunc(walks, func(w survey2d.SideWalk) bool { return w.Segs[0] == 1 })
	if ci < 0 {
		return none(nil)
	}
	prev := (ci + len(walks) - 1) % len(walks)
	walks[ci].StartU, walks[ci].StartV, walks[ci].StartBound = rim.U, rim.V, proofbound.WalkEndBound{}
	walks[prev].EndU, walks[prev].EndV, walks[prev].EndBound = rim.U, rim.V, proofbound.WalkEndBound{}
	// The charge is read against the wall's own circle, whose radius the pole states exactly.
	carriers := slices.Clone(loop)
	carriers[1] = sectionrecord.CircleSeg{Center: arc.Center, Radius: units.Millimeters(r), TEnd: 1}
	b, charge, ok := corner(sectionrecord.LoopRecord{Segments: carriers}, walks, ci, off)
	if !ok || !(b.CutbackB+charge < length) {
		return none(nil)
	}
	onFlat, onWall := b.FA, b.FB
	// The disc must stay on the cap's exact level, so the foot moves onto it and is charged for the move.
	if lift := math.Abs(onFlat.V - level); lift != 0 {
		charge = proofbound.AbsSumUpper(charge, math.Nextafter(lift, math.Inf(1)))
		onFlat.V = level
	}
	joint, ok := reversed(b.Connector)
	if !ok {
		return none(nil)
	}
	rewritten := slices.Clone(segs)
	rewritten[at] = sectionrecord.ArcSeg{Center: arc.Center, Start: arc.Start, End: onWall, TEnd: 1}
	rewritten[disc], rewritten[axisAt] = between(onFlat, axisPt), between(axisPt, pole)
	return slices.Insert(rewritten, disc, joint), disc, charge, true, nil
}
