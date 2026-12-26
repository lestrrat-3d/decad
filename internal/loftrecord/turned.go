package loftrecord

import (
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/extent"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// circleSection is one recorded section that is a single whole circle, with
// its centre as the exact sum the record states.
type circleSection struct {
	center [3]*big.Rat
	radius float64
	ccw    bool
}

// circleOf reads a section that is one whole circle without holes. It reports
// false for any other section and for a radius no float64 holds.
func circleOf(profile momentinput.Profile, plane sectionrecord.PlaneRecord) (circleSection, bool) {
	if len(profile.Holes) != 0 || len(profile.Outer.Segments) != 1 {
		return circleSection{}, false
	}
	seg, ok := profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok || seg.TStart != 0 || seg.TEnd != 1 {
		return circleSection{}, false
	}
	exact := extent.ExactConversion(seg.Radius, units.Millimeter)
	if exact == nil || exact.Sign() <= 0 {
		return circleSection{}, false
	}
	radius, held := exact.Float64()
	if !held || math.IsInf(radius, 0) {
		return circleSection{}, false
	}
	cu, cv := proof.FloatRat(seg.Center.U), proof.FloatRat(seg.Center.V)
	if cu == nil || cv == nil {
		return circleSection{}, false
	}
	out := circleSection{radius: radius, ccw: seg.CCW}
	o, u, v := components(plane.Origin), components(plane.U), components(plane.V)
	for i := range 3 {
		oi, ui, vi := proof.FloatRat(o[i]), proof.FloatRat(u[i]), proof.FloatRat(v[i])
		if oi == nil || ui == nil || vi == nil {
			return circleSection{}, false
		}
		out.center[i] = oi.Add(oi, ui.Mul(ui, cu))
		out.center[i].Add(out.center[i], vi.Mul(vi, cv))
	}
	return out, true
}

func components(v r3.Vec) [3]float64 { return [3]float64{v.X, v.Y, v.Z} }

// exactBasis reports whether the held u, v and n are exactly orthonormal.
func exactBasis(u, v, n r3.Vec) bool {
	var m [3][3]*big.Rat
	for i, axis := range [3][3]float64{components(u), components(v), components(n)} {
		for k, c := range axis {
			if m[k][i] = proof.FloatRat(c); m[k][i] == nil {
				return false
			}
		}
	}
	return massmoment.OrthonormalityDefect(m).Sign() == 0
}

// coaxialCircles reads recorded sections as whole circles about one line along
// the common plane normal, all starting at one angle and walked the same way.
// levels[i] is section i's height over section 0 along frame's normal.
//
// Every condition is decided on the recorded numbers without rounding: the
// planes share U and V, these and the normal are exactly orthonormal, and each
// centre is section 0's plus an exactly held multiple of the held normal. A
// section that only nearly meets one is refused here, so the turned body
// denotes exactly the ruled one. Without the exact basis it would not: the
// circle reaches along the held V, and the turn along the held normal × U.
func coaxialCircles(profiles []momentinput.Profile, planes []sectionrecord.PlaneRecord, frame r3.Frame) (
	origin r3.Vec, radii, levels []float64, ok bool) {
	none := func() (r3.Vec, []float64, []float64, bool) { return r3.Vec{}, nil, nil, false }
	if len(planes) == 0 || !exactBasis(planes[0].U, planes[0].V, frame.N()) {
		return none()
	}
	normal := components(frame.N())
	along := 0
	for i, n := range normal {
		if math.Abs(n) > math.Abs(normal[along]) {
			along = i
		}
	}
	lead := proof.FloatRat(normal[along])
	if lead == nil || lead.Sign() == 0 {
		return none()
	}
	var first circleSection
	for i, profile := range profiles {
		section, ok := circleOf(profile, planes[i])
		if !ok || planes[i].U != planes[0].U || planes[i].V != planes[0].V {
			return none()
		}
		if i == 0 {
			first = section
			var at [3]float64
			for k, c := range section.center {
				held := false
				if at[k], held = c.Float64(); !held {
					return none()
				}
			}
			origin = r3.NewVec(at[0], at[1], at[2])
		}
		if section.ccw != first.ccw {
			return none()
		}
		height := new(big.Rat).Sub(section.center[along], first.center[along])
		height.Quo(height, lead)
		level, held := height.Float64()
		if !held {
			return none()
		}
		for k, n := range normal {
			step := proof.FloatRat(n)
			if step == nil {
				return none()
			}
			step.Mul(step, height)
			if step.Add(step, first.center[k]).Cmp(section.center[k]) != 0 {
				return none()
			}
		}
		radii, levels = append(radii, section.radius), append(levels, level)
	}
	return origin, radii, levels, true
}

// TurnedSections builds the smooth loft through three whole coaxial circles as
// the full turn of its half section (agent-docs/loft-sections-design.md §15).
// ok is false for any other sections, and where the half section is not exact.
func TurnedSections(ctx context.Context, env topo.Env, profiles []momentinput.Profile, planes []sectionrecord.PlaneRecord) (
	*topo.Body, bool, error) {
	if len(profiles) != 3 || len(planes) != 3 {
		return nil, false, nil
	}
	frame, err := r3.NewFrame(planes[0].Origin, planes[0].U, planes[0].V)
	if err != nil {
		return nil, false, nil //nolint:nilerr // the caller's own route refuses the plane
	}
	return turnedCircles(ctx, env, profiles, planes, frame, "side(0,0)")
}

// wallThrough is the outer side of the half section through circles of these
// radii at these levels, which rise from zero. Two circles, and three on one
// line, take that line. Any other three at equal steps take the one parabola in
// height through them, whose middle control value must be held exactly and not
// be negative. It then stays off the axis, because both ends are positive.
func wallThrough(radii, levels []float64) (sectionrecord.CurveSegment, bool) {
	last := len(radii) - 1
	from, to := sectionrecord.Point2{U: radii[0]}, sectionrecord.Point2{U: radii[last], V: levels[last]}
	line := sectionrecord.LineSeg{Start: from, End: to, TEnd: 1}
	if last == 1 {
		return line, true
	}
	r0, r1, r2 := proof.FloatRat(radii[0]), proof.FloatRat(radii[1]), proof.FloatRat(radii[2])
	h1, h2 := proof.FloatRat(levels[1]), proof.FloatRat(levels[2])
	if last != 2 || r0 == nil || r1 == nil || r2 == nil || h1 == nil || h2 == nil {
		return nil, false
	}
	rise, run := new(big.Rat).Sub(r1, r0), new(big.Rat).Sub(r2, r0)
	if rise.Mul(rise, h2).Cmp(run.Mul(run, h1)) == 0 {
		return line, true
	}
	if new(big.Rat).Add(h1, h1).Cmp(h2) != 0 {
		return nil, false
	}
	half := new(big.Rat).Add(r0, r2)
	half.Mul(half, big.NewRat(1, 2))
	middle, held := new(big.Rat).Sub(new(big.Rat).Add(r1, r1), half).Float64()
	if !held || middle < 0 {
		return nil, false
	}
	return sectionrecord.NURBSSeg{
		Degree: 2, Control: []sectionrecord.Point2{from, {U: middle, V: levels[1]}, to},
		Knots: []float64{0, 0, 0, 1, 1, 1}, Weights: []float64{1, 1, 1}, TEnd: 1,
	}, true
}

// turnedCircles builds the loft of whole coaxial circles as the full turn
// of its half section (agent-docs/loft-design.md §21), its wall named by side.
// ok is false for any other sections, and where the turned body does
// not build or states no finite volume, so the caller's own route answers those.
func turnedCircles(ctx context.Context, env topo.Env, profiles []momentinput.Profile, planes []sectionrecord.PlaneRecord,
	frame r3.Frame, side string) (*topo.Body, bool, error) {
	origin, radii, levels, ok := coaxialCircles(profiles, planes, frame)
	if !ok || len(radii) < 2 {
		return nil, false, nil
	}
	axis := frame.N()
	if levels[1] < 0 {
		axis = axis.Scale(-1)
		for i := range levels {
			levels[i] = -levels[i]
		}
		levels[0] = 0
	}
	for i := range levels[1:] {
		if levels[i] >= levels[i+1] {
			return nil, false, nil
		}
	}
	wall, ok := wallThrough(radii, levels)
	if !ok {
		return nil, false, nil
	}
	top := len(radii) - 1
	half, err := r3.NewFrame(origin, frame.U(), axis)
	if err != nil {
		return nil, false, nil //nolint:nilerr // the caller's own route answers
	}
	low, high := sectionrecord.Point2{}, sectionrecord.Point2{V: levels[top]}
	profile := momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{
		sectionrecord.LineSeg{Start: low, End: sectionrecord.Point2{U: radii[0]}, TEnd: 1},
		wall,
		sectionrecord.LineSeg{Start: sectionrecord.Point2{U: radii[top], V: levels[top]}, End: high, TEnd: 1},
		sectionrecord.LineSeg{Start: high, End: low, TEnd: 1},
	}}}
	work := freeform.NewFreeformWork()
	// The axis runs against the frame's second direction, which puts the
	// region on the side ResolveAxisSide keeps without turning the axis.
	ax, keep, err := revolveplan.ResolveAxisSide(ctx, profile, revolveaxis.Line2{DV: -1}, work)
	if err != nil || keep < 0 {
		return nil, false, ctx.Err()
	}
	name := func(role string) []provenance.Ref { return []provenance.Ref{{Producer: env.Ref, Role: role}} }
	body, err := revolveplan.Build(ctx, env, revolveplan.Payload{
		Profile: profile, Frame: half, Ax: ax, Phi1: 2 * math.Pi, Full: true,
		Den: revolveangle.FullTurn(), Xform: r3.Identity(), RadialProof: ax.RadialProof,
		SourceSideOrigins: [][][]provenance.Ref{{name(provenance.RoleCapStart), name(side), name(provenance.RoleCapEnd)}},
	}, work)
	if err != nil || body == nil || proofbound.IsNonFinite(body.Volume.Value.Base()) || proofbound.IsNonFinite(body.Volume.Bound.Base()) {
		return nil, false, ctx.Err()
	}
	return body, true, ctx.Err()
}
