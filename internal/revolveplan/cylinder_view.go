package revolveplan

import (
	"cmp"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// CylinderPrism is the prism record that denotes exactly the solid rp
// denotes, when rp is a plain turned shaft: a full solid revolution of a
// rectangle with one side on the axis (agent-docs/prism-boolean-design.md Part G
// §3 "Revolved shaft as a prism"). It is CylinderSteps' reading of a meridian
// with one step. ok=false is a silent miss.
func (rp Payload) CylinderPrism() (prismrecord.Payload, bool) {
	steps, ok := rp.CylinderSteps()
	if !ok || len(steps) != 1 {
		return prismrecord.Payload{}, false
	}
	return steps[0], true
}

// CylinderSteps is the stack of coaxial circular prism records that denotes
// exactly the solid rp denotes, when rp is a turned shaft, plain or stepped: a
// full solid revolution of a staircase with one side on the axis
// (agent-docs/prism-boolean-design.md Part G §3 "Revolved shaft as a prism"). Each
// prism's section is one circle of its step's radius about the axis, and its
// sweep is the step's span along the axis; the prisms are in order along the
// axis, and each one's Z1 is the next one's Z0 bit for bit. ok=false is a
// silent miss: every condition is an exact comparison of recorded data, and
// any record outside them has no view.
//
// The conditions are a full turn of a solid (not a sheet) with no section
// displacement and no blend roles; an axis along one of the plane's own axes,
// with every axis bound, the radial admission allowance and every snap
// allowance zero; one outer loop of whole lines, each along or across the
// axis, whose lines are exactly the boundary of one staircase (axisStaircase);
// radii the meridian's coordinates state exactly as floats; and a frame that
// r3.NewFrame builds from the plane's axes bit for bit.
func (rp Payload) CylinderSteps() ([]prismrecord.Payload, bool) {
	along, across, axisAt, onV, ok := rp.axisReading()
	if !ok {
		return nil, false
	}
	steps, _, ok := staircase(rp.Profile, along, across, axisAt, axisAt)
	if !ok {
		return nil, false
	}
	for _, s := range steps {
		// A rim within the axis classification tolerance could read as the
		// axis.
		if s.radius <= rp.Ax.SnapTol {
			return nil, false
		}
	}
	frame, center, ok := rp.axisFrame(axisAt, onV)
	if !ok {
		return nil, false
	}
	out := make([]prismrecord.Payload, len(steps))
	for i, s := range steps {
		circle := sectionrecord.CircleSeg{Center: center, Radius: units.Millimeters(s.radius), CCW: true, TStart: 0, TEnd: 1}
		out[i] = prismrecord.Payload{
			Profile: momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{circle}}},
			Frame:   frame,
			Z0:      s.lo,
			Z1:      s.hi,
			Xform:   rp.Xform,
		}
	}
	return out, true
}

// TubeSegments are the meridian segments of a turned tube that the faces of its
// prisms stand for: each step's outer wall, the bore, and the flat faces in
// order along the axis, the two ends among them.
type TubeSegments struct {
	Outer []int
	Bore  int
	Flat  []int
}

// TubeSteps is the stack of coaxial prism records that denotes exactly the
// solid rp denotes, when rp is a turned tube, plain or stepped outside: a full
// solid revolution of a staircase whose straight side is clear of the axis and
// faces it (agent-docs/prism-boolean-design.md Part G §3 "Revolved tube as a prism").
// Each prism's section is the step's outer circle about the axis with the
// bore's circle as its one hole. The conditions are CylinderSteps' own, with
// the bore's line in place of the axis line, and a plane whose held normal is
// the exact cross product of its axes. ok=false is a silent miss.
func (rp Payload) TubeSteps() ([]prismrecord.Payload, TubeSegments, bool) {
	var none TubeSegments
	along, across, axisAt, onV, ok := rp.axisReading()
	if !ok {
		return nil, none, false
	}
	// The bore's line is the nearest to the axis of those along it.
	bore, near := 0.0, math.Inf(1)
	for _, seg := range rp.Profile.Outer.Segments {
		if l, ok := seg.(sectionrecord.LineSeg); ok && across(l.Start) == across(l.End) && math.Abs(across(l.Start)-axisAt) < near {
			bore, near = across(l.Start), math.Abs(across(l.Start)-axisAt)
		}
	}
	radius, ok := exactRadius(bore, axisAt)
	if !ok || radius <= rp.Ax.SnapTol {
		return nil, none, false
	}
	steps, at, ok := staircase(rp.Profile, along, across, bore, axisAt)
	if !ok || (steps[0].rim > bore) != (bore > axisAt) {
		return nil, none, false
	}
	// The revolve turns about its axis with the exact cross product of the plane's
	// U and V (massmoment.RevolveRotation), and the prism reads the held normal.
	u, v, n := proof.DyVec(rp.Frame.U()), proof.DyVec(rp.Frame.V()), proof.DyVec(rp.Frame.N())
	if !proof.DvIsZero(proof.DvSub(proof.DvCross(u, v), n)) {
		return nil, none, false
	}
	frame, center, ok := rp.axisFrame(axisAt, onV)
	if !ok {
		return nil, none, false
	}
	hole := sectionrecord.CircleSeg{Center: center, Radius: units.Millimeters(radius), TStart: 1}
	out := make([]prismrecord.Payload, len(steps))
	for i, s := range steps {
		outer := sectionrecord.CircleSeg{Center: center, Radius: units.Millimeters(s.radius), CCW: true, TStart: 0, TEnd: 1}
		out[i] = prismrecord.Payload{
			Profile: momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{outer}},
				Holes: []sectionrecord.LoopRecord{{Segments: []sectionrecord.CurveSegment{hole}}}},
			Frame: frame, Z0: s.lo, Z1: s.hi, Xform: rp.Xform,
		}
	}
	return out, at, true
}

// exactRadius is the distance of the across coordinate rim from axisAt, where
// that difference is itself a float.
func exactRadius(rim, axisAt float64) (float64, bool) {
	r := math.Abs(rim - axisAt)
	exact := new(big.Rat).SetFloat64(rim)
	from := new(big.Rat).SetFloat64(axisAt)
	if exact == nil || from == nil {
		return 0, false
	}
	exact.Sub(exact, from)
	return r, exact.Abs(exact).Cmp(new(big.Rat).SetFloat64(r)) == 0
}

// axisReading reads how rp's meridian lies about its axis where rp may have a
// prism view: along reads a meridian point's coordinate along the axis, across
// its coordinate across it, and axisAt is the axis line's across coordinate.
// onV is an axis along the plane's V. The conditions are a full turn of a
// solid (not a sheet) with no section displacement, no OriginRest and no blend roles, and an
// axis along one of the plane's own axes, with every axis bound, the radial
// admission allowance and every snap allowance zero.
func (rp Payload) axisReading() (along, across func(sectionrecord.Point2) float64, axisAt float64, onV, ok bool) {
	if !rp.Full || rp.SurfaceResult || rp.OutlineDelta() != 0 || rp.SectionWhole || rp.OriginRest != (r3.Vec{}) ||
		len(rp.BlendSegs) != 0 || rp.DraftCircleCaps || rp.DraftCircleShellRoles {
		return nil, nil, 0, false, false
	}
	ax := rp.Ax
	if ax.AUBound != 0 || ax.AVBound != 0 || ax.DUBound != 0 || ax.DVBound != 0 ||
		ax.RadialAdmitAllow != 0 || ax.Snap != (revolveaxis.SnapAllow{}) {
		return nil, nil, 0, false, false
	}
	u := func(p sectionrecord.Point2) float64 { return p.U }
	v := func(p sectionrecord.Point2) float64 { return p.V }
	switch {
	case (ax.DU == 1 || ax.DU == -1) && ax.DV == 0:
		return u, v, ax.AV, false, true
	case (ax.DV == 1 || ax.DV == -1) && ax.DU == 0:
		return v, u, ax.AU, true, true
	}
	return nil, nil, 0, false, false
}

// axisFrame is the frame of the prism whose sweep runs along rp's axis, with
// the section point the axis passes through. With the axis on the plane's U,
// (V, N, U) is right-handed; with it on V, (N, U, V) is. The point is the
// axis's across coordinate along the plane axis that carries it, zero along
// the plane normal. ok is false unless r3.NewFrame builds the frame from the
// plane's axes bit for bit.
func (rp Payload) axisFrame(axisAt float64, onV bool) (r3.Frame, sectionrecord.Point2, bool) {
	pu, pv, pn := rp.Frame.U(), rp.Frame.V(), rp.Frame.N()
	u, v, n := pv, pn, pu
	center := sectionrecord.Point2{U: axisAt}
	if onV {
		u, v, n = pn, pu, pv
		center = sectionrecord.Point2{V: axisAt}
	}
	frame, err := r3.NewFrame(rp.Frame.Origin(), u, v)
	return frame, center, err == nil && frame.U() == u && frame.V() == v && frame.N() == n
}

// meridianStep is one step of a staircase meridian: its span [lo, hi] along
// the axis, its rim's across coordinate and its radius, and the rim's segment.
type meridianStep struct {
	lo, hi, rim, radius float64
	seg                 int
}

// staircase reads a meridian that is one staircase whose straight side lies at the
// across coordinate base, which is axisAt for a shaft and the bore's for a tube: one outer loop of whole lines, joined end to start bit for bit, each
// along or across the axis and of nonzero length. Exactly one line runs along
// the axis at base, over [lo, hi]. The other lines along the axis, the rims,
// all lie on one side of base, and sorted by their start along it they
// tile [lo, hi] end to start bit for bit, each with a rim different from its
// neighbour's. The lines across the axis, the risers, number one more than
// the rims. Each radius, a rim's distance from axisAt, is admitted only when
// that difference is itself a float.
//
// The risers are then the staircase's: one at lo from base to the first
// rim, one at hi from base to the last, and one at each step boundary
// between the two rims there. The lines along the axis end at 2n+2 distinct
// points for n rims, one line at each, and at each along value two of them
// lie. The loop is a closed walk, so every point it visits is the end of an
// even number of its lines, and each of those points needs an odd number of
// riser ends. The n+1 risers have 2n+2 ends, so each point is the end of
// exactly one riser and no riser ends anywhere else; a riser keeps its along
// value, so it joins the two points at one along value. The meridian is the
// staircase, and its revolution the stack of coaxial cylinders. The one line
// at base is needed: a zero-area spike out along it and back adds two such
// lines whose ends pair with each other.
func staircase(profile momentinput.Profile, along, across func(sectionrecord.Point2) float64,
	base, axisAt float64) ([]meridianStep, TubeSegments, bool) {
	var at TubeSegments
	segs := profile.Outer.Segments
	if len(profile.Holes) != 0 || len(segs) < 4 {
		return nil, at, false
	}
	var axisLines, risers int
	var lo, hi float64
	var steps []meridianStep
	for i, seg := range segs {
		l, ok := seg.(sectionrecord.LineSeg)
		if !ok || l.TStart != 0 || l.TEnd != 1 {
			return nil, at, false
		}
		next, ok := segs[(i+1)%len(segs)].(sectionrecord.LineSeg)
		if !ok || next.Start != l.End {
			return nil, at, false
		}
		alongSame := along(l.Start) == along(l.End)
		acrossSame := across(l.Start) == across(l.End)
		switch {
		case alongSame == acrossSame:
			// Zero length or slanted.
			return nil, at, false
		case acrossSame && across(l.Start) == base:
			at.Bore = i
			axisLines++
			lo, hi = min(along(l.Start), along(l.End)), max(along(l.Start), along(l.End))
		case acrossSame:
			steps = append(steps, meridianStep{
				lo: min(along(l.Start), along(l.End)), hi: max(along(l.Start), along(l.End)), rim: across(l.Start), seg: i,
			})
		default:
			risers++
			at.Flat = append(at.Flat, i)
		}
	}
	if axisLines != 1 || len(steps) == 0 || risers != len(steps)+1 {
		return nil, at, false
	}
	slices.SortFunc(steps, func(a, b meridianStep) int {
		switch {
		case a.lo != b.lo:
			return cmp.Compare(a.lo, b.lo)
		default:
			return cmp.Compare(a.hi, b.hi)
		}
	})
	if steps[0].lo != lo || steps[len(steps)-1].hi != hi {
		return nil, at, false
	}
	above := steps[0].rim > base
	for i := range steps {
		s := &steps[i]
		if (s.rim > base) != above {
			return nil, at, false
		}
		if i > 0 && (steps[i-1].hi != s.lo || steps[i-1].rim == s.rim) {
			return nil, at, false
		}
		radius, ok := exactRadius(s.rim, axisAt)
		if !ok {
			return nil, at, false
		}
		s.radius = radius
	}
	for _, s := range steps {
		at.Outer = append(at.Outer, s.seg)
	}
	slices.SortFunc(at.Flat, func(a, b int) int {
		return cmp.Compare(along(segs[a].(sectionrecord.LineSeg).Start), along(segs[b].(sectionrecord.LineSeg).Start)) //nolint:forcetypeassert // read as lines above
	})
	return steps, at, true
}

// axisView is axisReading with the frame and centre of the circles about the axis (axisFrame): a meridian point's
// coordinate along the axis and across it, and the axis line's own across coordinate.
type axisView struct {
	along, across func(sectionrecord.Point2) float64
	at            float64
	frame         r3.Frame
	center        sectionrecord.Point2
	xform         r3.Transform
}

// axisView holds the conditions of CylinderSteps on the turn, the axis and the frame.
func (rp Payload) axisView() (axisView, bool) {
	along, across, at, onV, ok := rp.axisReading()
	if !ok {
		return axisView{}, false
	}
	frame, center, ok := rp.axisFrame(at, onV)
	if !ok {
		return axisView{}, false
	}
	return axisView{along: along, across: across, at: at, frame: frame, center: center, xform: rp.Xform}, true
}

// prism is the cylinder about the axis that s states.
func (v axisView) prism(s meridianStep) prismrecord.Payload {
	circle := sectionrecord.CircleSeg{Center: v.center, Radius: units.Millimeters(s.radius), CCW: true, TStart: 0, TEnd: 1}
	return prismrecord.Payload{
		Profile: momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{circle}}},
		Frame:   v.frame,
		Z0:      s.lo,
		Z1:      s.hi,
		Xform:   v.xform,
	}
}
