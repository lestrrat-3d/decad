package sweeprecord

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/compositesweep"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/sweeparc"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// AxialCut is the exact route for a Cut of a round composite Sweep by a full
// revolution about the line of one of its straight spans
// (agent-docs/sweep-design.md §19). A pair outside §19.1's class returns
// ok=false and no error. Inside the class the span becomes the full revolution
// of its rectangle meridian minus the tool's, through the common-axis revolve
// Boolean, and the composite body replays with that span.
func AxialCut(ctx context.Context, env topo.Env, target, tool *topo.Body) (*topo.Body, bool, error) {
	sp, ok := target.Payload.(Payload)
	if !ok {
		return nil, false, nil
	}
	tp, ok := tool.Payload.(revolveplan.Payload)
	if !ok {
		return nil, false, nil
	}
	radius, ok := axialTarget(sp)
	if !ok || !axialTool(tp) {
		return nil, false, nil
	}
	work := freeform.NewFreeformWork()
	for k := range sp.Spans {
		span, ok, err := axialSpanCut(ctx, env, sp, k, radius, tp, work)
		if err != nil {
			return nil, true, err
		}
		if !ok {
			continue
		}
		next := sp
		next.Spans = append([]SpanPayload(nil), sp.Spans...)
		next.Spans[k] = span
		body, err := replayWork(ctx, env, next, NewCompositeWork(next.Prism.Profile))
		if err != nil {
			return nil, true, err
		}
		return body, true, nil
	}
	return nil, false, nil
}

// axialTarget reads §19.1's target conditions and returns the profile radius.
func axialTarget(sp Payload) (float64, bool) {
	radius, ok := roundSection(sp)
	if !ok {
		return 0, false
	}
	for _, span := range sp.Spans {
		if span.transform() != r3.Identity() {
			return 0, false
		}
	}
	return radius, true
}

// roundSection reads an open solid composite sweep of one whole circle centred
// on the path and returns the circle's radius.
func roundSection(sp Payload) (float64, bool) {
	if len(sp.Spans) < 2 || sp.Off != (OffPath{}) || sp.SurfaceResult || sp.ClosedComposite || sp.ClosedCircle || sp.Arc ||
		sp.Path == nil || len(sp.Path.Records) != len(sp.Spans) {
		return 0, false
	}
	profile := sp.Prism.Profile
	if len(profile.Holes) != 0 || len(profile.Outer.Segments) != 1 {
		return 0, false
	}
	circle, ok := profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok || circle.Center.U != 0 || circle.Center.V != 0 || circle.Radius.Unit() != units.Millimeter {
		return 0, false
	}
	radius, err := circle.Radius.In(units.Millimeter)
	if err != nil || !(radius > 0) || math.IsInf(radius, 0) {
		return 0, false
	}
	return radius, true
}

// axialTool reads §19.1's tool conditions: a full, unplaced, undisplaced
// revolution about its own frame's V axis through the frame origin, of one
// loop of whole lines.
func axialTool(tp revolveplan.Payload) bool {
	ax := tp.Ax
	if !tp.Full || tp.SurfaceResult || tp.Xform != r3.Identity() || tp.OutlineDelta() != 0 || tp.SectionWhole ||
		len(tp.Profile.Holes) != 0 || len(tp.BlendSegs) != 0 || tp.DraftCircleCaps || tp.DraftCircleShellRoles ||
		ax.AU != 0 || ax.AV != 0 || ax.DU != 0 || ax.DV != 1 && ax.DV != -1 ||
		ax.AUBound != 0 || ax.AVBound != 0 || ax.DUBound != 0 || ax.DVBound != 0 || len(tp.Profile.Outer.Segments) < 3 {
		return false
	}
	// A whole line records its scene parameter either way round; the route
	// restates each line from its two end points.
	for _, seg := range tp.Profile.Outer.Segments {
		line, ok := seg.(sectionrecord.LineSeg)
		if !ok || !(line.TStart == 0 && line.TEnd == 1 || line.TStart == 1 && line.TEnd == 0) {
			return false
		}
	}
	return true
}

// axialSpanCut cuts span k when the tool's axis is that straight span's line.
// ok=false means span k is not the tool's span. Both meridians are stated in
// the span's canonical meridian frame: origin the tool's, U the section's own
// U, which points at the section circle's start point, and V the path
// direction. A full revolution there runs its rims the way the sweep's
// sections run, and its seam meets each rim at the circle's start point.
func axialSpanCut(ctx context.Context, env topo.Env, sp Payload, k int, radius float64,
	tp revolveplan.Payload, work *freeform.FreeformWork) (SpanPayload, bool, error) {
	span := sp.Spans[k]
	record := sp.Path.Records[k]
	if span.Arc || span.Axial || record.Arc != nil {
		return SpanPayload{}, false, nil
	}
	section := span.Prism.Frame
	n := section.N()
	axis := tp.Frame.V()
	if axis != n && axis != n.Scale(-1) {
		return SpanPayload{}, false, nil
	}
	origin := tp.Frame.Origin()
	start := sweeparc.VecOf(record.Start)
	if !sweeparc.IsZero(sweeparc.Cross(sweeparc.Sub(sweeparc.VecOf(origin), start), sweeparc.VecOf(n))) {
		return SpanPayload{}, false, nil
	}
	a0, ok0 := exactAlong(record.Start, origin, n)
	a1, ok1 := exactAlong(record.End, origin, n)
	if !ok0 || !ok1 {
		return SpanPayload{}, false, nil
	}
	along := 1.0
	if axis != n {
		along = -1
	}
	cutter, lo, hi, ok := canonicalMeridian(tp.Profile, along)
	if !ok || !(min(a0, a1) < lo && hi < max(a0, a1)) {
		return SpanPayload{}, false, nil
	}
	frame, ok := exactFrame(origin, section.U(), n)
	if !ok {
		return SpanPayload{}, false, nil
	}
	rod, err := revolveAbout(ctx, env, rectangle(radius, a0, a1), frame, work)
	if err != nil {
		return SpanPayload{}, true, err
	}
	tool, err := revolveAbout(ctx, env, cutter, frame, work)
	if err != nil {
		return SpanPayload{}, true, err
	}
	toolClear, err := axialToolClear(ctx, env, sp, k, tool)
	if err != nil || !toolClear {
		return SpanPayload{}, false, err
	}
	result, admitted, empty, err := revolveplan.PrepareCommonAxis(ctx, meshbool.OpCut, rod, tool)
	if err != nil {
		return SpanPayload{}, true, err
	}
	if !admitted {
		return SpanPayload{}, true, fmt.Errorf(
			`%w: the common-axis revolve Boolean does not admit the coaxial cut of a straight sweep span`,
			decaderr.ErrUnsupported)
	}
	if empty {
		return SpanPayload{}, true, fmt.Errorf(`%w: the coaxial cut removes a whole straight sweep span`,
			decaderr.ErrUnsupported)
	}
	// The common-axis Boolean refuses a cut that would leave a closed void;
	// the span's caps and rims need one outer loop either way.
	if len(result.Profile.Holes) != 0 {
		return SpanPayload{}, true, fmt.Errorf(`%w: the coaxial cut leaves a closed void inside a straight sweep span`,
			decaderr.ErrUnsupported)
	}
	// Both private operands share this build's producer, so their source
	// faces name nothing the composite body publishes.
	result.SourceSideOrigins = nil
	caps, err := axialCapSegments(result.Profile, [2]float64{radius, radius}, a0, a1)
	if err != nil {
		return SpanPayload{}, true, err
	}
	return SpanPayload{Prism: span.Prism, Revolve: result, Axial: true, AxialCaps: caps}, true, nil
}

// axialToolClear reports whether the tool keeps clear of every span but k.
// The tool lies strictly between span k's two end planes, and the composite
// audit already proved each neighbour of k lies beyond the plane it shares
// with k. Every other span must show a strict gap between its bounded box and
// the tool's (agent-docs/sweep-design.md §19.1); a tool that only might reach
// one misses the route.
func axialToolClear(ctx context.Context, env topo.Env, sp Payload, k int, tool *topo.Body) (bool, error) {
	toolBox := compositesweep.AuditBox{Min: tool.Bounds.Min, Max: tool.Bounds.Max, Bound: tool.Bounds.Bound.Base()}
	work := NewCompositeWork(sp.Prism.Profile)
	for j := range sp.Spans {
		if j >= k-1 && j <= k+1 {
			continue
		}
		body, err := sp.Spans[j].Build(ctx, env, work, false)
		if err != nil {
			return false, fmt.Errorf(`sweep path span %d: %w`, j, err)
		}
		box := compositesweep.AuditBox{Min: body.Bounds.Min, Max: body.Bounds.Max, Bound: body.Bounds.Bound.Base()}
		if !compositesweep.BoxesStrictlySeparated(toolBox, box) {
			return false, nil
		}
	}
	return true, nil
}

// exactFrame builds the frame with origin, U and V, and reports whether it
// reproduces all three exactly.
func exactFrame(origin, u, v r3.Vec) (r3.Frame, bool) {
	frame, err := r3.NewFrame(origin, u, v)
	if err != nil {
		return r3.Frame{}, false
	}
	return frame, frame.Origin() == origin && frame.U() == u && frame.V() == v
}

// exactAlong returns (p − origin)·axis when it is exactly a binary64 value.
func exactAlong(p, origin, axis r3.Vec) (float64, bool) {
	along := sweeparc.Dot(sweeparc.Sub(sweeparc.VecOf(p), sweeparc.VecOf(origin)), sweeparc.VecOf(axis))
	value, exact := along.Float64()
	if !exact || math.IsInf(value, 0) {
		return 0, false
	}
	return value, true
}

// canonicalMeridian restates a line-only tool meridian in the canonical frame:
// u becomes the distance from the axis, and v is multiplied by along, the sign
// of the tool's V against the canonical V. Both moves are exact. The restated
// loop keeps the record's walk order and runs counter-clockwise, as the rod's
// rectangle does: a reflection reverses the walk. It returns the restated profile and its axial range;
// ok=false means the meridian lies on both sides of the axis or encloses no
// area.
func canonicalMeridian(profile momentinput.Profile, along float64) (momentinput.Profile, float64, float64, bool) {
	lines := make([]sectionrecord.LineSeg, len(profile.Outer.Segments))
	side := 0.0
	for i, seg := range profile.Outer.Segments {
		line, ok := seg.(sectionrecord.LineSeg)
		if !ok {
			return momentinput.Profile{}, 0, 0, false
		}
		lines[i] = line
		u := line.Start.U
		switch {
		case u > 0 && side >= 0:
			side = 1
		case u < 0 && side <= 0:
			side = -1
		case u != 0:
			return momentinput.Profile{}, 0, 0, false
		}
	}
	if side == 0 {
		return momentinput.Profile{}, 0, 0, false
	}
	restated := make([]sectionrecord.LineSeg, len(lines))
	lo, hi := math.Inf(1), math.Inf(-1)
	twiceArea := new(big.Rat)
	for i, line := range lines {
		// TStart > TEnd walks the line from End to Start.
		from, to := line.Start, line.End
		if line.TStart > line.TEnd {
			from, to = to, from
		}
		a := sectionrecord.Point2{U: side * from.U, V: along * from.V}
		b := sectionrecord.Point2{U: side * to.U, V: along * to.V}
		lo, hi = min(lo, a.V), max(hi, a.V)
		restated[i] = sectionrecord.LineSeg{Start: a, End: b, TEnd: 1}
		twiceArea.Add(twiceArea, cross2(a, b))
	}
	sign := twiceArea.Sign()
	if sign == 0 {
		return momentinput.Profile{}, 0, 0, false
	}
	out := make([]sectionrecord.CurveSegment, len(restated))
	for i, line := range restated {
		if sign < 0 {
			line.Start, line.End = line.End, line.Start
			out[len(restated)-1-i] = line
			continue
		}
		out[i] = line
	}
	return momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: out}}, lo, hi, true
}

// cross2 is the exact a.U·b.V − b.U·a.V, the twice-signed area term of the
// edge from a to b.
func cross2(a, b sectionrecord.Point2) *big.Rat {
	left := new(big.Rat).Mul(exactRat(a.U), exactRat(b.V))
	right := new(big.Rat).Mul(exactRat(b.U), exactRat(a.V))
	return left.Sub(left, right)
}

// exactRat is the exact rational value of a finite binary64 coordinate.
func exactRat(x float64) *big.Rat {
	r, _ := new(big.Rat).SetString("0")
	return r.SetFloat64(x)
}

// rectangle is the meridian of a straight round span of the given radius
// from a0 to a1 along the canonical V axis.
func rectangle(radius, a0, a1 float64) momentinput.Profile {
	lo, hi := min(a0, a1), max(a0, a1)
	corners := []sectionrecord.Point2{{U: 0, V: lo}, {U: radius, V: lo}, {U: radius, V: hi}, {U: 0, V: hi}}
	segments := make([]sectionrecord.CurveSegment, len(corners))
	for i := range corners {
		segments[i] = sectionrecord.LineSeg{Start: corners[i], End: corners[(i+1)%len(corners)], TEnd: 1}
	}
	return momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: segments}}
}

// revolveAbout builds the full revolution of profile about frame's V axis, as
// a public Revolve about that axis records it.
func revolveAbout(ctx context.Context, env topo.Env, profile momentinput.Profile, frame r3.Frame,
	work *freeform.FreeformWork) (*topo.Body, error) {
	ax, side, err := revolveplan.ResolveAxisSide(ctx, profile, revolveaxis.Line2{DV: 1}, work)
	if err != nil {
		return nil, err
	}
	phi0, phi1, den := 0.0, 2*math.Pi, revolveangle.FullTurn()
	if side < 0 {
		phi0, phi1 = -phi1, -phi0
		den.Phi0, den.Phi1 = den.Phi1.Neg(), den.Phi0.Neg()
	}
	return revolveplan.Build(ctx, env, revolveplan.Payload{
		Profile: profile, Frame: frame, Ax: ax, Phi0: phi0, Phi1: phi1, Full: true, Den: den,
		Xform: r3.Identity(), RadialProof: ax.RadialProof,
	}, work)
}

// axialCapSegments returns the indices of the two merged meridian segments
// that run from the axis to the rim on v0 and on v1. u states how far the disc
// on each reaches; zero admits any reach.
func axialCapSegments(profile momentinput.Profile, u [2]float64, v0, v1 float64) ([2]int, error) {
	caps := [2]int{-1, -1}
	for i, seg := range profile.Outer.Segments {
		line, ok := seg.(sectionrecord.LineSeg)
		if !ok || line.Start.V != line.End.V || !(line.TStart == 0 && line.TEnd == 1 || line.TStart == 1 && line.TEnd == 0) {
			continue
		}
		ends := [2]float64{line.Start.U, line.End.U}
		for j, v := range [2]float64{v0, v1} {
			if line.Start.V != v || !(min(ends[0], ends[1]) == 0 && (u[j] == 0 || max(ends[0], ends[1]) == u[j])) {
				continue
			}
			if caps[j] >= 0 {
				return caps, fmt.Errorf(`%w: the coaxial cut's meridian has two section discs at one span end`,
					decaderr.ErrUnsupported)
			}
			caps[j] = i
		}
	}
	if caps[0] < 0 || caps[1] < 0 {
		return caps, fmt.Errorf(`%w: the coaxial cut's meridian lost a span end's section disc`, decaderr.ErrUnsupported)
	}
	return caps, nil
}

// StampAxialCaps gives an axial span's two section discs the span's start and
// end cap roles in place of their wall roles, so the composite assembly pairs
// them with the neighbouring sections.
func StampAxialCaps(body *topo.Body, ref provenance.Producer, caps [2]int) error {
	roles := map[string]string{
		fmt.Sprintf("side(0,%d)", caps[0]): provenance.RoleCapStart,
		fmt.Sprintf("side(0,%d)", caps[1]): provenance.RoleCapEnd,
	}
	seen := map[string]struct{}{}
	for _, face := range topobuild.Faces(body) {
		for i, origin := range face.Origins {
			role, ok := roles[origin.Role]
			if !ok || origin.Producer != ref {
				continue
			}
			if _, dup := seen[role]; dup {
				return fmt.Errorf(`%w: an axial sweep span has two %s discs`, decaderr.ErrUnsupported, role)
			}
			origin.Role = role
			face.Origins[i] = origin
			seen[role] = struct{}{}
		}
	}
	if len(seen) != 2 {
		return fmt.Errorf(`%w: an axial sweep span lost a section disc`, decaderr.ErrUnsupported)
	}
	return nil
}

// AxialRole maps an axial span's revolve wall role to the cap role
// StampAxialCaps gave its section discs; every other role is unchanged.
func (span SpanPayload) AxialRole(role string) string {
	switch role {
	case fmt.Sprintf("side(0,%d)", span.AxialCaps[0]):
		return provenance.RoleCapStart
	case fmt.Sprintf("side(0,%d)", span.AxialCaps[1]):
		return provenance.RoleCapEnd
	}
	return role
}
