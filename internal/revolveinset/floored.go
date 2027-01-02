package revolveinset

import (
	"context"
	"errors"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/classbgeom"
	"github.com/lestrrat-3d/decad/internal/compositesweep"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Floored is the record of a turned body with a flat floor inside it, less a straight prism that runs from that floor out
// through the flat end of the body, where the prism's arc lies on the floor's rim
// (agent-docs/coplanar-contact-design.md §29.17).
type Floored struct {
	// Host is the turned body and Tool the prism as it was given. A point is located by the two of them.
	Host revolveplan.Payload
	Tool prismrecord.Payload
	// Bore is the part of Tool from the floor to the far end. Its SectionDelta charges how far its arc lies from the rim.
	Bore prismrecord.Payload
	// FloorSegment and EndSegment are the segments of Host's meridian that sweep the floor and the far end.
	FloorSegment, EndSegment int
	// Shave bounds how far below the floor, and past its rim, a tool wider than the floor shaves the flare. Every
	// reading that strip moves is charged with it.
	Shave float64
	// Faces names the turned body's faces in the order its build makes them, and Walls those of Bore's walls, by segment.
	Faces, Walls []Names
}

// maxRimGap is the most that the tool's arc may lie off the floor's rim, as a share of the rim's radius. The gap is
// charged to the result; a wider one is another shape.
const maxRimGap = 0x1p-40

// Floor builds target less tool as a Floored record. ok is false, with no error, where the pair is not of that class.
func Floor(ctx context.Context, env topo.Env, target, tool *topo.Body) (*topo.Body, bool, error) {
	p, ok := flooredOf(target, tool)
	if !ok {
		return nil, false, ctx.Err()
	}
	// The mesh finds each face by its names, so no two may share them.
	operands := slices.Concat(topobuild.Faces(target), topobuild.Faces(tool))
	for i, face := range operands {
		if slices.ContainsFunc(operands[:i], func(other *topo.Face) bool {
			return provenance.SameRefs(face.AllOrigins(), other.AllOrigins())
		}) {
			return nil, false, nil
		}
	}
	for _, face := range topobuild.Faces(target) {
		p.Faces = append(p.Faces, namesOf(face))
	}
	walls := topobuild.FacesByRole(tool)
	p.Walls = make([]Names, len(p.Bore.Profile.Outer.Segments))
	for s := range p.Walls {
		wall := walls[fmt.Sprintf("side(0,%d)", s)]
		if wall == nil {
			return nil, false, nil
		}
		p.Walls[s] = namesOf(wall)
	}
	body, err := BuildFloored(ctx, env, p)
	if errors.Is(err, decaderr.ErrUnsupported) {
		return nil, false, ctx.Err()
	}
	return body, err == nil, err
}

// flooredOf admits the pair. Every comparison is exact.
func flooredOf(target, tool *topo.Body) (Floored, bool) {
	var none Floored
	if !target.Solid || !tool.Solid || target.Kind != topo.BodySolid || tool.Kind != topo.BodySolid {
		return none, false
	}
	rp, ok := target.Payload.(revolveplan.Payload)
	if !ok || !rp.Full || rp.SurfaceResult || rp.SectionWhole || len(rp.Profile.Holes) != 0 || len(rp.BlendSegs) != 0 ||
		rp.BlendKind != "" || rp.BlendDelta != 0 || rp.DraftCircleCaps || rp.DraftCircleShellRoles ||
		rp.Xform != r3.Identity() || rp.OriginRest != (r3.Vec{}) || !(rp.SectionDelta >= 0) {
		return none, false
	}
	pp, ok := tool.Payload.(prismrecord.Payload)
	if !ok || pp.Xform != rp.Xform || pp.SurfaceResult || pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 ||
		len(pp.Profile.Holes) != 0 || len(pp.BlendSegs) != 0 || pp.BlendKind != "" || len(pp.Profile.Outer.Segments) != 2 ||
		!classbgeom.NaturalRecord([]sectionrecord.LoopRecord{pp.Profile.Outer}) {
		return none, false
	}
	arc, chord, ok := arcAndLine(pp.Profile.Outer)
	if !ok {
		return none, false
	}
	span, ok := revolvebore.SpanOf(rp, 0, 1, pp)
	if !ok {
		return none, false
	}
	cu, cv := proofarith.FloatRat(arc.Center.U), proofarith.FloatRat(arc.Center.V)
	if cu == nil || cv == nil || cu.Cmp(span.Centre[0]) != 0 || cv.Cmp(span.Centre[1]) != 0 {
		return none, false
	}
	m, ok := flatFloor(rp)
	if !ok {
		return none, false
	}
	// The chord joins the arc's own ends, and every end lies on the rim within the charge.
	if joins := chord.Start == arc.End && chord.End == arc.Start ||
		chord.Start == arc.Start && chord.End == arc.End; !joins {
		return none, false
	}
	gap, over, ok := rimGap(arc, m.radius)
	shave, within := m.shave(over)
	if !ok || !within {
		return none, false
	}
	// The tool runs past the far end and past the floor, into the room below it.
	low, high := min(m.floor, m.end), max(m.floor, m.end)
	lo, hi := proofarith.FloatRat(low), proofarith.FloatRat(high)
	if span.Low.Cmp(lo) >= 0 || span.High.Cmp(hi) <= 0 {
		return none, false
	}
	// The tool's level at an axis coordinate, as revolvebore.PrepareThrough reads it, and how far rounding moves it.
	level := func(s *big.Rat) (float64, float64) {
		z := proofarith.FloatRat(pp.Z0)
		if span.Reversed {
			z = proofarith.FloatRat(pp.Z1)
			z.Sub(z, new(big.Rat).Sub(s, span.Low))
		} else {
			z.Add(z, new(big.Rat).Sub(s, span.Low))
		}
		f, _ := z.Float64()
		return f, proofbound.RatFloatUp(z.Sub(z, proofarith.FloatRat(f)).Abs(z))
	}
	z0, d0 := level(lo)
	z1, d1 := level(hi)
	if z0 > z1 {
		z0, z1, d0, d1 = z1, z0, d1, d0
	}
	bore := pp
	// A tool past the rim also cuts the foot of the flare, on the floor's other side. That is charged like the gap.
	if shave > 0 {
		gap *= 2
	}
	bore.Z0, bore.Z1, bore.Z0Delta, bore.Z1Delta, bore.SectionDelta = z0, z1, d0, d1, gap
	bore.Z0Denoted, bore.Z1Denoted = prismplacement.LevelDenotation{}, prismplacement.LevelDenotation{}
	bore.Walks = nil
	return Floored{Host: rp, Tool: pp, Bore: bore, FloorSegment: m.floorSegment, EndSegment: m.endSegment, Shave: shave}, true
}

// arcAndLine reads a section of one arc and one line.
func arcAndLine(loop sectionrecord.LoopRecord) (sectionrecord.ArcSeg, sectionrecord.LineSeg, bool) {
	for i := range 2 {
		arc, isArc := loop.Segments[i].(sectionrecord.ArcSeg)
		line, isLine := loop.Segments[1-i].(sectionrecord.LineSeg)
		if isArc && isLine {
			return arc, line, true
		}
	}
	return sectionrecord.ArcSeg{}, sectionrecord.LineSeg{}, false
}

// rimGap bounds how far the arc's ends, and with them its circle, lie from the circle of radius r about its centre, and
// how far they lie outside it.
func rimGap(arc sectionrecord.ArcSeg, r float64) (float64, float64, bool) {
	rr := proofarith.FloatRat(r)
	worst, past := new(big.Rat), new(big.Rat)
	for _, end := range []sectionrecord.Point2{arc.Start, arc.End} {
		du := new(big.Rat).Sub(proofarith.FloatRat(end.U), proofarith.FloatRat(arc.Center.U))
		dv := new(big.Rat).Sub(proofarith.FloatRat(end.V), proofarith.FloatRat(arc.Center.V))
		d := new(big.Rat).Add(du.Mul(du, du), dv.Mul(dv, dv))
		d.Sub(d, new(big.Rat).Mul(rr, rr))
		// |rho - r| = |rho^2 - r^2| / (rho + r), and rho + r >= r.
		outside := d.Sign() > 0
		d.Abs(d).Quo(d, rr)
		if d.Cmp(worst) > 0 {
			worst = d
		}
		if outside && d.Cmp(past) > 0 {
			past = d
		}
	}
	gap := proofbound.RatFloatUp(worst)
	return gap, proofbound.RatFloatUp(past), gap <= maxRimGap*r
}

// floorMeridian is a meridian with a flat floor: the floor's level and radius, the far end's level and both segments.
type floorMeridian struct {
	floor, radius, end       float64
	floorSegment, endSegment int
	// clearance is the least distance past the floor's radius of any point but its rim, less the record's own error;
	// flare and bore are the height of the wall that leaves the rim and the distance from the floor to the far end.
	clearance, flare, bore *big.Rat
}

// shave bounds the strip of flare that a tool reaching over past the floor's rim cuts: over radially, and below the floor
// by the height at which the flare has moved over. ok is false where that is taller than the rim gap or than the bore.
func (m floorMeridian) shave(over float64) (float64, bool) {
	reach := proofarith.FloatRat(over)
	if reach == nil || reach.Sign() == 0 {
		return 0, reach != nil
	}
	if m.clearance.Sign() <= 0 {
		return 0, false
	}
	// Height over clearance is at least the rise of the flare's wall per step from the axis.
	strip := new(big.Rat).Quo(new(big.Rat).Mul(reach, m.flare), m.clearance)
	strip.Add(strip, reach)
	limit := new(big.Rat).Mul(proofarith.FloatRat(maxRimGap), proofarith.FloatRat(m.radius))
	return proofbound.RatFloatUp(strip), strip.Cmp(limit) <= 0 && strip.Cmp(m.bore) <= 0
}

// chargeShave widens the readings of the flare, the ledge, the bore's walls and their edges by the strip of flare that
// the tool shaves (Floored.Shave), which the faces and edges here do not have.
func chargeShave(strip, radius float64, flare, ledge *topo.Face, walls []*topo.Face, edges []*topo.Edge) {
	if strip == 0 {
		return
	}
	// Twice the rim's length times the strip's width and height, and more: 16 (r + strip) strip.
	area := proofbound.ProductUpper(16, proofbound.ProductUpper(proofbound.AbsSumUpper(radius, strip), strip))
	if flare.HasCentroid {
		// No point of the flare is farther from its centroid than 3 slants and a diameter, and a slant is at most its
		// area over the rim's length.
		rim := proofbound.ProductUpper(7, radius)
		span := proofbound.AbsSumUpper(proofbound.DivUpper(proofbound.ProductUpper(3, flare.Area), radius), rim)
		shift := proofbound.DivUpper(proofbound.ProductUpper(proofbound.ProductUpper(2, area), span), flare.Area)
		flare.Centroid.Bound = units.Millimeters(proofbound.AbsSumUpper(flare.Centroid.Bound.Base(), shift))
	}
	for _, face := range append([]*topo.Face{flare, ledge}, walls...) {
		face.AreaBound = proofbound.AbsSumUpper(face.AreaBound, area)
	}
	for _, wall := range walls {
		if wall.HasCentroid {
			wall.Centroid.Bound = units.Millimeters(proofbound.AbsSumUpper(wall.Centroid.Bound.Base(), strip))
		}
	}
	seen := map[*topo.Vertex]bool{}
	for _, edge := range edges {
		edge.LengthBound = proofbound.AbsSumUpper(edge.LengthBound, proofbound.ProductUpper(8, strip))
		for _, v := range []*topo.Vertex{edge.Start, edge.End} {
			if v != nil && !seen[v] {
				seen[v] = true
				v.Bound = units.Millimeters(proofbound.AbsSumUpper(v.Bound.Base(), strip))
			}
		}
	}
}

// flatFloor reads a meridian of lines in which the part nearer the axis than one radius is a plain cylinder: one run on
// the axis between two flat segments from it, the floor and the far end, and every other segment at least the floor's
// radius from the axis. The floor is the flat segment with the smaller radius, and the wall that leaves its rim must
// stand farther from the axis at its other end.
func flatFloor(rp revolveplan.Payload) (floorMeridian, bool) {
	type point struct{ z, r *big.Rat }
	var none floorMeridian
	ax, ay := proofarith.FloatRat(rp.Ax.AU), proofarith.FloatRat(rp.Ax.AV)
	du, dv := proofarith.FloatRat(rp.Ax.DU), proofarith.FloatRat(rp.Ax.DV)
	if ax == nil || ay == nil || du == nil || dv == nil || rp.Ax.AUBound != 0 || rp.Ax.AVBound != 0 ||
		rp.Ax.DUBound != 0 || rp.Ax.DVBound != 0 || rp.Ax.RadialAdmitAllow != 0 {
		return none, false
	}
	segments := rp.Profile.Outer.Segments
	at := make([][2]point, len(segments))
	for i, s := range segments {
		line, ok := s.(sectionrecord.LineSeg)
		if !ok {
			return none, false
		}
		for k, t := range []float64{line.TStart, line.TEnd} {
			along := func(a, b float64) *big.Rat {
				from, to, f := proofarith.FloatRat(a), proofarith.FloatRat(b), proofarith.FloatRat(t)
				return to.Add(from, to.Mul(f, to.Sub(to, from)))
			}
			x, y := along(line.Start.U, line.End.U), along(line.Start.V, line.End.V)
			x.Sub(x, ax)
			y.Sub(y, ay)
			z := new(big.Rat).Add(new(big.Rat).Mul(x, du), new(big.Rat).Mul(y, dv))
			r := new(big.Rat).Sub(new(big.Rat).Mul(y, du), new(big.Rat).Mul(x, dv))
			at[i][k] = point{z, r}
		}
	}
	// A cut point of the record lies within SectionDelta of the one it stands for.
	delta := proofarith.FloatRat(rp.SectionDelta)
	whole := func(i int) bool {
		line, ok := segments[i].(sectionrecord.LineSeg)
		return ok && (line.TStart == 0 && line.TEnd == 1 || line.TStart == 1 && line.TEnd == 0)
	}
	// ownEnd reports that point k of segment i is an end of the line itself and no cut point.
	ownEnd := func(i, k int) bool {
		line, ok := segments[i].(sectionrecord.LineSeg)
		t := [2]float64{line.TStart, line.TEnd}[k]
		return ok && (t == 0 || t == 1)
	}
	var axis []int
	var flats []int
	for i, s := range at {
		a, b := s[0], s[1]
		switch {
		case a.r.Sign() < 0 || b.r.Sign() < 0:
			return none, false
		case a.r.Sign() == 0 && b.r.Sign() == 0:
			axis = append(axis, i)
		case a.z.Cmp(b.z) == 0 && (a.r.Sign() == 0 || b.r.Sign() == 0):
			flats = append(flats, i)
		case a.r.Sign() == 0 || b.r.Sign() == 0:
			return none, false
		}
	}
	if len(axis) != 1 || len(flats) != 2 {
		return none, false
	}
	rim := func(i int) (point, point) { // the flat segment's outer point and its point on the axis
		if at[i][0].r.Sign() == 0 {
			return at[i][1], at[i][0]
		}
		return at[i][0], at[i][1]
	}
	floor, end := flats[0], flats[1]
	first, _ := rim(floor)
	second, _ := rim(end)
	if first.r.Cmp(second.r) > 0 {
		floor, end = end, floor
	}
	corner, foot := rim(floor)
	top, head := rim(end)
	// The loop runs from one flat segment along the axis to the other. A cut end of the axis run is rounded, so the
	// order of the segments states this and its ends do not.
	next := func(i, j int) bool { return (i+1)%len(at) == j || (j+1)%len(at) == i }
	if !next(axis[0], floor) || !next(axis[0], end) || top.r.Cmp(corner.r) <= 0 {
		return none, false
	}
	// The floor is a whole line, so its corner is exact, and every other point that is not that corner stands farther
	// from the axis than the floor's radius by more than any cut point is off.
	if !whole(floor) || delta == nil {
		return none, false
	}
	past := new(big.Rat).Add(corner.r, delta)
	flare := false
	var clearance *big.Rat
	height := new(big.Rat)
	for i, s := range at {
		if i == floor || i == end || i == axis[0] {
			continue
		}
		for k, p := range s {
			if p.r.Cmp(past) <= 0 && (p.r.Cmp(corner.r) != 0 || p.z.Cmp(corner.z) != 0 || !ownEnd(i, k)) {
				return none, false
			}
			if spare := new(big.Rat).Sub(p.r, past); p.r.Cmp(corner.r) != 0 && (clearance == nil || spare.Cmp(clearance) < 0) {
				clearance = spare
			}
			if p.r.Cmp(corner.r) == 0 {
				other := s[1-k]
				// The wall at the rim flares out on the floor's side away from the far end.
				beyond := new(big.Rat).Sub(other.z, p.z).Sign() * new(big.Rat).Sub(head.z, foot.z).Sign()
				if other.r.Cmp(past) <= 0 || beyond >= 0 {
					return none, false
				}
				flare = true
				if h := new(big.Rat).Sub(other.z, p.z); h.Abs(h).Cmp(height) > 0 {
					height = h
				}
			}
		}
	}
	out := floorMeridian{floorSegment: floor, endSegment: end}
	floorZ, e0 := corner.z.Float64()
	endZ, e1 := head.z.Float64()
	radius, e2 := corner.r.Float64()
	out.floor, out.end, out.radius = floorZ, endZ, radius
	if clearance == nil {
		return none, false
	}
	length := new(big.Rat).Sub(head.z, foot.z)
	out.clearance, out.flare, out.bore = clearance, height, length.Abs(length)
	return out, flare && e0 && e1 && e2
}

// Transform returns the placement all parts share.
func (p Floored) Transform() r3.Transform { return p.Host.Xform }

// Placed rebuilds the body under a rigid placement, which carries the admission's facts over as for Payload.
func (p Floored) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	p.Host.Xform, p.Tool.Xform, p.Bore.Xform = composed, composed, composed
	p.Bore.Walks = nil
	return BuildFloored(ctx, env, p)
}

// BuildFloored makes the turned body's faces and the bore's walls, with the floor cut down to what the bore leaves of it.
func BuildFloored(ctx context.Context, env topo.Env, p Floored) (*topo.Body, error) {
	body, err := revolveplan.Build(ctx, env, p.Host, freeform.NewFreeformWork())
	if err != nil {
		return nil, err
	}
	bore, err := prismrecord.Build(ctx, env, p.Bore, freeform.NewFreeformWork())
	if err != nil {
		return nil, err
	}
	faces, walls := topobuild.FacesByRole(body), topobuild.FacesByRole(bore)
	turned := topobuild.Faces(body)
	if len(turned) != len(p.Faces) {
		return nil, unsupportedFloor("the turned body's faces are not those of the target")
	}
	for i, face := range turned {
		face.Origins, face.Upstream = slices.Clone(p.Faces[i].Origins), slices.Clone(p.Faces[i].Upstream)
	}
	endRole, floorRole := fmt.Sprintf("side(0,%d)", p.EndSegment), fmt.Sprintf("side(0,%d)", p.FloorSegment)
	// The bore's cap nearer the far end opens it; the other one lies in the floor.
	near, far := walls[provenance.RoleCapStart], walls[provenance.RoleCapEnd]
	end, floor := faces[endRole], faces[floorRole]
	if end == nil || floor == nil || near == nil || far == nil || len(floor.Loops) != 1 || len(floor.Loops[0].CoEdges) != 1 {
		return nil, unsupportedFloor("its faces are not those of the record")
	}
	if !flatAt(end, far) {
		near, far = far, near
	}
	if !flatAt(end, far) || !flatAt(floor, near) || len(far.Loops) != 1 || len(near.Loops) != 1 {
		return nil, unsupportedFloor("the bore's ends are not in the body's flat faces")
	}
	// A turned body walks its loops with the material on the right and a prism with it on the left, so a prism taken out
	// of a turned body keeps its walk: its walls turn their normals alone.
	sewn := make(map[*topo.Edge]struct{})
	for _, use := range far.Loops[0].CoEdges {
		sewn[use.Edge] = struct{}{}
	}
	shell := body.Lumps[0].Shells[0]
	opened := topobuild.OpenFace(env.Alloc, body, end, []*topo.Face{far}, false)
	opened.Origins, opened.Upstream = end.Origins, end.Upstream
	shell.Faces[slices.Index(shell.Faces, end)] = opened

	// The floor's rim is a whole circle. Put the bore's floor arc and the rest of the circle in its place.
	rim := floor.Loops[0].CoEdges[0]
	circle, ok := rim.Edge.Curve.(surfacegeom.Circle3)
	arcUse, lineUse, split := floorEdges(near)
	if !ok || !split {
		return nil, unsupportedFloor("the floor's rim or the bore's floor is not an arc and a line")
	}
	inner := arcUse.Edge
	arc, ok := inner.Curve.(surfacegeom.Arc3)
	if !ok {
		return nil, unsupportedFloor("the bore's floor arc is no arc")
	}
	length := proofbound.BoundedSub(proofbound.MeasuredScalar(rim.Edge.Length, rim.Edge.LengthBound),
		proofbound.MeasuredScalar(inner.Length, inner.LengthBound))
	outer := topobuild.NewEdge(env.Alloc, topo.Edge{Convex: rim.Edge.Convex, Length: length.Value, LengthBound: length.Bound,
		Curve: surfacegeom.Arc3{Center: circle.Center, Axis: arc.Axis, Radius: circle.Radius}, Start: inner.End, End: inner.Start})
	ledge := topobuild.NewFace(env.Alloc, *floor)
	area := proofbound.BoundedSub(proofbound.MeasuredScalar(floor.Area, floor.AreaBound),
		proofbound.MeasuredScalar(near.Area, near.AreaBound))
	ledge.Area, ledge.AreaBound, ledge.HasCentroid, ledge.Body = area.Value, area.Bound, false, body

	var flare *topo.Face
	for _, face := range rim.Edge.Faces {
		if face != floor {
			flare = face
		}
	}
	if flare == nil {
		return nil, unsupportedFloor("the rim has no wall")
	}
	// The wall that holds the bore's floor arc walks it one way, so the flared wall walks the rim the other.
	var arcWall *topo.Face
	for _, face := range inner.Faces {
		if face != near {
			arcWall = face
		}
	}
	forward := arcWall != nil && !flareForward(arcWall, inner)
	if arcWall == nil || (flareForward(flare, rim.Edge) == (circle.Axis.Dot(arc.Axis) > 0)) != forward {
		return nil, unsupportedFloor("the rim and the floor arc do not turn alike")
	}
	if err := splitUse(env.Alloc, flare, rim.Edge, inner, outer, circle.Axis.Dot(arc.Axis) > 0); err != nil {
		return nil, err
	}
	// The ledge walks the rest of the rim against the wall, and the chord as the bore's floor did not.
	outerUse := topo.CoEdge{Edge: outer, Forward: !flareForward(flare, outer)}
	chordUse := topo.CoEdge{Edge: lineUse.Edge,
		Forward: topobuild.CoEdgeStart(topo.CoEdge{Edge: lineUse.Edge, Forward: true}) == topobuild.CoEdgeEnd(outerUse)}
	ledge.Loops = []*topo.Loop{topobuild.NewLoop(env.Alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{outerUse, chordUse}})}
	outer.Faces = []*topo.Face{flare, ledge}
	shell.Faces[slices.Index(shell.Faces, floor)] = ledge

	for i, face := range inner.Faces {
		if face == near {
			inner.Faces[i] = flare
		}
	}
	for i, face := range lineUse.Edge.Faces {
		if face == near {
			lineUse.Edge.Faces[i] = ledge
		}
	}
	// Seen from the body, each wall of the bore faces the other way.
	for _, edge := range topobuild.Edges(bore) {
		if _, cut := sewn[edge]; !cut {
			edge.Convex = !edge.Convex && !edge.Tangent
		}
	}
	inner.Convex, lineUse.Edge.Convex = true, true
	sewn[inner], sewn[outer], sewn[lineUse.Edge] = struct{}{}, struct{}{}, struct{}{}
	var shaved []*topo.Face
	for s, names := range p.Walls {
		wall := walls[fmt.Sprintf("side(0,%d)", s)]
		if wall == nil {
			return nil, unsupportedFloor("a wall of the bore is missing")
		}
		wall.Reversed = !wall.Reversed
		wall.Body, wall.Origins, wall.Upstream = body, slices.Clone(names.Origins), slices.Clone(names.Upstream)
		shell.Faces = append(shell.Faces, wall)
		shaved = append(shaved, wall)
	}
	chargeShave(p.Shave, circle.Radius.Base(), flare, ledge, shaved, append(topobuild.Edges(bore), outer))
	if err := compositesweep.AuditBoundary(ctx, body, sewn); err != nil {
		return nil, err
	}
	for _, edge := range topobuild.Edges(body) {
		if len(edge.Faces) != 2 {
			return nil, unsupportedFloor("the boundary is not closed")
		}
	}
	if err := revolvebore.Combine(body, []*topo.Body{bore}, nil); err != nil {
		return nil, err
	}
	body.Payload = p
	return body, nil
}

func unsupportedFloor(why string) error {
	return fmt.Errorf("%w: a bore from a floor: %s", decaderr.ErrUnsupported, why)
}

// flatAt reports that the two faces are planes at one level of the axis they share.
func flatAt(a, b *topo.Face) bool {
	p, ok := a.Surface.(surfacegeom.Plane)
	q, ok2 := b.Surface.(surfacegeom.Plane)
	if !ok || !ok2 {
		return false
	}
	n := p.Frame.N()
	gap := math.Abs(q.Frame.Origin().Sub(p.Frame.Origin()).Dot(n))
	return gap <= maxRimGap*(1+p.Frame.Origin().Len()+q.Frame.Origin().Len()) && math.Abs(q.Frame.N().Dot(n)) > 0.5
}

// floorEdges are the uses of the arc and the line that bound the bore's floor.
func floorEdges(face *topo.Face) (arc, line topo.CoEdge, ok bool) {
	uses := face.Loops[0].CoEdges
	if len(uses) != 2 {
		return arc, line, false
	}
	if _, isArc := uses[0].Edge.Curve.(surfacegeom.Arc3); isArc {
		return uses[0], uses[1], true
	}
	_, isArc := uses[1].Edge.Curve.(surfacegeom.Arc3)
	return uses[1], uses[0], isArc
}

// splitUse puts inner and outer, which share their ends and run round one axis, in the place of the wall's use of the
// whole circle old. along says that the two run round the same way as old.
func splitUse(alloc topo.Alloc, wall *topo.Face, old, inner, outer *topo.Edge, along bool) error {
	for i, loop := range wall.Loops {
		for k, use := range loop.CoEdges {
			if use.Edge != old {
				continue
			}
			forward := use.Forward == along
			next := *loop
			next.CoEdges = slices.Replace(slices.Clone(loop.CoEdges), k, k+1,
				topo.CoEdge{Edge: inner, Forward: forward}, topo.CoEdge{Edge: outer, Forward: forward})
			wall.Loops[i] = topobuild.NewLoop(alloc, next)
			return nil
		}
	}
	return unsupportedFloor("the wall does not use the rim")
}

// flareForward is the direction in which the wall walks edge.
func flareForward(wall *topo.Face, edge *topo.Edge) bool {
	for _, loop := range wall.Loops {
		for _, use := range loop.CoEdges {
			if use.Edge == edge {
				return use.Forward
			}
		}
	}
	return false
}
