package revolveinset

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// CornerBlend is the fillet or chamfer of the corner where walks[ci] of loop begins, and a bound on how far its feet and
// connector lie from the exact blend. loop holds the exact lines and circles of the corner, and off bounds how far the
// walked corner lies from the exact one. ok is false where the corner takes no such blend or no bound is proven.
type CornerBlend func(loop sectionrecord.LoopRecord, walks []survey2d.SideWalk, ci int, off float64) (*offset2d.Blend, float64, bool)

// rimCorner is a corner at an opening disc or the start of an interior wall.
type rimCorner struct {
	part, segment, ordinal int
	junction               bool
}

// RimBlended returns p after blending the selected full circles of its turned holes. Each blend rewrites a meridian
// corner, then admits the hole again. The blend of edges[i] is named kind(first+i). ok is false where the result is
// not proven to be a record. arced reports that a blended wall is an arc, as a ball's pocket has.
func (p Payload) RimBlended(ctx context.Context, env topo.Env, edges []*topo.Edge, kind string, first int,
	corner CornerBlend) (out *topo.Body, arced, ok bool, err error) {
	if p.Host != nil || len(edges) == 0 {
		return nil, false, false, nil
	}
	_, holes, err := p.Bodies(ctx, env)
	if err != nil {
		return nil, false, false, err
	}
	var corners []rimCorner
	for i, e := range edges {
		at, ok := p.rimOf(holes, e)
		if !ok {
			return nil, false, false, nil
		}
		at.ordinal = first + i
		arced = arced || !at.junction && arcWalled(p.Voids[at.part].Turned.Profile.Outer.Segments, at.segment)
		corners = append(corners, at)
	}
	// Read later segments first so an insertion does not move a corner still to be read.
	slices.SortFunc(corners, func(a, b rimCorner) int {
		if a.part != b.part {
			return a.part - b.part
		}
		return b.segment - a.segment
	})
	next := p
	next.Voids, next.made = slices.Clone(p.Voids), [2][]*topo.Body{}
	for len(corners) != 0 {
		part := corners[0].part
		n := 1
		for n < len(corners) && corners[n].part == part {
			n++
		}
		// An arc-walled blend's tool holds rounded feet that its own record does not bound.
		blurred := p.Voids[part].Blurred || slices.ContainsFunc(corners[:n], func(at rimCorner) bool {
			return !at.junction && arcWalled(p.Voids[part].Turned.Profile.Outer.Segments, at.segment)
		})
		tool, move, ok, err := p.rimTool(ctx, env, p.Voids[part].Turned, holes[part].Body, corners[:n], kind, corner)
		if err != nil || !ok {
			return nil, false, false, err
		}
		rest := next.Inset
		rest.Voids = slices.Delete(slices.Clone(next.Voids), part, part+1)
		in, ok, err := rest.AddChargedVoid(ctx, tool, p.origins, move)
		if err != nil || !ok {
			return nil, false, false, err
		}
		last := in.Voids[len(in.Voids)-1]
		unnamed(&last.Turned, env.Ref)
		last.Blurred = blurred && (p.Voids[part].Blurred || move > 0)
		unnamed(&last.Tool, env.Ref)
		// The tool of a line-walled blend holds rounded feet too. A point reading leaves open what lies within move of
		// the walls they move, and reads the rest.
		if move > 0 && !last.Blurred && last.Tool.OutlineDelta() == 0 {
			last.Tool.BlendDelta = move
			last.Tool.BlendHeld = heldWalls(p.Voids[part].Turned.Profile.Outer.Segments, last.Tool.Profile.Outer.Segments)
		}
		in.Voids = slices.Insert(in.Voids[:len(in.Voids)-1], part, last)
		next.Inset = in
		corners = corners[n:]
	}
	out, ok, err = next.built(ctx, env, true, nil)
	return out, arced, ok, err
}

// heldWalls lists the segments of a blended meridian that the blend's rounding does not move: those of the meridian it
// was read from, and each line that lies exactly on one of that meridian's lines.
func heldWalls(from, blended []sectionrecord.CurveSegment) []sectionrecord.CurveSegment {
	var held []sectionrecord.CurveSegment
	for _, seg := range blended {
		line, isLine := seg.(sectionrecord.LineSeg)
		if slices.ContainsFunc(from, func(s sectionrecord.CurveSegment) bool {
			if !isLine {
				arc, ok := seg.(sectionrecord.ArcSeg)
				was, wasArc := s.(sectionrecord.ArcSeg)
				return ok && wasArc && arc == was
			}
			was, ok := s.(sectionrecord.LineSeg)
			return ok && collinear(was.Start, was.End, line.Start) && collinear(was.Start, was.End, line.End)
		}) {
			held = append(held, seg)
		}
	}
	return held
}

// rimOf finds the meridian corner that gives e its full circle.
func (p Payload) rimOf(holes []Hole, e *topo.Edge) (rimCorner, bool) {
	circle, ok := e.Curve.(surfacegeom.Circle3)
	if !ok {
		return rimCorner{}, false
	}
	for part, v := range p.Voids {
		if v.Host != nil || v.Leans {
			continue
		}
		for c, disc := range holes[part].Discs {
			if disc == nil || len(disc.Loops) != 1 || len(disc.Loops[0].CoEdges) != 1 {
				continue
			}
			if rim, ok := disc.Loops[0].CoEdges[0].Edge.Curve.(surfacegeom.Circle3); ok && rim == circle {
				return rimCorner{part: part, segment: v.Discs[c]}, true
			}
		}
		if index, ok := junctionOf(v.Turned, holes[part].Body, v.Discs, circle); ok {
			return rimCorner{part: part, segment: index, junction: true}, true
		}
	}
	return rimCorner{}, false
}

// rimTool is the turned body of the meridian rp with a blend at each of corners. Its faces carry the names that the faces
// of body, the hole's body, have from the operands, and each blend its own name.
func (p Payload) rimTool(ctx context.Context, env topo.Env, rp revolveplan.Payload, body *topo.Body, corners []rimCorner,
	kind string, corner CornerBlend) (*topo.Body, float64, bool, error) {
	if junctionSharesWall(rp, corners) {
		return nil, 0, false, nil
	}
	segs := slices.Clone(rp.Profile.Outer.Segments)
	faces := topobuild.FacesByRole(body)
	names := make([][]provenance.Ref, len(segs))
	for s := range segs {
		if face := faces[fmt.Sprintf("side(0,%d)", s)]; face != nil {
			names[s] = slices.DeleteFunc(slices.Clone(face.Origins), func(r provenance.Ref) bool {
				return r.Producer == body.Origin.Producer && !blendRole(r.Role)
			})
		}
	}
	// carried is the trim error of a record whose arc-walled corner is rewritten. The rewrite states that meridian from its
	// exact lines and circle, so the tool is built as exact and the error joins the charge.
	move, carried := 0.0, 0.0
	for _, at := range corners {
		var rewritten []sectionrecord.CurveSegment
		var wall int
		var charge float64
		var ok bool
		var err error
		if at.junction {
			rewritten, wall, charge, ok, err = rewriteJunction(ctx, rp, segs, at.segment, p.Voids[at.part].Discs, move, corner)
		} else if arcWalled(segs, at.segment) {
			rewritten, wall, charge, ok, err = rimRewriteArc(ctx, rp, segs, at.segment, corner)
			carried = rp.SectionDelta
		} else {
			rewritten, wall, charge, ok, err = rimRewrite(ctx, rp, segs, at.segment, corner)
		}
		if err != nil || !ok {
			return nil, 0, false, err
		}
		move = max(move, charge)
		segs = rewritten
		names = slices.Insert(names, wall, []provenance.Ref{{Producer: env.Ref, Role: fmt.Sprintf("%s(%d)", kind, at.ordinal)}})
	}
	rp.Profile = momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: segs}}
	rp.SourceSideOrigins, rp.Carriers = [][][]provenance.Ref{names}, nil
	if carried != 0 {
		move = proofbound.AbsSumUpper(move, carried)
		rp.SectionDelta, rp.SectionCutsOnly = 0, false
	}
	tool, err := revolveplan.Build(ctx, env, rp, freeform.NewFreeformWork())
	if err != nil {
		return nil, 0, false, err
	}
	built := topobuild.FacesByRole(tool)
	for s := range segs {
		if face := built[fmt.Sprintf("side(0,%d)", s)]; face != nil {
			// The admission looks a face up by the tool's own name of it, which unnamed takes out again.
			face.Origins = append(slices.Clone(names[s]), provenance.Ref{Producer: env.Ref, Role: fmt.Sprintf("side(0,%d)", s)})
		}
	}
	return tool, move, true, nil
}

// blendRole reports the role of a fillet's or a chamfer's face.
func blendRole(role string) bool {
	return strings.HasPrefix(role, "fillet(") || strings.HasPrefix(role, "chamfer(")
}

// rimRewrite blends the corner of segs where the disc at index disc meets the hole's wall. The corner is blended on the
// material's side: in a loop that runs along the wall and out along the flat face. wall is the index of the new segment
// in the returned meridian, and charge bounds how far the blend lies from the exact one. ok is false unless both walls are whole lines and the blend ends inside the hole's wall.
func rimRewrite(ctx context.Context, rp revolveplan.Payload, segs []sectionrecord.CurveSegment, disc int,
	corner CornerBlend) ([]sectionrecord.CurveSegment, int, float64, bool, error) {
	n := len(segs)
	flat, ok := wholeRimLine(segs[disc])
	if !ok {
		return nil, 0, 0, false, nil
	}
	// The wall comes before the disc where the disc starts at the rim, and after it where the disc ends there.
	before := rimAxisOffset(rp, flat.Start) > rimAxisOffset(rp, flat.End)
	rim, axis, at := flat.End, flat.Start, (disc+1)%n
	if before {
		rim, axis, at = flat.Start, flat.End, (disc+n-1)%n
	}
	wall, ok := wholeRimLine(segs[at])
	if !ok || rimAxisOffset(rp, axis) != 0 {
		return nil, 0, 0, false, nil
	}
	other := wall.End
	if before {
		other = wall.Start
	}
	if before && wall.End != rim || !before && wall.Start != rim {
		return nil, 0, 0, false, nil
	}
	length := math.Hypot(other.U-rim.U, other.V-rim.V)
	radius := math.Hypot(rim.U-axis.U, rim.V-axis.V)
	if !(length > 0 && radius > 0) {
		return nil, 0, 0, false, nil
	}
	// The material's loop reaches past any blend that the wall can hold.
	scale := (length + radius) / radius
	out := sectionrecord.Point2{U: (rim.U - axis.U) * scale, V: (rim.V - axis.V) * scale}
	farRim := sectionrecord.Point2{U: rim.U + out.U, V: rim.V + out.V}
	farOther := sectionrecord.Point2{U: other.U + out.U, V: other.V + out.V}
	// The charge is read against the flat face's own line, so the loop's piece of it must lie on that line exactly.
	if !collinear(axis, rim, farRim) {
		return nil, 0, 0, false, nil
	}
	whole := func(a, b sectionrecord.Point2) sectionrecord.LineSeg {
		return sectionrecord.LineSeg{Start: a, End: b, TEnd: 1}
	}
	// The hole's loop walks the wall into the rim where the wall comes first. The material's loop walks it the other way.
	loop := []sectionrecord.CurveSegment{whole(farRim, rim), whole(rim, other), whole(other, farOther), whole(farOther, farRim)}
	if !before {
		loop = []sectionrecord.CurveSegment{whole(other, rim), whole(rim, farRim), whole(farRim, farOther), whole(farOther, other)}
	}
	loops, err := offset2d.ProfileCornerLoopsBudget(proofbound.NewWorkBudget(ctx),
		momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: loop}})
	if err != nil || len(loops) != 1 {
		return nil, 0, 0, false, err
	}
	ci := slices.IndexFunc(loops[0].Walks, func(w survey2d.SideWalk) bool { return w.StartU == rim.U && w.StartV == rim.V })
	if ci < 0 {
		return nil, 0, 0, false, nil
	}
	b, charge, ok := corner(sectionrecord.LoopRecord{Segments: loop}, loops[0].Walks, ci, 0)
	if !ok {
		return nil, 0, 0, false, nil
	}
	// onWall is the blend's end on the hole's wall and onFlat its end on the flat face.
	onFlat, onWall, cut := b.FA, b.FB, b.CutbackB
	if !before {
		onFlat, onWall, cut = b.FB, b.FA, b.CutbackA
	}
	if !(cut+charge < length) {
		return nil, 0, 0, false, nil
	}
	// The hole's loop walks the blend against the material's.
	joint, ok := reversed(b.Connector)
	if !ok {
		return nil, 0, 0, false, nil
	}
	if before {
		rewritten := slices.Clone(segs)
		rewritten[at], rewritten[disc] = whole(other, onWall), whole(onFlat, axis)
		return slices.Insert(rewritten, disc, joint), disc, charge, true, nil
	}
	rewritten := slices.Clone(segs)
	rewritten[disc], rewritten[at] = whole(axis, onFlat), whole(onWall, other)
	return slices.Insert(rewritten, disc+1, joint), disc + 1, charge, true, nil
}

// reversed is a blend's connector walked the other way. ok is false for a connector that is no line or arc.
func reversed(joint sectionrecord.CurveSegment) (sectionrecord.CurveSegment, bool) {
	switch s := joint.(type) {
	case sectionrecord.LineSeg:
		return sectionrecord.LineSeg{Start: s.End, End: s.Start, TEnd: 1}, true
	case sectionrecord.ArcSeg:
		s.TStart, s.TEnd = s.TEnd, s.TStart
		return s, true
	default:
		return nil, false
	}
}

// rimAxisOffset is the distance to the axis times the length of its direction.
func rimAxisOffset(rp revolveplan.Payload, q sectionrecord.Point2) float64 {
	return math.Abs((q.U-rp.Ax.AU)*rp.Ax.DV - (q.V-rp.Ax.AV)*rp.Ax.DU)
}

// junctionSharesWall declines a second edit of a junction's carrier. The
// independent corner charges require the original lines as input, and the
// first edit can place a rounded foot off their common line.
func junctionSharesWall(rp revolveplan.Payload, corners []rimCorner) bool {
	if len(corners) < 2 || !slices.ContainsFunc(corners, func(at rimCorner) bool { return at.junction }) {
		return false
	}
	segs := rp.Profile.Outer.Segments
	n := len(segs)
	uses := make(map[int]bool, len(corners)*2)
	for _, at := range corners {
		other := (at.segment + n - 1) % n
		if !at.junction {
			flat, ok := wholeRimLine(segs[at.segment])
			if !ok {
				return true
			}
			if !(rimAxisOffset(rp, flat.Start) > rimAxisOffset(rp, flat.End)) {
				other = (at.segment + 1) % n
			}
		}
		for _, wall := range [2]int{at.segment, other} {
			if junction, used := uses[wall]; used && (junction || at.junction) {
				return true
			}
			uses[wall] = at.junction
		}
	}
	return false
}

// collinear proves c on the line through a and b.
func collinear(a, b, c sectionrecord.Point2) bool {
	u := func(f float64) *big.Rat { return new(big.Rat).SetFloat64(f) }
	for _, f := range []float64{a.U, a.V, b.U, b.V, c.U, c.V} {
		if math.IsInf(f, 0) || math.IsNaN(f) {
			return false
		}
	}
	gap := func(x, y float64) *big.Rat { return new(big.Rat).Sub(u(x), u(y)) }
	return new(big.Rat).Mul(gap(b.U, a.U), gap(c.V, a.V)).Cmp(new(big.Rat).Mul(gap(b.V, a.V), gap(c.U, a.U))) == 0
}

// unnamed takes the names that the tool body gave its own faces out of rp.
func unnamed(rp *revolveplan.Payload, ref provenance.Producer) {
	if len(rp.SourceSideOrigins) != 1 {
		return
	}
	sides := slices.Clone(rp.SourceSideOrigins[0])
	for i := range sides {
		sides[i] = slices.DeleteFunc(slices.Clone(sides[i]), func(r provenance.Ref) bool {
			return r.Producer == ref && !blendRole(r.Role)
		})
	}
	rp.SourceSideOrigins = [][][]provenance.Ref{sides}
}
