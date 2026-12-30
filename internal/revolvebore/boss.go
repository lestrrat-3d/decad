package revolvebore

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/classbgeom"
	"github.com/lestrrat-3d/decad/internal/compositesweep"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// Boss is a round post that a Union joins to a bored Revolve (agent-docs/coplanar-contact-design.md §29.11). The post
// stands parallel to the axis strictly inside the meridian's smallest radius and apart from the bore, starts within the
// Revolve's length and ends past one of its flat ends, so it adds only the part past that end.
type Boss struct {
	// Tool is the part of the post past the end it crosses, in the Revolve's axial frame.
	Tool prismrecord.Payload
	// Original is the post as given.
	Original prismrecord.Payload
	// High says the post crosses the end at the meridian's High level, and Low otherwise.
	High bool
	// Reversed says that the post's normal runs against the axis, as the map into the axial frame proved.
	Reversed bool
	// Origins names the post's faces by their roles.
	Origins map[string][]provenance.Ref
}

// PrepareBoss admits the Union of a bored Revolve and a round post. ok is false, with no error, where the pair is not
// of that class.
func PrepareBoss(ctx context.Context, target, tool *topo.Body) (Payload, bool, error) {
	if err := ctx.Err(); err != nil {
		return Payload{}, false, err
	}
	if target == nil || tool == nil || !target.Solid || !tool.Solid ||
		target.Kind != topo.BodySolid || tool.Kind != topo.BodySolid {
		return Payload{}, false, nil
	}
	p, ok := target.Payload.(Payload)
	if !ok || p.Boss != nil {
		return Payload{}, false, nil
	}
	original, ok := toolOperand(tool)
	if !ok || len(original.Profile.Outer.Segments) != 1 {
		return Payload{}, false, nil
	}
	if _, round := original.Profile.Outer.Segments[0].(sectionrecord.CircleSeg); !round {
		return Payload{}, false, nil
	}
	c := p.Candidate
	mapped, high, reversed, ok, err := mapBoss(ctx, c, original)
	if err != nil || !ok {
		return Payload{}, false, err
	}
	post, ok := mapped.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok || !InsideRadius(mapped.Profile.Outer, c.Meridian.MinRadius) {
		return Payload{}, false, nil
	}
	budget := proofbound.NewWorkBudget(ctx)
	// The boundaries keep apart, and neither section lies in the other.
	postClear, err := prismcells.CircleClear(budget, post, c.Tool.Profile.Outer, 0)
	if err != nil || !postClear {
		return Payload{}, false, err
	}
	apart, err := prismcells.SectionsApart(ctx, budget, []momentinput.Profile{{Outer: c.Tool.Profile.Outer}},
		[]momentinput.Profile{{Outer: mapped.Profile.Outer}})
	if err != nil || !apart {
		return Payload{}, false, err
	}
	// The record is built afresh, so its placement base is the pair's own transforms.
	p.placement = placementBase{}
	p.Boss = &Boss{Tool: mapped, Original: original, High: high, Reversed: reversed, Origins: sourceOrigins(tool)}
	return p, true, nil
}

// mapBoss writes the post in the axial frame and cuts it to the part past the end it crosses.
func mapBoss(ctx context.Context, c Candidate, original prismrecord.Payload) (tool prismrecord.Payload, high, reversed, ok bool, err error) {
	mer := c.Meridian
	mapped, ok, err := MapAxial(ctx, c.Revolve, mer.Low, mer.High, original)
	if err != nil || !ok {
		return prismrecord.Payload{}, false, false, false, err
	}
	tool = mapped.Payload
	switch {
	case tool.Z0 >= mer.Low && tool.Z0 <= mer.High && tool.Z1 > mer.High:
		tool.Z0 = mer.High
		return tool, true, mapped.reversed, true, nil
	case tool.Z1 >= mer.Low && tool.Z1 <= mer.High && tool.Z0 < mer.Low:
		tool.Z1 = mer.Low
		return tool, false, mapped.reversed, true, nil
	}
	return prismrecord.Payload{}, false, false, false, nil
}

// addBoss stands the post on the end of a built bored Revolve that it crosses, and restates the body's readings.
func addBoss(ctx context.Context, env topo.Env, body *topo.Body, c Candidate, boss Boss) error {
	post, err := prismrecord.Build(ctx, env, boss.Tool, freeform.NewFreeformWork())
	if err != nil {
		return err
	}
	segment, near, far := c.Meridian.LowCapSegment, "capEnd", "capStart"
	if boss.High {
		segment, near, far = c.Meridian.HighCapSegment, "capStart", "capEnd"
	}
	posts := topobuild.FacesByRole(post)
	end := resultFacesByRole(body)[fmt.Sprintf("side(0,%d)", segment)]
	foot, top, wall := posts[near], posts[far], posts["side(0,0)"]
	if end == nil || foot == nil || top == nil || wall == nil {
		return fmt.Errorf("%w: boss needs an end face and the post's faces", decaderr.ErrUnsupported)
	}
	area := proofbound.BoundedSub(proofbound.MeasuredScalar(end.Area, end.AreaBound),
		proofbound.MeasuredScalar(foot.Area, foot.AreaBound))
	if proofbound.AdmitAbove(area, 0) != proofbound.SurvAdmit {
		return fmt.Errorf("%w: bore end area is not proven positive", decaderr.ErrUnsupported)
	}
	end.Area, end.AreaBound = area.Value, area.Bound
	// The rim leaves the post's foot for the end face, as a hole walked against the post's wall. The foot's own
	// direction is not read: a prism's two caps do not both walk their rims against their walls.
	sewn := map[*topo.Edge]struct{}{}
	for _, loop := range foot.Loops {
		if len(loop.CoEdges) != 1 {
			return fmt.Errorf("%w: a boss rim is one whole circle", decaderr.ErrUnsupported)
		}
		forward, found := wallDirection(wall, loop.CoEdges[0].Edge)
		if !found {
			return fmt.Errorf("%w: the post's wall does not use its rim", decaderr.ErrUnsupported)
		}
		loop.Outer = false
		loop.CoEdges[0].Forward = !forward
		end.Loops = append(end.Loops, loop)
		for _, use := range loop.CoEdges {
			for i, face := range use.Edge.Faces {
				if face == foot {
					use.Edge.Faces[i] = end
				}
			}
			sewn[use.Edge] = struct{}{}
		}
	}
	for i, face := range []*topo.Face{wall, top} {
		for k := range face.Origins {
			if face.Origins[k].Producer == body.Origin.Producer {
				face.Origins[k].Role = []string{"side(2,0)", far}[i]
			}
		}
		source := []string{"side(0,0)", far}[i]
		if boss.Reversed && i == 1 {
			source = near
		}
		for _, ref := range boss.Origins[source] {
			if !slices.Contains(face.Origins, ref) {
				face.Origins = append(face.Origins, ref)
			}
		}
	}
	shell := body.Lumps[0].Shells[0]
	shell.Faces = append(shell.Faces, wall, top)
	if err := compositesweep.AuditBoundary(ctx, body, sewn); err != nil {
		return err
	}
	for _, edge := range topobuild.Edges(body) {
		if len(edge.Faces) != 2 {
			return fmt.Errorf("%w: boss boundary is not closed", decaderr.ErrUnsupported)
		}
	}
	addBounds(body, post.Bounds)
	return Add(body, post)
}

// wallDirection is the direction wall walks edge.
func wallDirection(wall *topo.Face, edge *topo.Edge) (bool, bool) {
	for _, loop := range wall.Loops {
		for _, use := range loop.CoEdges {
			if use.Edge == edge {
				return use.Forward, true
			}
		}
	}
	return false, false
}

// addBounds widens body's box to hold the post's.
func addBounds(body *topo.Body, post measurement.Box) {
	box := &body.Bounds
	box.Min = r3.Vec{X: min(box.Min.X, post.Min.X), Y: min(box.Min.Y, post.Min.Y), Z: min(box.Min.Z, post.Min.Z)}
	box.Max = r3.Vec{X: max(box.Max.X, post.Max.X), Y: max(box.Max.Y, post.Max.Y), Z: max(box.Max.Z, post.Max.Z)}
	if post.Bound.Base() > box.Bound.Base() {
		box.Bound, box.Exactness = post.Bound, post.Exactness
	}
}

// toolOperand reads the prism record of an undisplaced solid tool.
func toolOperand(tool *topo.Body) (prismrecord.Payload, bool) {
	pp, ok := tool.Payload.(prismrecord.Payload)
	if !ok || pp.SurfaceResult || pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 ||
		!(pp.Z0 < pp.Z1) || len(pp.Profile.Holes) != 0 || len(pp.BlendSegs) != 0 || pp.BlendKind != "" ||
		len(pp.Profile.Outer.Segments) == 0 || !classbgeom.NaturalRecord([]sectionrecord.LoopRecord{pp.Profile.Outer}) {
		return prismrecord.Payload{}, false
	}
	den0, den1 := pp.DenotedZ0(), pp.DenotedZ1()
	z0, z1 := proofarith.FloatRat(pp.Z0), proofarith.FloatRat(pp.Z1)
	if den0 == nil || den1 == nil || z0 == nil || z1 == nil || den0.Cmp(z0) != 0 || den1.Cmp(z1) != 0 {
		return prismrecord.Payload{}, false
	}
	return pp, true
}
