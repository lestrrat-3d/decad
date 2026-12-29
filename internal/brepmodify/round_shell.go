package brepmodify

import (
	"context"
	"errors"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/cupwall"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/prismshell"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// roundShellCall states which caps of the receiver a shell removes and how thick its
// wall is. In carries the receiver's prism with the sense outward.
type roundShellCall struct {
	In                     prismshell.CapShellInput
	RemoveStart, RemoveEnd bool
	Hooks                  Hooks
	// CapRoles states that In.Prism is the receiver's own, so the shell's caps
	// take the names a prism shell's caps have.
	CapRoles bool
}

// buildRoundShell builds the outward shell of a prism as the true offset: the
// section's rounded offset, the cap loops beside each kept cap filleted by the
// wall thickness, and the receiver's own faces as the cavity
// (agent-docs/modify-design.md §8). A receiver it cannot round answers with an
// error that wraps decaderr.ErrUnsupported.
func buildRoundShell(ctx context.Context, env topo.Env, call roundShellCall) (*topo.Body, error) {
	pp := call.In.Prism
	if len(pp.Profile.Holes) != 0 {
		return nil, fmt.Errorf(`%w: a holed section is not rounded`, decaderr.ErrUnsupported)
	}
	if call.RemoveStart && call.RemoveEnd {
		return nil, fmt.Errorf(`%w: a tube has no cap loop to round`, decaderr.ErrUnsupported)
	}
	if err := pp.RequireExactSection("shells"); err != nil {
		return nil, err
	}
	budget := proofbound.NewWorkBudget(ctx)
	offset, err := call.In.OffsetSection(budget)
	if err != nil {
		return nil, err
	}
	offsetDelta, err := call.In.SectionDelta(budget)
	if err != nil {
		return nil, err
	}

	outer := pp
	outer.Profile = offset
	outer.SectionDelta = offsetDelta
	if !call.RemoveStart {
		outer.Z0, outer.Z0Delta, outer.Z0Denoted = call.In.StepLevel(pp.Z0, pp.Z0Delta, pp.Z0Denoted, -1)
	}
	if !call.RemoveEnd {
		outer.Z1, outer.Z1Delta, outer.Z1Denoted = call.In.StepLevel(pp.Z1, pp.Z1Delta, pp.Z1Denoted, 1)
	}
	if outer.SectionDelta != 0 || outer.Z0Delta != 0 || outer.Z1Delta != 0 {
		return nil, fmt.Errorf(`%w: the offset block's coordinates are not exact floats`, decaderr.ErrUnsupported)
	}
	node, err := outer.Placed(ctx, env, pp.Xform)
	if err != nil {
		return nil, err
	}
	caps := CapsOf(node)
	var edges []*topo.Edge
	for _, end := range []struct {
		removed bool
		face    *topo.Face
	}{{call.RemoveStart, caps.Start}, {call.RemoveEnd, caps.End}} {
		if end.removed {
			continue
		}
		if end.face == nil {
			return nil, fmt.Errorf(`%w: the offset prism has no cap face`, decaderr.ErrUnsupported)
		}
		for _, use := range end.face.Loops[0].CoEdges {
			edges = append(edges, use.Edge)
		}
	}
	rounded, err := Fillet(ctx, env, node, FilletCall{
		Sel: "the cap edges of an outward shell", Edges: edges,
		R: call.In.HeldThickness, RDelta: call.In.ThicknessDelta, Hooks: call.Hooks,
	})
	if err != nil {
		return nil, err
	}
	bp, ok := rounded.Body.Payload.(breprecord.Payload)
	if !ok {
		return nil, fmt.Errorf(`%w: the rounded offset is not a face record`, decaderr.ErrUnsupported)
	}
	if err := addCavity(&bp, pp, call); err != nil {
		return nil, err
	}
	bp.Upstream, bp.Reads, bp.Walks, bp.LoopPatches = nil, nil, nil, nil
	if call.CapRoles {
		nameCaps(&bp, outer, pp, call)
	}
	// The record is the thickness-t offset of a block with nothing rounded in
	// floats (agent-docs/modify-design.md §8).
	if box, ok := prismBox(pp); ok && call.In.ThicknessDelta == 0 {
		bp.RoundedShell = breprecord.NewRoundedShell(bp.Faces, pp.Frame, massmoment.RoundedShell{
			Lo: box.Lo, Hi: box.Hi, Thickness: call.In.HeldThickness,
			Removed: [3][2]bool{{}, {}, {call.RemoveStart, call.RemoveEnd}},
		})
	}
	return markRound(breprecord.Build(ctx, env, bp))
}

// markRound states that the built shell rounds every convex corner of its outer wall.
func markRound(body *topo.Body, err error) (*topo.Body, error) {
	if err == nil {
		body.RoundOuter = true
	}
	return body, err
}

// addCavity adds the receiver's faces, facing into it, and cuts the rim hole in
// the offset's face at each removed cap.
func addCavity(bp *breprecord.Payload, pp prismrecord.Payload, call roundShellCall) error {
	cavity, err := breprecord.OfPrism(pp)
	if err != nil {
		return err
	}
	bp.Faces = slices.Clone(bp.Faces)
	outerFaces := len(bp.Faces)
	for _, face := range cavity.Faces {
		face.Role = ""
		removed := face.Planar() && (face.Outward && call.RemoveEnd || !face.Outward && call.RemoveStart)
		if !removed {
			bp.Faces = append(bp.Faces, face.Reversed())
			continue
		}
		if err := cutRim(bp.Faces[:outerFaces], face); err != nil {
			return err
		}
	}
	bp.AssignRoles()
	return nil
}

// nameCaps gives the shell's cap faces the roles a prism shell's have: the
// outer caps capStart and capEnd, or for a cup its one kept cap capStart and
// the pocket floor shellCap.
func nameCaps(bp *breprecord.Payload, outer, inner prismrecord.Payload, call roundShellCall) {
	cup := call.RemoveStart != call.RemoveEnd
	for i, face := range bp.Faces {
		if !face.Planar() || face.Frame != inner.Frame {
			continue
		}
		start := face.Z0 == outer.Z0 && !face.Outward && !call.RemoveStart
		end := face.Z0 == outer.Z1 && face.Outward && !call.RemoveEnd
		switch {
		case start, end && cup:
			bp.Faces[i].Role = provenance.RoleCapStart
		case end:
			bp.Faces[i].Role = provenance.RoleCapEnd
		case cup && (face.Z0 == inner.Z0 && face.Outward && !call.RemoveStart ||
			face.Z0 == inner.Z1 && !face.Outward && !call.RemoveEnd):
			bp.Faces[i].Role = cupwall.RoleShellCap
		}
	}
}

// cutRim adds the removed cap's outline as a hole of the offset face that lies in the
// same plane and faces the same way.
func cutRim(outer []breprecord.Face, rim breprecord.Face) error {
	for i, face := range outer {
		if !face.Planar() || face.Frame != rim.Frame || face.Z0 != rim.Z0 || face.Outward != rim.Outward {
			continue
		}
		// A hole is walked against its outer loop, segment for segment.
		hole := sectionrecord.LoopRecord{Segments: slices.Clone(rim.Region.Outer.Segments)}
		slices.Reverse(hole.Segments)
		for k, segment := range hole.Segments {
			hole.Segments[k] = brepgeom.ReverseSegment(segment)
		}
		region := momentinput.Profile{Outer: face.Region.Outer, Holes: append(slices.Clone(face.Region.Holes), hole)}
		outer[i].Region = &region
		return nil
	}
	return fmt.Errorf(`%w: the offset has no face in the removed cap's plane`, decaderr.ErrUnsupported)
}

// roundShell tries buildRoundShell for an outward shell. taken is false where
// the receiver takes another route.
func roundShell(ctx context.Context, env topo.Env, call roundShellCall) (*topo.Body, bool, error) {
	if call.In.Sense > 0 || call.Hooks.Mesher == nil {
		return nil, false, nil
	}
	// Only a rectangular block is rounded so far.
	if _, box := prismBox(call.In.Prism); !box {
		return nil, false, nil
	}
	out, err := buildRoundShell(ctx, env, call)
	if errors.Is(err, decaderr.ErrUnsupported) || errors.Is(err, decaderr.ErrDegenerate) {
		return nil, false, nil
	}
	return out, true, err
}
