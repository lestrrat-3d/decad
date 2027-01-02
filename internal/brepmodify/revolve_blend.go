package brepmodify

import (
	"context"
	"errors"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/modifyselect"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file is the revolve junction rewrite of agent-docs/modify-design.md Part R §7
// (Table RX row RX2): Fillet and Chamfer on a revolveplan.Payload
// receiver. A revolve's meridian has the same corner-to-edge mapping a prism's
// section has — an off-axis corner between two consecutive walks sweeps a
// latitude Circle3 on a full turn and a junction Arc3 on a partial one — so
// blending that edge is the same 2D corner rewrite fillet.go and chamfer.go
// already run, applied to the recorded meridian, followed by the revolve's own
// axis gates on the rewritten meridian and a rebuild through evalRevolve with
// the receiver's frame, axis, angular interval and placement.
//
// A selected edge maps to its corner by matching the stored analytic edge
// against the junction circle the build stamps (revolveplan.Payload.JunctionCircle),
// never by a topology index. An edge that matches no junction — a cap edge of a
// partial turn, or the shared on-axis edge of a wedge — is SX5
// (decaderr.ErrUnsupported).

// revolveJunction is one off-axis junction of the receiver's axis-local
// coalesced meridian walk: the placed circle it sweeps, and the recorded
// segment whose start it sits at (the leaving walk's first segment), which is
// what maps it onto the plane-local corner walk the rewrite reads.
type revolveJunction struct {
	center, axis r3.Vec
	radius       units.Value
	seg          int
}

// BlendRevolveJunctions is the shared body of Fillet and Chamfer on a
// revolveplan.Payload receiver, from the receiver/target stage on
// (agent-docs/modify-design.md Part R §4 stages 4 to 6, §7). Stage 1 — the live
// receiver, the magnitude and the selector — has already run in the caller.
func BlendRevolveJunctions(ctx context.Context, env topo.Env, sel string, edges []*topo.Edge, rp revolveplan.Payload, op BlendOp) (*topo.Body, error) {
	budget := proofbound.NewWorkBudget(ctx)
	// A displaced meridian is rewritten on its carriers, by one exact size. Without a valid record nothing says where
	// its lines and circles run.
	var carriers *prismrecord.CarrierRecord
	if rp.SectionDelta != 0 {
		cr, ok, err := rp.CarrierRecord(budget)
		if err != nil {
			return nil, err
		}
		if !ok || op.Even == 0 || op.SizeDelta != 0 {
			return nil, revolveplan.RequireExactSection(rp, "this evaluator's junction "+op.Kind)
		}
		carriers = &cr
	}
	loops, err := offset2d.ProfileCornerLoopsBudget(budget, rp.Profile)
	if err != nil {
		return nil, err
	}
	junctions, err := revolveJunctionsOf(ctx, rp)
	if err != nil {
		return nil, err
	}

	// Stage 4 (reach §4): every selected edge is a swept meridian junction
	// (SX5 otherwise), mapped to its (loop, corner) of the meridian.
	blendAt := make([]map[int]*offset2d.Blend, len(loops))
	for i := range blendAt {
		blendAt[i] = map[int]*offset2d.Blend{}
	}
	matched := make([]modifyselect.MatchedCorner, 0, len(edges))
	for ei, e := range edges {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		li, ci, found, err := matchRevolveJunction(rp, junctions, loops, e)
		if err != nil {
			return nil, fmt.Errorf(`%w; selector %s, %s`, err, sel, modifyselect.EdgeContext(ei, e))
		}
		if !found {
			return nil, fmt.Errorf(`%w: a %s of a revolve edge that is not a swept meridian junction (a cap edge, or an edge on the axis) is not supported; selector %s, %s`,
				decaderr.ErrUnsupported, op.Kind, sel, modifyselect.EdgeContext(ei, e))
		}
		matched = append(matched, modifyselect.NewMatchedCorner(ei, e, li, ci, loops[li]))
		blendAt[li][ci] = nil // marked; the blend is computed in stage 5
	}

	if carriers != nil {
		straight := rp.StraightAxisEntries(*carriers, loops, func(li int) bool {
			return slices.ContainsFunc(matched, func(m modifyselect.MatchedCorner) bool { return m.Loop == li })
		})
		section, err := blendCarrierSection(ctx, budget, rp.Profile, straight, loops, matched, sel, op.Even, op.Kind == string(breprecord.BandFillet), nil)
		if err != nil {
			return nil, err
		}
		shifted, err := blendedShift(rp, loops, matched, op, sel, func(shift prismrecord.CarrierRecord) (prismrecord.CarrierRecord, error) {
			moved, err := blendCarrierSection(ctx, budget, rp.Profile, addRecord(straight, shift), loops, matched, sel, op.Even,
				op.Kind == string(breprecord.BandFillet), nil)
			return moved.record, err
		})
		if err != nil {
			return nil, err
		}
		return buildBlendedMeridian(ctx, env, sel, matched, shifted, op.Kind, section.profile, section.segs, &section.record, rp.BlendDelta, nil)
	}

	// Stage 5: the construction's own gates per corner — S4, then S5 for a
	// fillet (a chord has no S5).
	for _, corner := range matched {
		if err := survey2d.WallBudgetStep(budget); err != nil {
			return nil, err
		}
		cb, err := op.Corner(loops[corner.Loop], corner.Loop, corner.Corner, corner.Edge)
		if err != nil {
			return nil, fmt.Errorf(`%w; selector %s, %s`, err, sel, corner)
		}
		blendAt[corner.Loop][corner.Corner] = cb
	}

	profile, blendSegs, err := offset2d.RewriteProfileBudget(budget, rp.Profile, loops, blendAt)
	if err != nil {
		return nil, err
	}

	// Stage 6: the base §5 audit of the rewritten meridian (S8, S6, S7, S9).
	if err := offset2d.AuditRewriteBudget(budget, rp.Profile, profile, loops, blendAt); err != nil {
		if errors.Is(err, context.Canceled) {
			return nil, context.Canceled
		}
		if errors.Is(err, context.DeadlineExceeded) {
			return nil, context.DeadlineExceeded
		}
		return nil, modifyselect.WrapAuditError(sel, matched, err)
	}

	rounded, err := meridianRounding(sel, rp, loops, blendAt, profile, op, prismrecord.ZeroCarrierRecord(rp.Profile))
	if err != nil {
		return nil, err
	}
	shifted, err := blendedShift(rp, loops, matched, op, sel, func(shift prismrecord.CarrierRecord) (prismrecord.CarrierRecord, error) {
		moved, err := meridianRounding(sel, rp, loops, blendAt, profile, op, shift)
		return prismrecord.CarrierRecord{SectionDelta: moved}, err
	})
	if err != nil {
		return nil, err
	}
	var held []sectionrecord.CurveSegment
	if rounded != 0 {
		held = heldSegments(rp, loops, profile, blendSegs)
	}
	return buildBlendedMeridian(ctx, env, sel, matched, shifted, op.Kind, profile, blendSegs, nil, rounded, held)
}

// blendedShift is rp with the ArcShift and ShiftedLines of its blend at the matched corners. A corner whose two walls
// hold their own carriers is where it belongs, and so is its blend. At any other corner the walls' shift moves the
// blend's feet and centre by more than itself, so the blend's whole displacement is read once more with the shift on
// every wall and corner that has it: blend answers that for the added entries.
func blendedShift(rp revolveplan.Payload, loops []survey2d.CornerLoop, matched []modifyselect.MatchedCorner, op BlendOp, sel string,
	blend func(prismrecord.CarrierRecord) (prismrecord.CarrierRecord, error)) (revolveplan.Payload, error) {
	if rp.ArcShift == 0 {
		return rp, nil
	}
	shift := prismrecord.ZeroCarrierRecord(rp.Profile)
	wall := func(seg sectionrecord.CurveSegment) bool {
		_, arc := seg.(sectionrecord.ArcSeg)
		return arc || rp.ShiftedLines
	}
	for li, loop := range append([]sectionrecord.LoopRecord{rp.Profile.Outer}, rp.Profile.Holes...) {
		for i, seg := range loop.Segments {
			if wall(seg) {
				shift.Segment[li][i] = rp.ArcShift
			}
			if wall(seg) || wall(loop.Segments[(i+1)%len(loop.Segments)]) {
				shift.Junction[li][i] = rp.ArcShift
			}
		}
	}
	touched := slices.ContainsFunc(matched, func(m modifyselect.MatchedCorner) bool {
		segs := loops[m.Loop].Walks[m.Corner].Segs
		n := len(shift.Junction[m.Loop])
		return len(segs) > 0 && shift.Junction[m.Loop][(segs[0]+n-1)%n] != 0
	})
	if !touched {
		return rp, nil
	}
	moved, err := blend(shift)
	if err != nil {
		return revolveplan.Payload{}, err
	}
	if proofbound.IsNonFinite(moved.SectionDelta) {
		return revolveplan.Payload{}, fmt.Errorf(`%w: no bound is proven for this junction %s beside a shifted arc; selector %s`,
			decaderr.ErrUnsupported, op.Kind, sel)
	}
	rp.ArcShift = max(rp.ArcShift, moved.SectionDelta)
	rp.ShiftedLines = rp.ShiftedLines || op.Kind != string(breprecord.BandFillet)
	return rp, nil
}

// addRecord is cr with the entries of add on top of its own.
func addRecord(cr, add prismrecord.CarrierRecord) prismrecord.CarrierRecord {
	out := cr.Clone()
	for _, part := range [][2][][]float64{{out.Segment, add.Segment}, {out.Junction, add.Junction}} {
		for li := range part[1] {
			for i, by := range part[1][li] {
				if by != 0 {
					part[0][li][i] = proofbound.AbsSumUpper(part[0][li][i], by)
				}
			}
		}
	}
	return out
}

// meridianRounding bounds how far the rewrite of an exact meridian lies from the blend asked for: the rounding of its
// new coordinates, how far the size may be from the one asked for, what an earlier blend left (rp.BlendDelta), and the
// entries of extra. It is zero where the record states every blend exactly.
func meridianRounding(sel string, rp revolveplan.Payload, loops []survey2d.CornerLoop, blendAt []map[int]*offset2d.Blend,
	profile momentinput.Profile, op BlendOp, extra prismrecord.CarrierRecord) (float64, error) {
	base := prismrecord.ZeroCarrierRecord(rp.Profile)
	if rp.BlendDelta != 0 {
		for li := range base.Segment {
			for i := range base.Segment[li] {
				base.Segment[li][i], base.Junction[li][i] = rp.BlendDelta, rp.BlendDelta
			}
		}
	}
	base = addRecord(base, extra)
	clearAxisWalks(base, rp, loops, blendAt)
	sections := append([]sectionrecord.LoopRecord{rp.Profile.Outer}, rp.Profile.Holes...)
	record, ok := blendRecord(base, sections, loops, blendAt, profile, op.Even, op.SizeDelta, nil)
	if ok {
		if finished, err := carrierFinishRecord(record); err == nil {
			return finished.SectionDelta, nil
		}
	}
	return 0, fmt.Errorf(`%w: no bound is proven for the rounding of this junction %s; selector %s`,
		decaderr.ErrUnsupported, op.Kind, sel)
}

// clearAxisWalks zeroes base's entries on each walk of a rewritten loop that merges segments lying exactly on the axis
// (OnAxisExactly), and on the junctions inside it: a Union leaves such a wall in pieces, and no blend moves it. The
// walk's end junctions keep their entries (agent-docs/modify-design.md §7.1). blendRecord refuses a merged walk with an
// entry, so this changes no answer it gave before.
func clearAxisWalks(base prismrecord.CarrierRecord, rp revolveplan.Payload, loops []survey2d.CornerLoop,
	blendAt []map[int]*offset2d.Blend) {
	exact := prismrecord.ZeroCarrierRecord(rp.Profile)
	for li, loop := range loops {
		if len(blendAt[li]) == 0 {
			continue
		}
		for _, w := range loop.Walks {
			if len(w.Segs) < 2 || !rp.OnAxisExactly(exact, li, w.Segs) {
				continue
			}
			for i, s := range w.Segs {
				base.Segment[li][s] = 0
				if i < len(w.Segs)-1 {
					base.Junction[li][s] = 0
				}
			}
		}
	}
}

// buildBlendedMeridian turns rp's rewritten meridian over rp's own angles. record is the rewritten meridian's carrier
// record, nil where the receiver has no section error, rounded is the result's BlendDelta and held its BlendHeld.
func buildBlendedMeridian(ctx context.Context, env topo.Env, sel string, matched []modifyselect.MatchedCorner, rp revolveplan.Payload,
	kind string, profile momentinput.Profile, segs []map[int]struct{}, record *prismrecord.CarrierRecord, rounded float64,
	held []sectionrecord.CurveSegment) (*topo.Body, error) {
	// The rewritten meridian is a NEW record: no axis resolution has seen it,
	// so its own side gate, axis-contact audit and snap allowances are proven
	// here, and the build below continues the same free-form work counter
	// (agent-docs/spline-design.md §5.2).
	work := freeform.NewFreeformWork()
	ax, err := rp.BlendAxis(ctx, profile, work)
	if err != nil {
		return nil, modifyselect.WrapAuditError(sel, matched, err)
	}

	out := revolveplan.Payload{
		Profile:      profile,
		Frame:        rp.Frame,
		OriginRest:   rp.OriginRest,
		Ax:           ax,
		Phi0:         rp.Phi0,
		Phi1:         rp.Phi1,
		Full:         rp.Full,
		Den:          rp.Den,
		Xform:        rp.Xform,
		RadialProof:  ax.RadialProof,
		BlendSegs:    segs,
		BlendKind:    kind,
		BlendDelta:   rounded,
		BlendHeld:    held,
		ArcShift:     rp.ArcShift,
		ShiftedLines: rp.ShiftedLines,
		SliverLines:  rp.SliverLines,
	}
	if record == nil && rounded != 0 && rp.BlendDelta == 0 && rp.ArcShift == 0 {
		out.ExactWalls, out.ConnectorWalls = blendWalls(rp.Profile.Outer, profile.Outer, segs)
	}
	if record != nil && record.SectionDelta != 0 {
		out.SectionDelta, out.SectionWhole, out.Carriers = record.SectionDelta, true, record
	}
	return revolveplan.Build(ctx, env, out, work)
}

// blendWalls splits the outer loop a blend rewrote from receiver, an exact meridian: the walls that lie on a carrier of
// receiver, and the walls the blend added.
func blendWalls(receiver, loop sectionrecord.LoopRecord,
	segs []map[int]struct{}) (exact, connectors []sectionrecord.CurveSegment) {
	for i, seg := range loop.Segments {
		if len(segs) > 0 {
			if _, added := segs[0][i]; added {
				connectors = append(connectors, seg)
				continue
			}
		}
		if slices.ContainsFunc(receiver.Segments, func(from sectionrecord.CurveSegment) bool {
			return prismcells.SameCarrier(from, seg)
		}) {
			exact = append(exact, seg)
		}
	}
	return exact, connectors
}

// revolveJunctionsOf lists every off-axis junction of the receiver, per loop,
// in the axis-local coalesced walk the build itself reads (revolveaxis.ResolveLoop).
// A loop that is one whole closed curve has none, and a junction on the axis
// sweeps a point rather than an edge.
func revolveJunctionsOf(ctx context.Context, rp revolveplan.Payload) ([][]revolveJunction, error) {
	work := freeform.NewFreeformWork()
	basis := rp.Basis()
	loops := append([]sectionrecord.LoopRecord{rp.Profile.Outer}, rp.Profile.Holes...)
	out := make([][]revolveJunction, len(loops))
	for li, loop := range loops {
		resolved, err := revolveaxis.ResolveLoop(ctx, loop, work, "the revolve junction blend",
			rp.ChargedWalk, rp.Ax.SnapTol)
		if err != nil {
			return nil, err
		}
		if resolved.SingleClosed {
			continue
		}
		for _, w := range resolved.Walks {
			if w.StartV == 0 || len(w.Segs) == 0 {
				continue
			}
			out[li] = append(out[li], newRevolveJunction(rp, basis, w.StartU, w.StartV, w.Segs[0]))
		}
	}
	return out, nil
}

func newRevolveJunction(rp revolveplan.Payload, basis revolvemesh.RevolveBasis, z, rho float64, seg int) revolveJunction {
	center, axis, radius := rp.JunctionCircle(basis, z, rho)
	return revolveJunction{center: center, axis: axis, radius: radius, seg: seg}
}

// matchRevolveJunction maps a selected edge to the (loop, corner) of the
// plane-local corner walk whose junction swept it. The edge must carry the
// curve kind the receiver's sweep stamps — a Circle3 on a full turn, an Arc3
// on a partial one — with the centre, axis and radius of one junction circle
// exactly (both radii are millimetre values, so their magnitudes compare
// directly): the build stamps both from revolveplan.Payload.JunctionCircle over the
// same payload, so an equal edge is that junction's own and a cap edge (whose
// circle lies in a cap plane) or any other curve matches none. found is false
// for every such edge. A junction whose leaving walk starts at a recorded
// segment no plane-local corner starts at — the two coalescings disagreeing
// about a near-collinear run — is refused as decaderr.ErrUnsupported rather than mapped
// to a neighbouring corner.
func matchRevolveJunction(rp revolveplan.Payload, junctions [][]revolveJunction, loops []survey2d.CornerLoop, e *topo.Edge) (int, int, bool, error) {
	var center, axis r3.Vec
	var radius units.Value
	switch c := e.Curve.(type) {
	case surfacegeom.Circle3:
		if !rp.Full {
			return 0, 0, false, nil
		}
		center, axis, radius = c.Center, c.Axis, c.Radius
	case surfacegeom.Arc3:
		if rp.Full {
			return 0, 0, false, nil
		}
		center, axis, radius = c.Center, c.Axis, c.Radius
	default:
		return 0, 0, false, nil
	}
	for li, js := range junctions {
		for _, j := range js {
			if j.center != center || j.axis != axis || j.radius.Mag() != radius.Mag() {
				continue
			}
			for ci, w := range loops[li].Walks {
				if len(w.Segs) > 0 && w.Segs[0] == j.seg {
					return li, ci, true, nil
				}
			}
			return 0, 0, false, fmt.Errorf(`%w: the revolve junction at recorded segment %d of loop %d is no corner of the recorded meridian's own walk`, decaderr.ErrUnsupported, j.seg, li)
		}
	}
	return 0, 0, false, nil
}
