package revolveshell

import (
	"context"
	"errors"
	"fmt"

	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/shellsurvey"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file is the revolve shell of agent-docs/modify-design.md Part R §9.3 (Table RX
// row RX2, Table BX rows BX6 and BX7): Shell on a revolvePayload receiver. A
// surface of revolution's normal lies in its meridian plane, so a wall of
// thickness t behind every kept face is the meridian's own offset swept over
// the receiver's unchanged angular interval. The offset is the same exact
// line/arc construction a prism shell runs (shell.go), taken on the
// EFFECTIVE meridian: the recorded region where it stays off the axis, and
// otherwise the region united with its own mirror image across the axis and
// cut back to the non-negative radial half-plane, so a walk on the axis grows
// no wall.
//
// Three calls build. A partial turn with both angular caps removed sweeps the
// wall region over the receiver's own interval. A full turn under
// ShellClosed sweeps it a whole turn into a closed hollow body: the cavity
// wall is the offset's own swept surface, a void shell beside the outer one
// (internal/revolveplan/build.go's fullRevolveShellsContext). A side opening — a connected
// run of generated side faces removed, on a full turn or beside both removed
// angular caps — sweeps the open-chain wall region closed at each opening by
// agent-docs/modify-design.md Part O's Table RO rim instead (SideWall).
// Every other selection refuses before a face is made: a kept angular cap and
// a holed meridian are SX8, and so is an effective meridian whose mirror union
// would hold a hole or whose offset reaches across the axis, a removed run that
// is not one proper connected run, and one that leaves two wall regions; an
// opening end at a smooth corner is that document's SO1, and a rim running past
// the removed walk's far end its SO2.

// Shell is Shell's revolve receiver, from reach §4's stage 4 on.
// Stage 1 — the live receiver, the options, the magnitude and the selector —
// has already run in Shell. removed is nil for a ShellClosed full turn. s
// is +1 inward, −1 outward.
func Shell(ctx context.Context, env topo.Env, b *topo.Body, rp revolveplan.Payload,
	startCap, endCap *topo.Face, removed []*topo.Face, s float64, t units.Value, tmm, tDelta, tol float64) (*topo.Body, error) {
	budget := proofbound.NewWorkBudget(ctx)
	// A meridian with a shifted arc is offset only as a closed full turn: the displacement proof reads each arc's walk
	// over the shift. A removed face's rim cut reads the removed walk too, and a moved centre or line has no proof at all.
	shiftRefusal := fmt.Errorf(`%w: this evaluator's revolve shell has no bound for a meridian whose arcs lie up to %v mm off their own`,
		decaderr.ErrUnsupported, rp.ArcShift)
	if rp.ArcShift != 0 && (len(removed) != 0 || !rp.Full || !rp.ShiftIsRadial()) {
		return nil, shiftRefusal
	}
	// A displaced meridian is offset only where its record says how far each corner is from the exact one.
	carriers, err := exactCurveCarriers(budget, rp)
	if err != nil {
		return nil, err
	}

	// Stage 4 (reach §4): the receiver and its targets.
	if len(rp.Profile.Holes) > 0 {
		return nil, fmt.Errorf(`%w: a shell of a revolve whose meridian holds %d hole(s) is not supported; its offset would carry a hole-lining wall (modify-reach SX8)`, decaderr.ErrUnsupported, len(rp.Profile.Holes))
	}
	var start, end bool
	sides := 0
	removedSegs := map[int]struct{}{}
	for _, f := range removed {
		switch {
		case startCap != nil && f == startCap:
			start = true
		case endCap != nil && f == endCap:
			end = true
		default:
			sides++
			if err := sideFaceSegments(b, f, removedSegs); err != nil {
				return nil, err
			}
		}
	}
	if !rp.Full && (!start || !end) {
		// A kept angular cap needs a wall at constant distance behind a plane
		// through the axis; that offset plane is no constant-angle cap, so no
		// change of the angular interval builds it (reach §9.3).
		return nil, fmt.Errorf(`%w: a partial-revolve shell must remove both angular caps; a kept cap's wall is a plane at constant distance from it, which no revolve holds (modify-reach SX8)`, decaderr.ErrUnsupported)
	}

	if err := budget.Err(); err != nil {
		return nil, err
	}
	loops, err := offset2d.ProfileCornerLoopsBudget(budget, rp.Profile)
	if err != nil {
		return nil, err
	}
	walks := loops[0].Walks
	for i := range walks {
		walks[i].SegmentWalk = survey2d.ShiftedWalk(walks[i].SegmentWalk, rp.ArcShift)
	}
	if rp.SectionDelta != 0 {
		straight := rp.StraightAxisEntries(carriers, loops[:1], func(int) bool { return true })
		if !widenCorners(walks, straight) {
			return nil, revolveplan.RequireExactSection(rp, "this evaluator's revolve shell")
		}
	}
	axisAt := -1
	for i, w := range walks {
		if !rp.Ax.IsAxis(rp.Ax.Walk(w.SegmentWalk)) {
			continue
		}
		if axisAt >= 0 {
			// Two separate on-axis walks: the meridian united with its mirror
			// image encloses the axis span between them, a hole.
			return nil, fmt.Errorf(`%w: the revolve meridian meets the axis along more than one walk, so its mirror union holds a hole (modify-reach SX8)`, decaderr.ErrUnsupported)
		}
		axisAt = i
	}
	var removedWalks map[int]struct{}
	if sides > 0 {
		removedWalks, err = RemovedWalks(walks, axisAt, removedSegs)
		if err != nil {
			return nil, err
		}
	}

	// Stage 5 (reach §4; modify §8): S18, then S10's section limit, inward
	// only, on the effective meridian. A partial turn with both caps open and
	// a full turn both keep no angular floor, so the section limit is the
	// only one. A side opening opens the cavity through the removed faces, so
	// no section limit applies: the open chain's own offset, its S11a drop
	// gate and the §5 audit of its wall section decide it.
	if s > 0 && sides == 0 {
		inradius, enough, err := Inradius(budget, rp.Profile, rp.Ax, axisAt >= 0, tmm, tDelta, tol)
		if err != nil {
			return nil, err
		}
		if err := shellsurvey.RequireSectionCavity(t, tmm, inradius, enough, tol); err != nil {
			return nil, err
		}
	}

	var wall momentinput.Profile
	var delta float64
	switch {
	case sides > 0:
		wall, delta, err = SideWall(budget, rp.Profile, rp.Ax, walks, axisAt, removedWalks,
			s, tmm, tDelta, tol, offset2d.AuditOffsetSectionBudget)
	case axisAt < 0:
		wall, delta, err = OffAxisWall(budget, rp.Profile, walks, s, tmm, tDelta, tol)
	default:
		wall, delta, err = AxisWall(budget, rp.Profile, rp.Ax, walks, axisAt,
			s, tmm, tDelta, tol, offset2d.AuditOffsetSectionBudget)
	}
	if err != nil {
		if errors.Is(err, context.Canceled) {
			return nil, context.Canceled
		}
		if errors.Is(err, context.DeadlineExceeded) {
			return nil, context.DeadlineExceeded
		}
		return nil, err
	}

	// The kept wall is the receiver's own outline, so the wall carries the receiver's error too.
	if rp.SectionDelta != 0 {
		delta = max(delta, carriers.SectionDelta)
	}
	if rp.ArcShift != 0 {
		delta = max(delta, proofbound.AbsSumUpper(carriers.SectionDelta, rp.ArcShift))
	}

	// The wall region is a NEW record: its own side gate, axis-contact audit and
	// snap allowances are proven here about the receiver's oriented axis. The
	// construction keeps it on the axis's non-negative side except where the
	// offset itself reaches across, which is the meridian's offset meeting its
	// own mirror image — a merge this offset does not build.
	work := freeform.NewFreeformWork()
	ax, err := rp.BlendAxis(ctx, wall, work)
	if err != nil {
		if errors.Is(err, decaderr.ErrDegenerate) {
			return nil, fmt.Errorf(`%w: the shell's offset meridian reaches the revolve axis, where it would meet its own mirror image; a trimmed-offset kernel is not available (modify-reach SX8): %v`, decaderr.ErrUnsupported, err)
		}
		return nil, err
	}
	if rp.OutlineDelta() != 0 {
		var onAxis []sectionrecord.Point2
		if axisAt >= 0 {
			w := walks[axisAt]
			onAxis = []sectionrecord.Point2{{U: w.StartU, V: w.StartV}, {U: w.EndU, V: w.EndV}}
		}
		holds, err := wallHolds(budget, wall, ax, onAxis, delta)
		if err != nil {
			return nil, err
		}
		if !holds {
			if rp.ArcShift != 0 {
				return nil, shiftRefusal
			}
			return nil, revolveplan.RequireExactSection(rp, "this evaluator's revolve shell")
		}
	}

	return revolveplan.Build(ctx, env, revolveplan.Payload{
		Profile:      wall,
		Frame:        rp.Frame,
		Ax:           ax,
		Phi0:         rp.Phi0,
		Phi1:         rp.Phi1,
		Full:         rp.Full,
		Den:          rp.Den,
		Xform:        rp.Xform,
		RadialProof:  ax.RadialProof,
		SectionDelta: delta,
		SectionWhole: delta > 0,
	}, work)
}

// sideFaceSegments adds the recorded meridian segments a removed
// generated side face sweeps — the j of its own side(0,j) roles — to segs. A
// face naming no such role is not a side face of this revolve.
func sideFaceSegments(b *topo.Body, f *topo.Face, segs map[int]struct{}) error {
	var roles []string
	for _, o := range f.Origins {
		if o.Producer == b.Origin.Producer {
			roles = append(roles, o.Role)
		}
	}
	named, ok := SideSegments(roles)
	if !ok {
		return fmt.Errorf(`%w: a removed face is neither an angular cap nor a generated side face of this revolve`, decaderr.ErrUnsupported)
	}
	for _, j := range named {
		segs[j] = struct{}{}
	}
	return nil
}
