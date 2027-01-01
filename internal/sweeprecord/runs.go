package sweeprecord

import (
	"context"
	"errors"
	"math"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionaudit"
	"github.com/lestrrat-3d/r3"
)

// Runs lists the closed solids a solid sweep is joined from, in path order: the runs of a composite, or the one
// reduction of a single line, arc or full circle. It reads the record alone. A run reads as Revolve where Arc or Axial is
// set, and as Prism elsewhere. ok is false for a sheet. The caller must not change the runs.
func (sp Payload) Runs() (runs []SpanPayload, ok bool) {
	if sp.SurfaceResult {
		return nil, false
	}
	if len(sp.Spans) != 0 {
		return sp.Spans, true
	}
	return []SpanPayload{{
		Prism: sp.Prism, Revolve: sp.Revolve, Arc: sp.Arc, ReverseArcCaps: sp.ReverseArcCaps,
	}}, true
}

// Joint is one section two neighbouring runs share. Its two discs are no faces of the sweep.
type Joint struct {
	// Runs holds the indices of the run the path leaves and of the run it enters.
	Runs [2]int
	// Ends names the disc of each of the two runs: 0 is the one at Z0 or Phi0, 1 the one at Z1 or Phi1, with
	// ReverseArcCaps applied. For an axial run 0 is the disc the path enters and 1 the one it leaves: AxialCaps[0] and
	// AxialCaps[1].
	Ends [2]int
	// Gap bounds, in millimetres, how far a point of the section on the one disc lies from the same point on the other. It
	// is +Inf where no bound is proven, as beside an axial run.
	Gap float64
}

// Joints lists the joints between the runs of Runs in path order, that of a closed path last. It reads the record alone.
func (sp Payload) Joints(budget *proofbound.WorkBudget) ([]Joint, error) {
	runs, ok := sp.Runs()
	if !ok || len(runs) < 2 {
		return nil, nil
	}
	count := len(runs) - 1
	if sp.ClosedComposite {
		count++
	}
	box, read, err := sectionBox(budget, runs[0].profile())
	if err != nil {
		return nil, err
	}
	joints := make([]Joint, count)
	for i := range joints {
		next := (i + 1) % len(runs)
		joint := Joint{Runs: [2]int{i, next}, Ends: [2]int{1, 0}, Gap: math.Inf(1)}
		if runs[i].Arc && runs[i].ReverseArcCaps {
			joint.Ends[0] = 0
		}
		if runs[next].Arc && runs[next].ReverseArcCaps {
			joint.Ends[1] = 1
		}
		if read && momentinput.RecordsEqual(runs[0].profile(), runs[i].profile()) &&
			momentinput.RecordsEqual(runs[0].profile(), runs[next].profile()) {
			joint.Gap = discGap(box, runs[i], joint.Ends[0], runs[next], joint.Ends[1])
		}
		joints[i] = joint
	}
	return joints, nil
}

// profile is the section record the run carries along the path.
func (span SpanPayload) profile() momentinput.Profile {
	if span.Arc {
		return span.Revolve.Profile
	}
	return span.Prism.Profile
}

// sectionBox holds the section's least and greatest u and v.
func sectionBox(budget *proofbound.WorkBudget, profile momentinput.Profile) ([2][2]float64, bool, error) {
	box := [2][2]float64{{math.Inf(1), math.Inf(-1)}, {math.Inf(1), math.Inf(-1)}}
	loops, err := boundarywalk.SurveyLoops(budget, boundarywalk.Profile(profile))
	if errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) {
		return box, false, err
	}
	if err != nil {
		return box, false, nil //nolint:nilerr // a section without walks has no box
	}
	for _, loop := range loops {
		for _, w := range loop {
			if err := budget.Step(); err != nil {
				return box, false, err
			}
			minU, minV, maxU, maxV, ok := sectionaudit.WalkGapBox(w.SegmentWalk)
			if !ok {
				return box, false, nil
			}
			box[0] = [2]float64{math.Min(box[0][0], minU), math.Max(box[0][1], maxU)}
			box[1] = [2]float64{math.Min(box[1][0], minV), math.Max(box[1][1], maxV)}
		}
	}
	return box, true, nil
}

// discGap is Joint.Gap. Each run carries the section to its disc by an affine map, so the length of the difference is
// convex over the section's box and largest at one of its corners.
func discGap(box [2][2]float64, a SpanPayload, endA int, b SpanPayload, endB int) float64 {
	from, okA := a.disc(endA)
	to, okB := b.disc(endB)
	if !okA || !okB {
		return math.Inf(1)
	}
	gap := 0.0
	for _, u := range box[0] {
		for _, v := range box[1] {
			p, pErr := from(u, v)
			q, qErr := to(u, v)
			squared, ok := proof.DySquaredDistance3(p.X, p.Y, p.Z, q.X, q.Y, q.Z)
			if !ok || math.IsNaN(pErr) || math.IsNaN(qErr) {
				return math.Inf(1)
			}
			gap = math.Max(gap, proofbound.AbsSumUpper(proof.DySqrtUp(squared), pErr, qErr))
		}
	}
	return gap
}

// disc carries section points to the run's disc 0 or 1, each with the bound of that computation.
func (span SpanPayload) disc(end int) (func(u, v float64) (r3.Vec, float64), bool) {
	if span.Axial {
		return nil, false
	}
	if !span.Arc {
		pp := span.Prism
		z, zErr := pp.Z0, pp.Z0Delta
		if end == 1 {
			z, zErr = pp.Z1, pp.Z1Delta
		}
		factor := pp.LiftFactor()
		return func(u, v float64) (r3.Vec, float64) {
			return pp.Point(u, v, z), pp.PointBoundWith(factor, proofbound.MeasuredScalar(u, 0),
				proofbound.MeasuredScalar(v, 0), proofbound.MeasuredScalar(z, zErr))
		}, pp.SectionDelta == 0
	}
	rp := span.Revolve
	phi, den := rp.Phi0, rp.Den.Phi0
	if end == 1 {
		phi, den = rp.Phi1, rp.Den.Phi1
	}
	if !den.Valid() || rp.Full || rp.OutlineDelta() != 0 {
		return nil, false
	}
	sin, cos, ok := den.SinCosFor(phi)
	lift, basis := rp.Lift(), rp.Lift().Basis()
	return func(u, v float64) (r3.Vec, float64) {
		z, rho := rp.Ax.ToAxis(u, v)
		held := lift.Point(basis, rp.Xform, z, rho, phi)
		return held, lift.SweptPointGap(rp.AxisBound(), rp.Xform, u, v, proofbound.WalkEndBound{}, sin, cos, held)
	}, ok
}
