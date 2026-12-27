package sectionhistory

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionclip"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// extent reads a part's two ends along a direction, with their bound.
type extent func(ctx context.Context, along r3.Vec, work *freeform.FreeformWork) (lo, hi, bound float64, err error)

func prismExtent(pp prismrecord.Payload) extent {
	return func(ctx context.Context, along r3.Vec, work *freeform.FreeformWork) (float64, float64, float64, error) {
		return pp.ExtentBoundedAlong(ctx, along, work, nil)
	}
}

// misses proves that a part lies strictly on one side of the plane, its bound included. An extent that is refused proves
// nothing.
func misses(ctx context.Context, part extent, plane r3.Frame) bool {
	lo, hi, bound, err := part(ctx, plane.N(), freeform.NewFreeformWork())
	if err != nil {
		return false
	}
	least, _ := proofbound.BoundedEnds(proofbound.MeasuredScalar(lo, bound))
	_, most := proofbound.BoundedEnds(proofbound.MeasuredScalar(hi, bound))
	level := proof.DvDot(proof.DyVec(plane.Origin()), proof.DyVec(plane.N())).Rat()
	return level.Cmp(proof.FloatRat(least)) < 0 || level.Cmp(proof.FloatRat(most)) > 0
}

// pathSection is the section of a composite sweep of one whole circle whose every run the plane either misses or, for a
// straight run, cuts square between its ends. ok is false for any other plane.
func pathSection(ctx context.Context, budget *proofbound.WorkBudget, p sweeprecord.Payload, plane r3.Frame) (
	[]momentinput.Profile, bool, error,
) {
	// A sweep built beside its stated path (BuildRounded's Off) states no exact section.
	if len(p.Spans) == 0 || p.SurfaceResult || p.Off != (sweeprecord.OffPath{}) {
		return nil, false, nil
	}
	var records []momentinput.Profile
	for _, span := range p.Spans {
		if err := budget.Step(); err != nil {
			return nil, false, err
		}
		if span.Axial {
			return nil, false, nil
		}
		run := prismExtent(span.Prism)
		if span.Arc {
			run = span.Revolve.ExtentBoundedAlong
		}
		if misses(ctx, run, plane) {
			continue
		}
		if err := ctx.Err(); err != nil {
			return nil, false, err
		}
		if span.Arc || !exactPrism(span.Prism) {
			return nil, false, nil
		}
		record, ok := sectionclip.SquareCircleSectionRecord(span.Prism, plane)
		if !ok {
			return nil, false, nil
		}
		records = append(records, record)
	}
	return records, true, nil
}

// exactPrism reports that a prism's record states its shape without a bound.
func exactPrism(pp prismrecord.Payload) bool {
	return pp.SectionDelta == 0 && pp.Z0Delta == 0 && pp.Z1Delta == 0 && !prismrecord.HasInset(topo.Payload(pp))
}
