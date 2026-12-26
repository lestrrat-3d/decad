package compositesweep

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/r3"
)

// AuditBox holds the bounded axis-aligned box of a closed span.
type AuditBox struct {
	Min, Max r3.Vec
	Bound    float64
}

// ExtentReader supplies a built span's analytic extent certificate.
type ExtentReader interface {
	AuditExtent(context.Context, r3.Vec, *freeform.FreeformWork) (float64, float64, float64, error)
}

// SectionReader supplies the bounded boxes of a built span's path-start and
// path-end sections, in that order.
type SectionReader interface {
	AuditSectionBoxes(context.Context, *freeform.FreeformWork) (AuditBox, AuditBox, error)
}

// AuditSpan holds the geometry needed to certify one closed sweep span.
//
// CoplanarSections reports that the span's two end sections lie in one
// plane, as an exact half turn's do: its far section then lies in the plane
// it shares with either neighbour. Sections reads those two sections' boxes;
// Audit consults it only for an adjacent pair whose spans both report
// CoplanarSections.
type AuditSpan struct {
	StartPlane       surfacegeom.Plane
	StartPlanar      bool
	EndPlanar        bool
	EndpointSupports bool
	CoplanarSections bool
	Box              AuditBox
	Extent           ExtentReader
	Sections         SectionReader
	// Slack is how far the built span may lie from the one its record denotes. The denoted spans of a rounded path meet
	// in one exact section; the built ones may miss it by their slacks.
	Slack float64
}

// Audit proves that adjacent spans occupy opposite sides of their shared
// section, that two adjacent spans with coplanar sections keep their far
// sections apart by a strict bounded-box gap, and that every non-neighbour
// pair has a strict bounded-box gap. The caller first proves matching rim
// topology at each shared section.
func Audit(ctx context.Context, spans []AuditSpan) error {
	return audit(ctx, spans, false)
}

// AuditClosed certifies a cyclic composite whose final section is already
// proven identical to its initial section by the caller.
func AuditClosed(ctx context.Context, spans []AuditSpan) error {
	return audit(ctx, spans, true)
}

func audit(ctx context.Context, spans []AuditSpan, closed bool) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	if len(spans) < 2 {
		return fmt.Errorf(`%w: a composite sweep audit requires at least two spans`, decaderr.ErrDegenerate)
	}
	pairs, ok := proofbound.WallChoose2(uint64(len(spans)))
	if !ok || pairs > proofbound.MaxFacetPairTestsPerCall {
		err := fmt.Errorf(`%w: the composite sweep audit exceeds its fixed pair budget`, decaderr.ErrUnsupported)
		if ok {
			return proofbound.WithWorkLimit(err, "sweep_span_pairs", pairs, proofbound.MaxFacetPairTestsPerCall)
		}
		return err
	}
	operation := proofbound.NewWorkBudget(ctx)
	geometry := freeform.NewFreeformWork()
	for i := range spans {
		for j := i + 1; j < len(spans); j++ {
			if err := operation.Step(); err != nil {
				return err
			}
			var err error
			if closed && i == 0 && j == len(spans)-1 {
				err = auditAdjacentPair(ctx, spans, j, i, geometry)
			} else if j == i+1 {
				err = auditAdjacentPair(ctx, spans, i, j, geometry)
			} else if !BoxesStrictlySeparated(spans[i].Box, spans[j].Box) && !separatedBetween(ctx, spans, i, j, geometry) {
				err = fmt.Errorf(`%w: sweep spans %d and %d have no strict bounded-box separation`,
					decaderr.ErrUnsupported, i, j)
			}
			if err != nil {
				return err
			}
		}
	}
	return operation.Err()
}

// auditAdjacentPair certifies the join from span before to span after. Two
// spans on opposite closed sides of their shared plane can meet only in that
// plane. A span whose sections are not coplanar meets the plane only in its
// shared section, so contact elsewhere needs both spans to carry their far
// section in the plane too. Their far sections must then have a strict
// bounded-box gap; touching or an undecided gap refuses.
func auditAdjacentPair(
	ctx context.Context, spans []AuditSpan, before, after int, geometry *freeform.FreeformWork,
) error {
	if err := auditAdjacentSpans(ctx, spans[before], spans[after], geometry); err != nil {
		return err
	}
	if !spans[before].CoplanarSections || !spans[after].CoplanarSections {
		return nil
	}
	if spans[before].Slack > 0 || spans[after].Slack > 0 {
		return fmt.Errorf(`%w: rounded sweep spans %d and %d both turn by about half`, decaderr.ErrUnsupported, before, after)
	}
	if spans[before].Sections == nil || spans[after].Sections == nil {
		return fmt.Errorf(`%w: sweep spans %d and %d have coplanar sections but no section boxes`,
			decaderr.ErrUnsupported, before, after)
	}
	far, _, err := spans[before].Sections.AuditSectionBoxes(ctx, geometry)
	if err != nil {
		return err
	}
	_, next, err := spans[after].Sections.AuditSectionBoxes(ctx, geometry)
	if err != nil {
		return err
	}
	if !BoxesStrictlySeparated(far, next) {
		return fmt.Errorf(`%w: sweep spans %d and %d both keep their far sections in their shared plane, `+
			`and those sections have no strict bounded-box separation`, decaderr.ErrUnsupported, before, after)
	}
	return nil
}

func auditAdjacentSpans(
	ctx context.Context, before, after AuditSpan, geometry *freeform.FreeformWork,
) error {
	if !before.EndPlanar || !after.StartPlanar {
		return fmt.Errorf(`%w: an adjacent sweep section is not planar`, decaderr.ErrUnsupported)
	}
	// The next span starts from the certified transported frame, while a
	// preceding arc's independently evaluated end cap may hold a rounded image
	// of that frame. The rim-pairing precondition proves both caps denote one
	// section. Use the next span's exact start plane as the separator.
	startNormal := after.StartPlane.Frame.N()
	direction := startNormal.Scale(-1)
	startOrigin := after.StartPlane.Frame.Origin()
	if !proofbound.FiniteVec(direction) || !proofbound.FiniteVec(startOrigin) {
		return fmt.Errorf(`%w: an adjacent sweep section has no finite separating plane`, decaderr.ErrUnsupported)
	}
	planeValue := startOrigin.Dot(direction)
	planeBound := proofbound.ExactIsometryDotRound(r3.Identity(), startOrigin, direction, false, planeValue)
	planeLo, planeHi := proofbound.BoundedEnds(proofbound.MeasuredScalar(planeValue, planeBound))
	_, beforeHi, beforeBound, err := before.Extent.AuditExtent(ctx, direction, geometry)
	if err != nil {
		return err
	}
	afterLo, _, afterBound, err := after.Extent.AuditExtent(ctx, direction, geometry)
	if err != nil {
		return err
	}
	beforeLower, beforeUpper := proofbound.BoundedEnds(proofbound.MeasuredScalar(beforeHi, beforeBound))
	afterLower, afterUpper := proofbound.BoundedEnds(proofbound.MeasuredScalar(afterLo, afterBound))
	// Between displaced spans the extents prove nothing about the denoted ones, so both need the certificate. It holds at
	// the exact section the denoted spans share, and the built spans may only disprove it beyond their slack.
	if slack := proofbound.AbsSumUpper(before.Slack, after.Slack); slack > 0 {
		if !before.EndpointSupports || !after.EndpointSupports {
			return fmt.Errorf(`%w: a rounded sweep span is not certified on one side of its shared section`, decaderr.ErrUnsupported)
		}
		slack = proofbound.ProductUpper(8, slack)
		planeLo, planeHi = math.Nextafter(planeLo-slack, math.Inf(-1)), math.Nextafter(planeHi+slack, math.Inf(1))
	}
	// An endpoint-support certificate lets the extent falsify support but not
	// establish it. Rim pairing proves the two caps denote one section.
	beforeSupported := beforeUpper <= planeLo ||
		(before.EndpointSupports && beforeLower <= planeHi)
	afterSupported := afterLower >= planeHi ||
		(after.EndpointSupports && afterUpper >= planeLo)
	if !beforeSupported || !afterSupported {
		return fmt.Errorf(
			`%w: adjacent sweep spans are not certified on opposite sides of their shared section `+
				`(before upper %g, plane [%g,%g], after lower %g)`,
			decaderr.ErrUnsupported, beforeUpper, planeLo, planeHi, afterLower,
		)
	}
	return nil
}

// separatedBetween reports whether the start plane of a span after i, up to j, keeps spans i and j apart: along the path
// there, span i ends before span j starts, by more than both boxes' bounds. It proves a gap that boxes along x, y and z
// miss.
func separatedBetween(ctx context.Context, spans []AuditSpan, i, j int, geometry *freeform.FreeformWork) bool {
	gap := proofbound.ProductUpper(2, proofbound.AbsSumUpper(spans[i].Box.Bound, spans[j].Box.Bound))
	for k := i + 1; k <= j; k++ {
		if !spans[k].StartPlanar || spans[i].Extent == nil || spans[j].Extent == nil {
			continue
		}
		// A start cap faces back along the path.
		direction := spans[k].StartPlane.Frame.N().Scale(-1)
		if !proofbound.FiniteVec(direction) {
			continue
		}
		_, before, beforeBound, err := spans[i].Extent.AuditExtent(ctx, direction, geometry)
		if err != nil {
			continue
		}
		after, _, afterBound, err := spans[j].Extent.AuditExtent(ctx, direction, geometry)
		if err != nil {
			continue
		}
		_, upper := proofbound.BoundedEnds(proofbound.MeasuredScalar(before, beforeBound))
		lower, _ := proofbound.BoundedEnds(proofbound.MeasuredScalar(after, afterBound))
		if gap < math.Nextafter(lower-upper, math.Inf(-1)) {
			return true
		}
	}
	return false
}

// BoxesStrictlySeparated requires a positive certified gap. Equality is
// rejected because non-neighbour sweep spans may not touch.
func BoxesStrictlySeparated(a, b AuditBox) bool {
	for _, axis := range [][4]float64{
		{a.Min.X, a.Max.X, b.Min.X, b.Max.X},
		{a.Min.Y, a.Max.Y, b.Min.Y, b.Max.Y},
		{a.Min.Z, a.Max.Z, b.Min.Z, b.Max.Z},
	} {
		aMin, _ := proofbound.BoundedEnds(proofbound.MeasuredScalar(axis[0], a.Bound))
		_, aMax := proofbound.BoundedEnds(proofbound.MeasuredScalar(axis[1], a.Bound))
		bMin, _ := proofbound.BoundedEnds(proofbound.MeasuredScalar(axis[2], b.Bound))
		_, bMax := proofbound.BoundedEnds(proofbound.MeasuredScalar(axis[3], b.Bound))
		if aMax < bMin || bMax < aMin {
			return true
		}
	}
	return false
}
