package revolveproof

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
)

// CellSlack is one meridian cell's Ecell
// (agent-docs/tessellation-design.md §10.2), stated ONCE for the cell and multiplied
// by the angular count by the caller.
//
// One evaluation answers for every angular interval because the ideal samples
// at interval l are the EXACT rotation, about the axis by l·dφ, of those at
// interval 0. A rotation is an isometry, so the true patch and the held facets
// alike are congruent across intervals and their area densities are equal — the
// enclosures differ in width alone, and this reads interval 0's.
//
// A STRAIGHT generator's densities collapse to a difference that is linear in
// the meridian parameter, so its cell is decomposed in closed form
// (revolvemesh.RevolveCellAreaSlack, tess §15's T2 choice), or bounded over the
// flat trapezoid where that reads less (RevolveTrapezoidAreaSlack). A CIRCULAR generator's does
// not, so its cell takes certified interval subdivision instead
// (revolvemesh.RevolveArcCellSlack, tess §15's T3 choice). coord is the composed coordinate
// displacement, which the circular arms widen their meridian model by.
func CellSlack(frame revolvemesh.CellFrame, lo, hi revolvemesh.RevMeridian, coord float64) (float64, error) {
	areas := frame.TwiceAreas(lo, hi)
	if !areas[0].Finite() || !areas[1].Finite() {
		return 0, errRevolveCellSlack
	}
	if lo.Freeform != nil {
		if lo.OnAxis || hi.OnAxis || frame.Step.Hi <= 0 {
			return 0, errRevolveCellSlack
		}
		trueUpper := proofbound.ProductUpper(
			proofbound.ProductUpper(frame.Step.Hi, lo.Freeform.ArcUpper),
			lo.Freeform.RhoUpper)
		return proofbound.AbsSumUpper(trueUpper, proofbound.AbsSumUpper(areas[0].Hi, areas[1].Hi)), nil
	}
	if lo.Arc != nil {
		switch {
		case lo.OnAxis:
			return revolvemesh.RevolveArcFanSlack(*lo.Arc, true, frame.Step, areas[0], coord)
		case hi.OnAxis:
			return revolvemesh.RevolveArcFanSlack(*lo.Arc, false, frame.Step, areas[1], coord)
		default:
			return revolvemesh.RevolveArcCellSlack(*lo.Arc, frame.Step, areas, coord)
		}
	}

	dz, drho := hi.Z-lo.Z, hi.Rho-lo.Rho
	meridian := revolvemesh.RevIvNorm(revolvemesh.RevIv{Lo: dz, Hi: dz}, revolvemesh.RevIv{Lo: drho, Hi: drho})
	if !meridian.Finite() {
		return 0, errRevolveCellSlack
	}
	switch {
	case lo.OnAxis:
		return revolvemesh.RevolveFanAreaSlack(hi.Rho, meridian, frame.Step, areas[0]), nil
	case hi.OnAxis:
		return revolvemesh.RevolveFanAreaSlack(lo.Rho, meridian, frame.Step, areas[1]), nil
	default:
		// Either pairing proves the whole cell, so the smaller answer serves. The second reads the enclosures the
		// ideal corners were placed at.
		length := revolvemesh.RevIvNorm(
			revolvemesh.RevIvOf(proofbound.IntervalSub(hi.ZIv, lo.ZIv)),
			revolvemesh.RevIvOf(proofbound.IntervalSub(hi.RhoIv, lo.RhoIv)))
		return min(
			revolvemesh.RevolveCellAreaSlack(lo.Rho, hi.Rho, meridian, frame.Step, areas),
			revolvemesh.RevolveTrapezoidAreaSlack(revolvemesh.RevIvOf(lo.RhoIv), revolvemesh.RevIvOf(hi.RhoIv), length, frame.Step)), nil
	}
}

var errRevolveCellSlack = fmt.Errorf(`%w: a revolve cell states no enclosure of the area its held facets and the patch they stand for differ by`, decaderr.ErrUnsupported)
