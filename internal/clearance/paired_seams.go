package clearance

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// pairedSeams lists the openings of a paired record's model. A carrier takes an arc's radius from its start, so an arc
// whose recorded end sits off that circle leaves the model open there by the difference of the two radii: along the rim
// of a planar face that reads the arc from its other end, and across the edge its wall shares with the next one. Each
// opening lies within that difference and the pair charge of the rim of a planar face or of the common sweep of a
// section endpoint. Ray casts must miss every such opening.
func pairedSeams(budget *proofbound.WorkBudget, bp breprecord.Payload, faces []*CFace, charge float64) ([]Seam, bool, error) {
	open := 0.0
	wallArcs := map[sectionrecord.ArcSeg]bool{}
	incident := map[sectionrecord.Point2]int{}
	var unevenEnds []sectionrecord.Point2
	read := func(segment sectionrecord.CurveSegment) error {
		if err := budget.Step(); err != nil {
			return err
		}
		arc, ok := segment.(sectionrecord.ArcSeg)
		if !ok {
			return nil
		}
		if gap := arcRadiusGap(arc); gap > 0 {
			open = math.Max(open, gap)
			unevenEnds = append(unevenEnds, arc.Start, arc.End)
		}
		return nil
	}
	for _, f := range bp.Faces {
		if err := budget.Step(); err != nil {
			return nil, false, err
		}
		if f.Planar() {
			for _, segment := range f.Region.Outer.Segments {
				if err := read(segment); err != nil {
					return nil, false, err
				}
			}
			for _, hole := range f.Region.Holes {
				if err := budget.Step(); err != nil {
					return nil, false, err
				}
				for _, segment := range hole.Segments {
					if err := read(segment); err != nil {
						return nil, false, err
					}
				}
			}
			continue
		}
		if err := read(f.Wall); err != nil {
			return nil, false, err
		}
		if arc, ok := f.Wall.(sectionrecord.ArcSeg); ok && !wallArcs[arc] {
			wallArcs[arc] = true
			incident[arc.Start]++
			if arc.End != arc.Start {
				incident[arc.End]++
			}
		}
	}
	if open == 0 {
		return nil, true, nil
	}
	joins := make(map[sectionrecord.Point2]bool)
	for _, end := range unevenEnds {
		if err := budget.Step(); err != nil {
			return nil, false, err
		}
		if incident[end] > 1 {
			joins[end] = true
		}
	}
	reach := proofbound.AbsSumUpper(open, charge)
	if proofbound.IsNonFinite(reach) {
		return nil, false, nil
	}
	var seams []Seam
	for _, f := range faces {
		if err := budget.Step(); err != nil {
			return nil, false, err
		}
		if f.Kind == CkPlane {
			seams = append(seams, Seam{Disc: f, Reach: reach})
		}
	}
	if len(joins) == 0 {
		return seams, true, nil
	}
	for _, f := range bp.Faces {
		if err := budget.Step(); err != nil {
			return nil, false, err
		}
		arc, ok := f.Wall.(sectionrecord.ArcSeg)
		if !ok {
			continue
		}
		pp := f.View(bp.Xform)
		for _, end := range [...]sectionrecord.Point2{arc.Start, arc.End} {
			if !joins[end] {
				continue
			}
			span, ok := wallSeam(prismCarrierFrame(pp), end, proofbound.AbsSumUpper(charge, proofbound.ProductUpper(pp.LiftFactor(), open)))
			if !ok {
				return nil, false, nil
			}
			seams = append(seams, span)
		}
	}
	return seams, true, nil
}

// wallSeam encloses a strip along a swept arc end. Lifting the pin traces a
// segment, so the larger exact endpoint lift error bounds the rounding of the
// entire segment. The posed pair charge and radial gap cover the moved rim.
func wallSeam(frame PrismCarrierFrame, pin sectionrecord.Point2, reach float64) (Seam, bool) {
	var span [2]r3.Vec
	round := 0.0
	for i, z := range [...]float64{frame.Z0, frame.Z1} {
		span[i] = frame.sample(pin.U, pin.V, z)
		if !proofbound.FiniteVec(span[i]) {
			return Seam{}, false
		}
		round = math.Max(round, proofbound.ExactFrameLiftRound(frame.Frame, frame.Transform, pin.U, pin.V, z, span[i]))
	}
	reach = proofbound.AbsSumUpper(reach, round)
	return Seam{pinSpan: &span, Reach: reach}, !proofbound.IsNonFinite(reach)
}

// arcRadiusGap bounds how far arc's recorded end lies from the circle through its start, zero where it lies on it.
func arcRadiusGap(arc sectionrecord.ArcSeg) float64 {
	squared := func(p sectionrecord.Point2) *big.Rat {
		u := new(big.Rat).Sub(new(big.Rat).SetFloat64(p.U), new(big.Rat).SetFloat64(arc.Center.U))
		v := new(big.Rat).Sub(new(big.Rat).SetFloat64(p.V), new(big.Rat).SetFloat64(arc.Center.V))
		return u.Add(u.Mul(u, u), v.Mul(v, v))
	}
	a, b := squared(arc.Start), squared(arc.End)
	switch a.Cmp(b) {
	case 0:
		return 0
	case -1:
		a, b = b, a
	}
	// √a − √b = (a − b)/(√a + √b) ≤ (a − b)/√a.
	diff := new(big.Rat).Sub(a, b)
	return proofbound.DivUpper(proofbound.RatFloatUp(diff), proofbound.RatSqrtDown(a))
}
