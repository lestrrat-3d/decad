package revolveplan

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/sketch"
)

// exactOperandCarriers is the carrier record of a reduced meridian whose error is only the rounding of its cuts: every
// segment is a piece of an operand's own line or circle, so only a cut corner has an error
// (agent-docs/prism-boolean-design.md Part K §5.2). A line or circle both operands have, such as the axis, is one exact
// carrier here, because the reduction admits no other (CoincidentReading.ExactCarriers). The record's SectionDelta covers
// its own entries and may exceed the payload's, which keeps its own proof. Nil means that no record is known.
func exactOperandCarriers(chain []sketch.BoundaryEdge, rp Payload, scene prismcells.SceneDelta) (*prismrecord.CarrierRecord, error) {
	if rp.SectionDelta == 0 || !rp.SectionCutsOnly || scene.A != 0 || scene.B != 0 {
		return nil, nil //nolint:nilnil // no record is an ordinary answer
	}
	cr, ok, err := prismcells.ExactOperandsRecord(chain, rp.Profile, rp.SectionDelta)
	if err != nil || !ok {
		return nil, err
	}
	cr.SectionDelta = max(cr.SectionDelta, cr.HMax())
	if proofbound.IsNonFinite(cr.SectionDelta) {
		return nil, nil //nolint:nilnil // as above
	}
	return cr, nil
}

// CarrierRecord is the meridian's carrier record. A meridian without an error answers a record of zeros. A displaced one
// answers false unless its record is valid for this very profile and covers SectionDelta.
func (rp Payload) CarrierRecord(budget *proofbound.WorkBudget) (prismrecord.CarrierRecord, bool, error) {
	view := prismrecord.Payload{Profile: rp.Profile, SectionDelta: rp.SectionDelta, Carriers: rp.Carriers}
	if rp.SectionDelta != 0 && rp.Carriers != nil {
		if rp.Carriers.SectionDelta < rp.SectionDelta {
			return prismrecord.CarrierRecord{}, false, nil
		}
		view.SectionDelta = rp.Carriers.SectionDelta
	}
	return view.CarrierRecord(budget)
}

// OnAxisExactly reports that segs, the segments of one walk of loop li, are lines lying exactly on the axis, the axis
// itself held exactly and each line stated exactly by cr. The denoted pieces then lie on the same line as the recorded
// ones, so an error of a junction between two of them only moves a point along the axis, where no face or edge stands.
func (rp Payload) OnAxisExactly(cr prismrecord.CarrierRecord, li int, segs []int) bool {
	if rp.Ax.AUBound != 0 || rp.Ax.AVBound != 0 || rp.Ax.DUBound != 0 || rp.Ax.DVBound != 0 {
		return false
	}
	loop := rp.Profile.Outer
	if li > 0 {
		loop = rp.Profile.Holes[li-1]
	}
	for _, s := range segs {
		line, ok := loop.Segments[s].(sectionrecord.LineSeg)
		if !ok || cr.Segment[li][s] != 0 || !rp.ExactlyOnAxis(line.Start) || !rp.ExactlyOnAxis(line.End) {
			return false
		}
	}
	return len(segs) > 0
}

// ExactlyOnAxis reports that p lies on the axis's held line, read as exact numbers.
func (rp Payload) ExactlyOnAxis(p sectionrecord.Point2) bool {
	var held [6]*big.Rat
	for i, x := range [6]float64{p.U, p.V, rp.Ax.AU, rp.Ax.AV, rp.Ax.DU, rp.Ax.DV} {
		if held[i] = proof.FloatRat(x); held[i] == nil {
			return false
		}
	}
	du, dv := new(big.Rat).Sub(held[0], held[2]), new(big.Rat).Sub(held[1], held[3])
	return du.Mul(du, held[5]).Cmp(dv.Mul(dv, held[4])) == 0
}

// StraightAxisEntries is cr with no error at a junction inside one walk on the axis (OnAxisExactly), in the loops that
// rewrite says are rewritten. A rewrite emits such a walk as one segment, so the result's record names no such junction.
// A loop it keeps is copied with its entries, so its own are left alone.
func (rp Payload) StraightAxisEntries(cr prismrecord.CarrierRecord, loops []survey2d.CornerLoop,
	rewrite func(li int) bool) prismrecord.CarrierRecord {
	out := cr.Clone()
	for li, loop := range loops {
		if !rewrite(li) {
			continue
		}
		for _, w := range loop.Walks {
			if len(w.Segs) < 2 || !rp.OnAxisExactly(cr, li, w.Segs) {
				continue
			}
			for _, s := range w.Segs[:len(w.Segs)-1] {
				out.Junction[li][s] = 0
			}
		}
	}
	return out
}
