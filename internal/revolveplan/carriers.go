package revolveplan

import (
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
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
