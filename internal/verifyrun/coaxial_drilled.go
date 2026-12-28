package verifyrun

import (
	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// throughBoreRecord exposes the exact proof operands of a drilled pipe.
type throughBoreRecord interface {
	ThroughBorePrisms() (shaft, tool prismrecord.Payload, ok bool)
}

type drilledBoreSource interface {
	DrilledBoreSource(*topo.Body) *topo.Body
}

// drilledBorePair proves that a prism pin lies in the through tool recorded by
// a drilled pipe. The pipe lies within its outer shaft, and the tool covers
// that shaft's entire axial span in the pin's cylinder. A placement carries
// the shaft and bore records together, so their held lifts remain the proof.
func drilledBorePair(history boolchain.Source, a, b *topo.Body) bool {
	if a.PrivateShift != nil || b.PrivateShift != nil || len(a.OperationWarnings) != 0 || len(b.OperationWarnings) != 0 {
		return false
	}
	for _, pair := range [2][2]*topo.Body{{a, b}, {b, a}} {
		pin, prism := pair[1].Payload.(prismrecord.Payload)
		if !prism || pin.Rounded != nil || pin.InsetBlend ||
			pin.BlendKind != "" || len(pin.BlendSegs) != 0 || prismrecord.HasInset(pin) {
			continue
		}
		body := pair[0]
		if src, ok := history.(drilledBoreSource); ok {
			if record := src.DrilledBoreSource(body); record != nil {
				body = record
			}
		}
		pipe, drilled := body.ReadPayload().(throughBoreRecord)
		if !drilled || body.PrivateShift != nil || len(body.OperationWarnings) != 0 {
			continue
		}
		shaft, tool, ok := pipe.ThroughBorePrisms()
		if !ok {
			continue
		}
		circle, ok := wholeCircle(pin.Profile.Outer)
		if !ok {
			continue
		}
		cylinder, ok := prismCylinder(pin, circle)
		if ok && toolHolds(nil, &topo.Body{Payload: tool}, &topo.Body{Payload: shaft}, cylinder, 0) {
			return true
		}
	}
	return false
}
