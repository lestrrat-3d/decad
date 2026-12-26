package boredshaft

import (
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// chargeMap widens the volume, areas and lengths of a body built from prisms for how far their frames and placement are
// from an exact isometry, as a moved prism's are (agent-docs/evaluator-design.md §5.1): the widest charge of any of the
// prisms' maps. The record denotes its solid under its held placement, so nothing is charged for how that was composed.
func chargeMap(body *topo.Body, prisms []prismrecord.Payload) error {
	var widest massmoment.MapCharge
	for _, pp := range prisms {
		l, err := massmoment.PrismRotation(pp.Frame, pp.Xform)
		if err != nil {
			return err
		}
		c, err := massmoment.MapChargeOf(l)
		if err != nil {
			return err
		}
		widest.Volume, widest.Stretch = max(widest.Volume, c.Volume), max(widest.Stretch, c.Stretch)
	}
	prismrecord.ChargeBodyMap(body, widest)
	return nil
}

// prisms are the shaft's prism and every tool's.
func (p Payload) prisms() []prismrecord.Payload {
	out := []prismrecord.Payload{p.Shaft}
	for _, tool := range p.Tools {
		out = append(out, tool.Prism)
	}
	return out
}
