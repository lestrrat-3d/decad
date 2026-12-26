package massdispatch

import (
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// compositeOf reads a record that is made of whole prisms and Revolves (agent-docs/multibody-dynamics-design.md §8.9). Each
// record's own admission proved that its holes lie apart in its solid and that its other parts only touch.
func compositeOf(payload topo.Payload) (massmoment.Composite, bool) {
	var c massmoment.Composite
	switch p := payload.(type) {
	case revolvebore.Payload:
		c.Revolves = []massmoment.RevolveRecord{p.Candidate.Revolve.MassRecord()}
		c.PrismHoles = []massmoment.PrismRecord{p.Candidate.Tool.MassRecord()}
	case revolveinset.Payload:
		c.Prisms = []massmoment.PrismRecord{p.Prism.MassRecord()}
		for _, v := range p.Voids {
			c.RevolveHoles = append(c.RevolveHoles, v.Turned.MassRecord())
		}
		for _, v := range p.Bosses {
			c.Revolves = append(c.Revolves, v.Turned.MassRecord())
		}
	case revolveinset.Bored:
		c.Revolves = []massmoment.RevolveRecord{p.Turned.MassRecord()}
		c.PrismHoles = massRecords(p.Posts)
	case stackedrecord.Payload:
		for _, slab := range p.Slabs {
			for _, region := range slab.Regions {
				c.Prisms = append(c.Prisms, massmoment.PrismRecord{Profile: region, Frame: p.Frame, Transform: p.Xform,
					Z0: slab.Z0, Z1: slab.Z1, SectionDelta: p.SectionDelta, Z0Delta: slab.Z0Delta, Z1Delta: slab.Z1Delta})
			}
		}
	default:
		return c, false
	}
	return c, true
}

func massRecords(prisms []prismrecord.Payload) []massmoment.PrismRecord {
	out := make([]massmoment.PrismRecord, len(prisms))
	for i, p := range prisms {
		out[i] = p.MassRecord()
	}
	return out
}
