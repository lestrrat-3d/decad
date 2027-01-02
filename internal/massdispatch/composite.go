package massdispatch

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/cavityrecord"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// compositeOf reads a record that is made of whole prisms and Revolves (agent-docs/multibody-dynamics-design.md §8.9). Each
// record's own admission proved that its holes lie apart in its solid and that its other parts only touch.
func compositeOf(payload topo.Payload) (massmoment.Composite, bool) {
	var c massmoment.Composite
	switch p := payload.(type) {
	case revolvebore.Payload:
		c.Revolves = []massmoment.RevolveRecord{p.Candidate.Revolve.MassRecord()}
		c.PrismHoles = []massmoment.PrismRecord{p.Candidate.Tool.MassRecord()}
		if bore, ok := p.Candidate.PocketBore(); ok { // the hole had emptied this part of the prism already
			c.Prisms = []massmoment.PrismRecord{bore.MassRecord()}
		}
		if p.Boss != nil {
			c.Prisms = []massmoment.PrismRecord{p.Boss.Tool.MassRecord()}
		}
	case revolveinset.Payload:
		if p.Host == nil {
			c.Prisms = []massmoment.PrismRecord{p.Prism.MassRecord()}
		} else { // Prism is the host's ring the parts were proven in; the body is the turned host itself
			c.Revolves = []massmoment.RevolveRecord{p.Host.Turned.MassRecord()}
		}
		for _, v := range p.Voids {
			c.RevolveHoles = append(c.RevolveHoles, v.Turned.MassRecord())
		}
		for _, v := range p.Bosses {
			c.Revolves = append(c.Revolves, v.Turned.MassRecord())
		}
	case revolveinset.Floored:
		c.Revolves = []massmoment.RevolveRecord{p.Host.MassRecord()}
		c.PrismHoles = []massmoment.PrismRecord{p.Bore.MassRecord()}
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
	case breprecord.Payload:
		return columnsOf(p)
	case apartrecord.Payload:
		return apartOf(p)
	case cavityrecord.Payload:
		a, b := p.Parts()
		switch outer := a.Record.(type) {
		case revolveplan.Payload:
			switch void := b.Record.(type) {
			case prismrecord.Payload:
				c.PrismHoles = []massmoment.PrismRecord{void.MassRecord()}
			case revolveplan.Payload:
				c.RevolveHoles = []massmoment.RevolveRecord{void.MassRecord()}
			default:
				return c, false
			}
			c.Revolves = []massmoment.RevolveRecord{outer.MassRecord()}
		case prismrecord.Payload:
			void, ok := b.Record.(revolveplan.Payload)
			if !ok {
				return c, false
			}
			c.Prisms = []massmoment.PrismRecord{outer.MassRecord()}
			c.RevolveHoles = []massmoment.RevolveRecord{void.MassRecord()}
		default:
			return c, false
		}
	default:
		return c, false
	}
	return c, true
}

// apartOf reads solids that a Union proved apart, so their moments add. It reads none of them where it cannot read one.
func apartOf(p apartrecord.Payload) (massmoment.Composite, bool) {
	var c massmoment.Composite
	for _, part := range p.Parts() {
		var one massmoment.Composite
		ok := recordGuard.admits(part.Record)
		switch r := part.Record.(type) {
		case prismrecord.Payload:
			one.Prisms = []massmoment.PrismRecord{r.MassRecord()}
		case revolveplan.Payload:
			one.Revolves = []massmoment.RevolveRecord{r.MassRecord()}
		default:
			if ok {
				one, ok = compositeOf(r)
			}
		}
		if !ok {
			return c, false
		}
		c.Prisms = append(c.Prisms, one.Prisms...)
		c.PrismHoles = append(c.PrismHoles, one.PrismHoles...)
		c.Revolves = append(c.Revolves, one.Revolves...)
		c.RevolveHoles = append(c.RevolveHoles, one.RevolveHoles...)
	}
	return c, true
}

// columnsOf reads a BRep whose walls all run along one direction. Over such a solid the integral of any function is the sum
// over its flat ends of the columns between a common level and each end, positive where the end looks along the direction
// and negative where it looks back (agent-docs/multibody-dynamics-design.md §8.9). A record with bands or shells, whose
// faces are not all in Faces, and one whose ends do not share one frame are not read.
func columnsOf(p breprecord.Payload) (massmoment.Composite, bool) {
	var c massmoment.Composite
	if len(p.LoopBands) != 0 || len(p.Junctions) != 0 || p.BossShell != nil || p.PocketShell != nil || p.InsetRim || p.BoxBevel != nil {
		return c, false
	}
	first := slices.IndexFunc(p.Faces, func(f breprecord.Face) bool { return f.Planar() && f.Sweep == (r3.Vec{}) })
	if first < 0 {
		return c, false
	}
	frame := p.Faces[first].Frame
	along := func(v r3.Vec) bool { return v == frame.N() || v == frame.N().Scale(-1) }
	base := p.Faces[first].Z0
	for _, f := range p.Faces {
		switch {
		case !f.Planar():
			if !along(f.Frame.N()) {
				return c, false
			}
		case f.Sweep != (r3.Vec{}):
			if !along(f.Sweep) {
				return c, false
			}
		case f.Frame != frame:
			return c, false
		default:
			base = min(base, f.Z0)
		}
	}
	// An end on the common level has no column. It is left out only where it stands there exactly.
	if slices.ContainsFunc(p.Faces, func(f breprecord.Face) bool {
		return f.Planar() && f.Sweep == (r3.Vec{}) && f.Z0 == base && f.Z0Delta != 0
	}) {
		base = math.Floor(base) - 1
	}
	for _, f := range p.Faces {
		if !f.Planar() || f.Sweep != (r3.Vec{}) || f.Z0 == base {
			continue
		}
		column := massmoment.PrismRecord{Profile: *f.Region, Frame: frame, Transform: p.Xform,
			Z0: base, Z1: f.Z0, SectionDelta: f.Delta, Z1Delta: f.Z0Delta}
		if f.Outward {
			c.Prisms = append(c.Prisms, column)
		} else {
			c.PrismHoles = append(c.PrismHoles, column)
		}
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
