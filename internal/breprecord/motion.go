package breprecord

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file charges a band whose outline is recorded within a known distance of
// the one it denotes (agent-docs/modify-design.md Part L §5.11, "Charges").
// LoopBand.Motion holds the proven bounds; it is zero on every other band.

// RadiusDelta bounds how far a fillet band's true radius is from its recorded
// one: the setback's own conversion, and what the band's Motion adds.
func (b LoopBand) RadiusDelta() float64 {
	if b.Motion.Radius == 0 {
		return b.Setback.DcDelta
	}
	return proofbound.AbsSumUpper(b.Setback.DcDelta, b.Motion.Radius)
}

// PatchAreaAllow bounds what the outline's displacement adds to one patch's
// area: the change of the walk's length times the band's cross-section length.
func (b LoopBand) PatchAreaAllow() float64 {
	if b.Motion.Shift == 0 {
		return 0
	}
	across := proofbound.AbsSumUpper(b.Setback.Dc, b.RadiusDelta(), b.Setback.AxialUpper())
	return proofbound.ProductUpper(proofbound.SectionDisplacementLength(b.Motion.Shift, 1), across)
}

// chargeMotion widens the band's readings by its Motion: each patch's area and
// normal, the length of each seam between two patches, and the band's share of
// the body's volume and first moments.
func (b LoopBand) chargeMotion(f Face, e brepgeom.Embed, patches []*topo.Face, contours [2][]topo.CoEdge, mass *bandMass) error {
	mo := b.Motion
	if mo.Shift == 0 {
		return nil
	}
	seen := map[*topo.Edge]struct{}{}
	for _, side := range contours {
		for _, co := range side {
			seen[co.Edge] = struct{}{}
		}
	}
	allow := b.PatchAreaAllow()
	for _, p := range patches {
		p.AreaBound = proofbound.AbsSumUpper(p.AreaBound, allow)
		p.NormalBound = proofbound.AbsSumUpper(p.NormalBound, mo.Turn)
		mass.area.Bound = proofbound.AbsSumUpper(mass.area.Bound, allow)
		for _, loop := range p.Loops {
			for _, co := range loop.CoEdges {
				if _, ok := seen[co.Edge]; ok {
					continue
				}
				seen[co.Edge] = struct{}{}
				co.Edge.LengthBound = proofbound.AbsSumUpper(co.Edge.LengthBound, mo.Seam)
			}
		}
	}
	coord := 0.0
	for _, seg := range b.Orig.Segments {
		w, err := boundarywalk.WalkOf(seg, nil)
		if err != nil {
			return err
		}
		coord = math.Max(coord, w.CoordUpper)
	}
	level := proofbound.AbsSumUpper(f.Z0, f.Z0Delta, b.Setback.AxialUpper())
	mass.vol3 = proofbound.IntervalWiden(mass.vol3, proofarith.FloatRat(proofbound.ProductUpper(3, mo.Volume)))
	across := proofarith.FloatRat(proofbound.ProductUpper(mo.Volume, proofbound.AbsSumUpper(coord, mo.Reach)))
	along := proofarith.FloatRat(proofbound.AbsSumUpper(proofbound.ProductUpper(mo.Volume, level),
		proofbound.ProductUpper(mo.Strip, f.Z0Delta)))
	for i, q := range [3]int{e.Axis[0], e.Axis[1], e.Axis[2]} {
		if i == 2 {
			mass.moments[q] = proofbound.IntervalWiden(mass.moments[q], along)
			continue
		}
		mass.moments[q] = proofbound.IntervalWiden(mass.moments[q], across)
	}
	return nil
}
