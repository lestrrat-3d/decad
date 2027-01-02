package revolvetess

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
	"github.com/lestrrat-3d/decad/internal/revolveproof"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// errorSlices is the number of cells locate makes along one straight wall
// of constant radius, where the volume is spread evenly along the axis.
const errorSlices = 8

// errorCell is one meridian chord's share of a revolve mesh's volume error:
// swept is what chording one angular interval of it costs.
type errorCell struct {
	loop   int
	lo, hi revolvemesh.RevMeridian
	swept  float64
}

// locate states where the volume error of m lies
// (agent-docs/tessellation-design.md §2.1). Turning about the axis by one
// angular step maps the ideal mesh and the body onto themselves, so each chord's
// meridian sliver and angular error lie in equal shares in its angular
// intervals. A share lies within the two sagittas of the held quad, whose
// corners sit within the coordinate stages of the ideal ones. The other stages'
// error may lie anywhere. area bounds the mesh's area over both coordinate
// stages, and freeform is the free-form meridian's term of the volume error.
// Each chord charges budget one step.
func locate(budget *proofbound.WorkBudget, m *topo.Mesh, p *revolvePlan, chords []errorCell, area, freeform, deltaC, deltaR float64) error {
	coord, rest := proofbound.AbsSumUpper(deltaC, deltaR), unlocated(p, area, freeform, deltaC, deltaR)
	cells, err := errorCells(budget, m.Vertices, p, chords, coord)
	if err != nil {
		return err
	}
	m.Located = topo.NewLocatedError(m.Vertices, m.Triangles, m.VolSymDiff, cells, rest)
	return nil
}

// errorCells are locate's cells for the mesh vertices verts.
func errorCells(budget *proofbound.WorkBudget, verts []r3.Vec, p *revolvePlan, chords []errorCell, coord float64) ([]topo.ErrorCell, error) {
	sweep := revolveproof.SweepUpper(p.Sweep, p.rp.Full)
	// A straight wall of one radius takes errorSlices cells per angular step. Sizing the list for that up front
	// keeps it from being copied while it grows.
	slicesOf := func(c errorCell) int {
		if !p.resolved[c.loop].Walks[c.lo.Walk].IsCircular() && c.lo.Freeform == nil &&
			c.lo.RhoIv.Lo.Cmp(c.hi.RhoIv.Lo) == 0 && c.lo.RhoIv.Hi.Cmp(c.hi.RhoIv.Hi) == 0 {
			return errorSlices
		}
		return 1
	}
	total := 0
	for _, c := range chords {
		total += p.Angular * slicesOf(c)
	}
	cells := make([]topo.ErrorCell, 0, total)
	for _, c := range chords {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		w := p.resolved[c.loop].Walks[c.lo.Walk]
		count := p.Meridian[c.loop][c.lo.Walk]
		rho := proofbound.AbsSumUpper(math.Max(c.lo.Rho, c.hi.Rho), c.lo.Sag, coord)
		volume := c.swept
		if w.IsCircular() {
			segment := proofbound.DivUpper(tessellation.WalkSegmentArea(w.SegmentWalk, count), float64(count))
			volume = proofbound.AbsSumUpper(volume, proofbound.ProductUpper(proofbound.ProductUpper(segment, rho), proofbound.DivUpper(sweep, float64(p.Angular))))
		}
		if volume == 0 {
			continue
		}
		slices := slicesOf(c)
		by := proofbound.AbsSumUpper(c.lo.Sag, tessellation.ChordSagitta(rho, p.Sweep, p.Angular), coord)
		for l := range p.Angular {
			var err error
			cells, err = topo.AppendSliver(budget, cells, verts[c.lo.At(l)], verts[c.lo.At(l+1)],
				verts[c.hi.At(l)], verts[c.hi.At(l+1)], by, volume, slices)
			if err != nil {
				return nil, err
			}
		}
	}
	return topo.MergeCells(budget, cells)
}

// unlocated is the volume error that may lie anywhere.
func unlocated(p *revolvePlan, area, freeform, deltaC, deltaR float64) float64 {
	return proofbound.AbsSumUpper(freeform,
		proofbound.SweptVolumeAllow(deltaC, area), proofbound.SweptVolumeAllow(deltaR, area),
		revolveaxis.SectionVolumeAllow(p.rp.ReadingDelta(), p.Sweep, p.rp.Sweep().Bound, p.section))
}
