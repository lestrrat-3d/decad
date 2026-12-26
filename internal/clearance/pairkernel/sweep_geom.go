package pairkernel

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/clearance"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveclearance"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
)

// addSweep adds the walls of every run of a solid sweep and the discs of its open ends. The two discs at a joint are inside
// the sweep and are left out. delta is the largest run's own bound plus the largest joint gap: between two neighbours'
// rims the boundary lies within that gap of both rims. A path that is tangent only to rounding adds how far each run lies
// from the one the caller's numbers state (sweeprecord.OffPath).
func (g *bodyGeom) addSweep(budget *proofbound.WorkBudget, sp sweeprecord.Payload) (bool, error) {
	runs, ok := sp.Runs()
	if !ok {
		return false, nil
	}
	joints, err := sp.Joints(budget)
	if err != nil {
		return false, err
	}
	gap := 0.0
	inner := make([][2]bool, len(runs))
	for _, j := range joints {
		if math.IsInf(j.Gap, 1) {
			return false, nil
		}
		gap = math.Max(gap, j.Gap)
		inner[j.Runs[0]][j.Ends[0]] = true
		inner[j.Runs[1]][j.Ends[1]] = true
	}
	for i, run := range runs {
		faces, delta, ok, err := g.runCarriers(budget, run)
		if err != nil || !ok {
			return false, err
		}
		g.delta = math.Max(g.delta, delta)
		if run.Arc && run.Revolve.Full {
			g.faces = append(g.faces, faces...)
			continue
		}
		// Both builders list the discs last, the one at Z0 or Phi0 first.
		walls := len(faces) - 2
		g.faces = append(g.faces, faces[:walls]...)
		for end, disc := range faces[walls:] {
			if inner[i][end] {
				g.seams = append(g.seams, clearance.Seam{Disc: disc})
			} else {
				g.faces = append(g.faces, disc)
			}
		}
	}
	g.delta = proofbound.AbsSumUpper(g.delta, gap)
	if off := sp.PlacedOff().Distance; off != 0 {
		g.delta = proofbound.AbsSumUpper(g.delta, off)
	}
	g.carrierDelta = g.delta
	// The strip runs between two rims that are each within their run's bound of the true one.
	for i := range g.seams {
		g.seams[i].Reach = proofbound.AbsSumUpper(g.delta, g.delta)
	}
	return true, nil
}

// runCarriers is one closed run's faces with their bound. A run that a coaxial cut rebuilt has none.
func (g *bodyGeom) runCarriers(budget *proofbound.WorkBudget, run sweeprecord.SpanPayload) ([]*clearance.CFace, float64, bool, error) {
	if run.Axial {
		return nil, 0, false, nil
	}
	if !run.Arc {
		if run.Prism.SurfaceResult {
			return nil, 0, false, nil
		}
		built, ok, err := clearance.BuildPrismBodyCarriers(budget, run.Prism, nil)
		return built.Faces, built.Delta, ok, err
	}
	if run.Revolve.SurfaceResult {
		return nil, 0, false, nil
	}
	built, ok, err := revolveclearance.BuildRevolveClearanceCarriers(budget, run.Revolve)
	if err != nil || !ok {
		return nil, 0, false, err
	}
	g.verts = append(g.verts, built.Vertices...)
	return built.Faces, built.Delta, true, nil
}
