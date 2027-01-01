package revolvetess

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
	"github.com/lestrrat-3d/decad/internal/revolvesampling"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/triangulation"
)

// axisUnitTol is how far the squared length of the axis direction may be from one for turnApart to apply. r3 admits
// frames and placements within the same tolerance.
const axisUnitTol = 1e-9

// turnGaps is what turnApart measures of one section, so that the proof can be read again at another displacement
// without a second measurement. The zero value proves nothing.
type turnGaps struct {
	within, across float64
	// sweep and capHeight are 0 for a full turn. A partial turn reads its recorded angle and its caps' least height.
	sweep, capHeight float64
}

// apart reports turnApart's answer for the section the gaps were measured on.
func (g turnGaps) apart(samples [][]revolvemesh.RevMeridian, nPhi int, delta float64) bool {
	if !(g.within > 0 && g.across > 0) {
		return false
	}
	if g.sweep != 0 {
		return revolvemesh.PartTurnApart(samples, nPhi, g.sweep, g.capHeight, g.within, g.across, delta)
	}
	return revolvemesh.TurnApart(samples, nPhi, g.within, g.across, delta)
}

// measureTurn reads the gaps of a section. It needs equal angular steps: a full turn recorded as one exact turn, or one
// with no recorded angle, whose steps are exact fractions of a turn, or a solid sweep of at most half a turn. Under a
// carried budget (proofbound.WithWork) a partial turn reads nothing: the pair search there keeps the whole budget.
func measureTurn(ctx context.Context, rp revolvePayload, samples [][]revolvemesh.RevMeridian, nPhi int) (turnGaps, error) {
	if !(math.Abs(rp.Ax.DU*rp.Ax.DU+rp.Ax.DV*rp.Ax.DV-1) <= axisUnitTol) {
		return turnGaps{}, nil
	}
	var sweep float64
	if rp.Full {
		recorded := rp.Den.Phi0.Valid() && rp.Den.Phi1.Valid()
		if recorded && !rp.Den.OneTurn() || !revolvemesh.TurnEligible(samples, nPhi) {
			return turnGaps{}, nil
		}
	} else {
		sweep = rp.Phi1 - rp.Phi0
		if rp.SurfaceResult || proofbound.CarriedWork(ctx) != nil || !revolvemesh.PartTurnEligible(samples, nPhi, sweep) {
			return turnGaps{}, nil
		}
	}
	pts, loops, _ := revolvesampling.SectionPoints(samples)
	// A loop with two or more axis edges sweeps several surfaces, whose gaps are read between its chains. A loop with
	// at most one is read whole, which the axis edge only makes smaller.
	chains := revolvemesh.TurnChains(samples)
	var within, across float64
	var err error
	if len(chains) == len(samples) {
		within, across, err = tessellation.SectionGaps(ctx, pts, loops)
	} else {
		lines := make([]tessellation.SectionChain, len(chains))
		for i, chain := range chains {
			idx := make([]int, len(chain.At))
			for k, at := range chain.At {
				idx[k] = loops[chain.Loop][at]
			}
			lines[i] = tessellation.SectionChain{Stations: idx, Open: chain.Open}
		}
		within, across, err = tessellation.ChainGaps(ctx, pts, lines)
	}
	if err != nil {
		return turnGaps{}, err
	}
	g := turnGaps{within: within, across: across, sweep: sweep}
	if sweep != 0 && within > 0 && across > 0 {
		// The caps are these triangles (revolvemesh.EmitCapTriangles).
		tris, err := triangulation.Triangulate(ctx, pts, loops)
		if err != nil {
			return turnGaps{}, ctx.Err()
		}
		g.capHeight = tessellation.LeastHeight(pts, tris)
	}
	return g, nil
}

// turnApart reports whether the section alone proves that no two facets of a turn meet outside the corners they
// share, at every displacement of the vertices by up to delta (revolvemesh.TurnApart). False proves nothing.
func turnApart(ctx context.Context, rp revolvePayload, samples [][]revolvemesh.RevMeridian, nPhi int,
	delta float64) (bool, error) {
	g, err := measureTurn(ctx, rp, samples, nPhi)
	return g.apart(samples, nPhi, delta), err
}
