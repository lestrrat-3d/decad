package revolvetess

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/revolvemesh"
	"github.com/lestrrat-3d/decad/internal/revolvesampling"
	"github.com/lestrrat-3d/decad/internal/tessellation"
)

// axisUnitTol is how far the squared length of the axis direction may be from one for turnApart to apply. r3 admits
// frames and placements within the same tolerance.
const axisUnitTol = 1e-9

// turnApart reports whether the section alone proves that no two facets of a full turn meet outside the corners they
// share, at every displacement of the vertices by up to delta (revolvemesh.TurnApart). It needs equal angular steps: a
// sweep recorded as one exact turn, or one with no recorded angle, whose steps are exact fractions of a turn. False
// proves nothing.
func turnApart(ctx context.Context, rp revolvePayload, samples [][]revolvemesh.RevMeridian, nPhi int,
	delta float64) (bool, error) {
	recorded := rp.Den.Phi0.Valid() && rp.Den.Phi1.Valid()
	if !rp.Full || recorded && !rp.Den.OneTurn() ||
		!(math.Abs(rp.Ax.DU*rp.Ax.DU+rp.Ax.DV*rp.Ax.DV-1) <= axisUnitTol) ||
		!revolvemesh.TurnEligible(samples, nPhi) {
		return false, nil
	}
	pts, loops, _ := revolvesampling.SectionPoints(samples)
	within, across, err := tessellation.SectionGaps(ctx, pts, loops)
	if err != nil || !(within > 0 && across > 0) {
		return false, err
	}
	return revolvemesh.TurnApart(samples, nPhi, within, across, delta), nil
}
