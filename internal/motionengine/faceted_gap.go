package motionengine

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boundaryaudit"
	"github.com/lestrrat-3d/decad/internal/clearance/pairkernel"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/pointquery"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// facetedGap measures disjoint held regions when both original faceted solids
// have exact held boundaries. Placement bounds transfer that gap to the true
// float-pose regions; recordGap subsequently charges the ideal pose deviation.
func (r *Run) facetedGap(i, k int, a, b *topo.Body) (pairkernel.Result, bool, error) {
	for _, source := range []*topo.Body{r.Movers[i].Body, r.Partner(i, k)} {
		p, ok, err := facetedrecord.Settled(r.Ctx, source)
		if err != nil {
			return pairkernel.Result{}, false, err
		}
		if !ok || p.MeshBound != 0 {
			return pairkernel.Result{}, false, nil
		}
	}
	pa, okA, err := facetedrecord.Settled(r.Ctx, a)
	if err != nil {
		return pairkernel.Result{}, false, err
	}
	pb, okB, err := facetedrecord.Settled(r.Ctx, b)
	if err != nil {
		return pairkernel.Result{}, false, err
	}
	if !okA || !okB {
		return pairkernel.Result{}, false, nil
	}
	ma := pointquery.NewPreparedMesh(pa.Verts, pa.Tris)
	mb := pointquery.NewPreparedMesh(pb.Verts, pb.Tris)
	reading, err := pointquery.MeshClearance(r.Ctx, ma, mb)
	if err != nil {
		if err := r.Ctx.Err(); err != nil {
			return pairkernel.Result{}, false, err
		}
		return pairkernel.Result{}, false, nil
	}
	value := new(big.Rat).SetFloat64(reading.Distance.Value.Base())
	bound := new(big.Rat).SetFloat64(reading.Distance.Bound.Base())
	if value == nil || bound == nil {
		return pairkernel.Result{}, false, nil
	}
	lo := math.Max(0, proofbound.RatFloatDown(new(big.Rat).Sub(value, bound)))
	hi := proofbound.RatFloatUp(new(big.Rat).Add(value, bound))
	lo, hi, exact := pairkernel.DeltaWiden(lo, hi, reading.Distance.Exactness == measurement.Exact, pa.MeshBound, pb.MeshBound)
	if lo <= 0 || math.IsInf(hi, 0) {
		return pairkernel.Result{}, false, nil
	}
	diam, err := pairkernel.PairGateDiameter(r.Ctx, a, b, r.Cache)
	if err != nil {
		return pairkernel.Result{}, false, err
	}
	return pairkernel.Result{Verdict: boundaryaudit.PairDisjoint, Lo: lo, Hi: hi, Exact: exact, Diam: diam}, true, nil
}
