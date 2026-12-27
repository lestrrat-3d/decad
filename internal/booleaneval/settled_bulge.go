package booleaneval

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// settleBulges bounds the facets of operand k that its record's leaves leave unbounded, where the operand's surface bound
// is read later (occupancyleaf.BodyDeltas answers +Inf for every facet of such a body). It reads every patch of the
// operand, also those the mesh step left unread because the other operand stays clear of them: a patch reaches its radius
// and its bound past its segment, and an unread one states no bound. Each such facet then takes, in bulge and in delta, the
// bound the mesh step's rule gives it (ApplyPatches) on a copy of bm, which the mesh step does not see. A facet with a
// bulge from the leaves keeps it. An operand with a patch without a bound, or one that does not place its patches, leaves
// every facet as it is.
func settleBulges(ctx context.Context, s operandSurfaces, k int, body *topo.Body, bm *meshbool.BoolMesh,
	delta, bulge []float64) error {
	checks := s.checks[k]
	if body.Wide != nil || len(checks) == 0 || topo.PartialSurface(checks) ||
		!slices.ContainsFunc(bulge, func(b float64) bool { return math.IsInf(b, 1) }) {
		return nil
	}
	fp, _ := body.Payload.(facetedrecord.Payload)
	if slices.ContainsFunc(checks, func(c *topo.HeldCheck) bool { return !slices.Contains(fp.HeldChecks, c) }) {
		return nil
	}
	patches, err := topo.SurfacePatches(ctx, checks)
	if err != nil {
		return ctx.Err()
	}
	all := *bm
	if err := all.ApplyPatches(ctx, movedPatches(patches, float64(k)*s.move)); err != nil {
		return err
	}
	for t, b := range bulge {
		if math.IsInf(b, 1) {
			delta[t], bulge[t] = all.FacetBound[t], all.FacetBound[t]
		}
	}
	return nil
}
