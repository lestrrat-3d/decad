package booleaneval

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// settleBulges bounds the facets of operand k that its record's leaves leave unbounded, where the operand's surface bound
// is read later (occupancyleaf.BodyDeltas answers +Inf for every facet of such a body). readNearSurfaces has raised the
// facets' bounds in bm for the patches it read, so each such facet that no unread patch can reach takes its own bound
// there, in bulge and in delta. A facet with a bulge from the leaves keeps it, and a read that left a patch out or without a
// bound leaves every facet as it is.
func settleBulges(s operandSurfaces, k int, body *topo.Body, bm *meshbool.BoolMesh, delta, bulge []float64) {
	if body.Wide != nil || len(s.checks[k]) == 0 || s.refused || s.loose || s.whole {
		return
	}
	var lo, hi []r3.Vec
	for i, p := range s.left {
		if s.leftOf[i][0] != k {
			continue
		}
		// The largest coordinate's share covers the rounding of the sums.
		r := proofbound.AbsSumUpper(p.Radius,
			1e-12*max(math.Abs(p.A.X), math.Abs(p.A.Y), math.Abs(p.A.Z), math.Abs(p.B.X), math.Abs(p.B.Y), math.Abs(p.B.Z)))
		lo = append(lo, r3.Vec{X: min(p.A.X, p.B.X) - r, Y: min(p.A.Y, p.B.Y) - r, Z: min(p.A.Z, p.B.Z) - r})
		hi = append(hi, r3.Vec{X: max(p.A.X, p.B.X) + r, Y: max(p.A.Y, p.B.Y) + r, Z: max(p.A.Z, p.B.Z) + r})
	}
facets:
	for t, b := range bulge {
		if !math.IsInf(b, 1) {
			continue
		}
		box := bm.Boxes[t]
		for i := range lo {
			if box[0].X <= hi[i].X && lo[i].X <= box[1].X && box[0].Y <= hi[i].Y && lo[i].Y <= box[1].Y &&
				box[0].Z <= hi[i].Z && lo[i].Z <= box[1].Z {
				continue facets
			}
		}
		delta[t], bulge[t] = bm.FacetBound[t], bm.FacetBound[t]
	}
}
