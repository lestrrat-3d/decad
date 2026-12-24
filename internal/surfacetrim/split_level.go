package surfacetrim

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/patchchain"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// splitLevel is Split's arm for a solid prism cut by a PatchProfile sheet
// that lies across its sweep (agent-docs/surface-intersection-design.md §3.5).
// Each piece is the target's own section over part of its own sweep interval,
// so no section coordinate is computed. handled is false for any other pair.
// The piece at the target's lower level comes first.
func splitLevel(ctx context.Context, budget *proofbound.WorkBudget, env topo.Env,
	target, tool *topo.Body) ([]*topo.Body, bool, error) {
	pp, ok := target.Payload.(prismrecord.Payload)
	if !ok || target.Kind != topo.BodySolid || !target.Solid {
		return nil, false, nil
	}
	sheet, ok := tool.Payload.(patchchain.Payload)
	if !ok {
		return nil, false, nil
	}
	if err := pp.RequireExactSection("splits"); err != nil {
		return nil, true, err
	}
	axis := prismplacement.SharedAxisOf(pp.PlacementOperand(), sheet.Prism().PlacementOperand())
	if !axis.OK {
		return nil, true, fmt.Errorf(
			`%w: Split across a sweep needs a sheet whose sketch plane is the target's own, moved exactly along the sweep`,
			decaderr.ErrUnsupported)
	}
	if err := requireLevelInside(pp, axis.Shift); err != nil {
		return nil, true, err
	}
	covers, err := prismcells.SheetCovers(ctx, budget, prismcells.SurfaceOperandOf(sheet.Prism()), prismcells.SurfaceOperandOf(pp))
	if err != nil {
		return nil, true, err
	}
	if !covers {
		return nil, true, fmt.Errorf(`%w: Split across a sweep needs a sheet with no hole that reaches past the target's outline on every side`,
			decaderr.ErrUnsupported)
	}
	z, _ := axis.Shift.Float64()
	delta := proof.RationalFloatError(axis.Shift, z)
	denoted := prismplacement.DenoteLevel(axis.Shift, z, delta)
	lower := prismrecord.Payload{
		Profile: pp.Profile, Frame: pp.Frame, Xform: pp.Xform,
		Z0: pp.Z0, Z0Delta: pp.Z0Delta, Z0Denoted: pp.Z0Denoted,
		Z1: pp.Z1, Z1Delta: pp.Z1Delta, Z1Denoted: pp.Z1Denoted,
		InsetBlend: pp.InsetBlend,
		Rounded:    pp.Rounded,
	}
	upper := lower
	lower.Z1, lower.Z1Delta, lower.Z1Denoted = z, delta, denoted
	upper.Z0, upper.Z0Delta, upper.Z0Denoted = z, delta, denoted
	bodies := make([]*topo.Body, 2)
	for i, piece := range [2]prismrecord.Payload{lower, upper} {
		if err := budget.Step(); err != nil {
			return nil, true, err
		}
		bodies[i], err = prismrecord.Build(ctx, topo.Env{Doc: env.Doc, Ref: env.Ref + provenance.Producer(i), Alloc: env.Alloc},
			piece, freeform.NewFreeformWork())
		if err != nil {
			return nil, true, err
		}
	}
	if err := ctx.Err(); err != nil {
		return nil, true, err
	}
	return bodies, true, nil
}

// requireLevelInside refuses a cut level that is not proven strictly between
// the target's two levels, each read over everything its record allows.
func requireLevelInside(pp prismrecord.Payload, level *big.Rat) error {
	none := new(big.Rat)
	z0, ok0 := prismplacement.LevelRangeOf(pp.Z0, pp.Z0Delta, pp.Z0Denoted, none)
	z1, ok1 := prismplacement.LevelRangeOf(pp.Z1, pp.Z1Delta, pp.Z1Denoted, none)
	if !ok0 || !ok1 {
		return fmt.Errorf(`%w: the split target's levels are not finite`, decaderr.ErrUnsupported)
	}
	if level.Cmp(z0.Lo) <= 0 || level.Cmp(z1.Hi) >= 0 {
		return fmt.Errorf(`%w: the tool separates no part of the target`, decaderr.ErrDegenerate)
	}
	if level.Cmp(z0.Hi) <= 0 || level.Cmp(z1.Lo) >= 0 {
		return fmt.Errorf(`%w: the split sheet lies within the rounding of one of the target's levels`, decaderr.ErrUnsupported)
	}
	return nil
}
