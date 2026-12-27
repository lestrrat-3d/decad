package verifyrun

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// cutTurnedBorePair proves a circular prism stays inside the revolved Cut tool
// where it reaches the stock's axial levels. It compares the clipped pin
// rectangle against the full tool's meridian on their common axis.
func cutTurnedBorePair(ctx context.Context, history boolchain.Source, a, b *topo.Body) (bool, error) {
	source, recorded := history.(boolchain.RecordedSource)
	if !recorded || a.PrivateShift != nil || b.PrivateShift != nil || len(a.OperationWarnings) != 0 || len(b.OperationWarnings) != 0 {
		return false, nil
	}
	budget := proofbound.NewWorkBudget(ctx)
	for _, pair := range [2][2]*topo.Body{{a, b}, {b, a}} {
		if _, inset := pair[0].ReadPayload().(revolveinset.Payload); !inset {
			continue
		}
		pin, ok := pair[1].ReadPayload().(prismrecord.Payload)
		if !ok || len(pin.Profile.Holes) != 0 || pin.Rounded != nil || pin.InsetBlend || pin.BlendKind != "" ||
			len(pin.BlendSegs) != 0 || prismrecord.HasInset(pin) {
			continue
		}
		op, inputs, ok, err := boolchain.RecordedOperands(budget, source, pair[0])
		if err != nil {
			return false, err
		}
		if !ok || op != meshbool.OpCut {
			continue
		}
		if _, prismStock := inputs[0].ReadPayload().(prismrecord.Payload); !prismStock {
			continue
		}
		tool, ok := inputs[1].ReadPayload().(revolveplan.Payload)
		if !ok || !tool.Full || len(tool.Profile.Outer.Segments) != 5 || len(tool.Profile.Holes) != 0 ||
			tool.OriginRest != (r3.Vec{}) ||
			len(tool.BlendSegs) != 0 || tool.DraftCircleCaps || tool.DraftCircleShellRoles {
			continue
		}
		u, v, n := proof.DyVec(tool.Frame.U()), proof.DyVec(tool.Frame.V()), proof.DyVec(tool.Frame.N())
		if !proof.DvEqual(proof.DvCross(u, v), n) {
			continue
		}
		pinSections := prismMeridians(pin)
		toolSection, ok := revolveMeridian(tool)
		if len(pinSections) != 1 || !ok || toolSection.disc != nil {
			continue
		}
		pinSection := pinSections[0]
		lo, hi, ok := axialRange(nil, inputs[0], pin, 0)
		if !ok || hi.Cmp(pinSection.region[0][1]) <= 0 || lo.Cmp(pinSection.region[2][1]) >= 0 || lo.Cmp(hi) >= 0 {
			continue
		}
		for i, q := range pinSection.region {
			if q[1].Cmp(lo) < 0 {
				pinSection.region[i][1] = lo
			} else if q[1].Cmp(hi) > 0 {
				pinSection.region[i][1] = hi
			}
		}
		inner, outer, ok := sharedMeridians(pinSection, toolSection)
		if ok {
			return prismcells.SectionWithin(ctx, budget, []momentinput.Profile{inner}, []momentinput.Profile{outer})
		}
	}
	return false, nil
}
