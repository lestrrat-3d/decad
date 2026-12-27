package prismboolean

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/draftrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// TryDraftThroughCut reads a Cut of a tapered body by a prism that runs along
// the sweep through both caps as the same draft record with one more hole,
// whose walls the draft keeps vertical. The source must pass the existing
// draft band volume admission. Sketch proves the tool is a clean new hole
// in both cap sections. The sections nest because every tilted wall moves
// the same way, so the tool meets no wall. If the cut is admitted, the caller
// builds the record and runs its own far-section audit.
func TryDraftThroughCut(ctx context.Context, a, b topo.Payload) (draftrecord.Payload, bool, error) {
	dp, draft := a.(draftrecord.Payload)
	tool, prism := b.(prismrecord.Payload)
	if !draft || !prism || dp.HasInset() || dp.Rounded != nil || len(tool.Profile.Holes) != 0 {
		return draftrecord.Payload{}, false, nil
	}
	refusal, err := capblend.OccupiedVolumeAdmission(proofbound.NewWorkBudget(ctx), dp.Band())
	if err != nil || refusal != nil {
		// The ordinary Boolean supplies the diagnostic for a band refusal.
		return draftrecord.Payload{}, false, err
	}
	near := prismrecord.Payload{Profile: dp.Profile, Frame: dp.Frame, Z0: dp.Z0, Z1: dp.Z1,
		Z0Delta: dp.Z0Delta, Z1Delta: dp.Z1Delta, Xform: dp.Xform}
	budget := proofbound.NewWorkBudget(ctx)
	cut, ok := newDraftHole(ctx, budget, near, tool)
	if !ok {
		return draftrecord.Payload{}, false, ctx.Err()
	}
	far := near
	far.Profile = dp.Far
	if _, ok := newDraftHole(ctx, budget, far, tool); !ok {
		return draftrecord.Payload{}, false, ctx.Err()
	}
	li := len(cut.Holes)
	kept := make(map[offset2d.DraftWall]struct{}, len(dp.Kept)+len(cut.Holes[li-1].Segments))
	for wall := range dp.Kept {
		kept[wall] = struct{}{}
	}
	for i := range cut.Holes[li-1].Segments {
		kept[offset2d.DraftWall{Loop: li, Seg: i}] = struct{}{}
	}
	dp.Profile, dp.Kept = cut, kept
	return dp, true, nil
}

// newDraftHole returns target's section with tool as one more hole, when the exact
// prism Cut leaves every loop the target records as it was and adds one last.
func newDraftHole(ctx context.Context, budget *proofbound.WorkBudget, target, tool prismrecord.Payload) (momentinput.Profile, bool) {
	result, ok, err := Try(ctx, meshbool.OpCut, target, tool)
	if err != nil || !ok || result.SectionDelta != 0 {
		return momentinput.Profile{}, false // the draft has no field for a displaced tool wall
	}
	got, want := result.Profile, target.Profile
	if len(got.Holes) != len(want.Holes)+1 {
		return momentinput.Profile{}, false
	}
	if same, err := momentinput.ExactLoopEqual(budget, got.Outer, want.Outer); err != nil || !same {
		return momentinput.Profile{}, false
	}
	for i := range want.Holes {
		if same, err := momentinput.ExactLoopEqual(budget, got.Holes[i], want.Holes[i]); err != nil || !same {
			return momentinput.Profile{}, false
		}
	}
	return got, true
}
