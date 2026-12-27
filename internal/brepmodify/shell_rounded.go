package brepmodify

import (
	"context"
	"math"
	"reflect"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breploop"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/cupwall"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/prismshell"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// roundedFloorShell shells a prism inward through one cap when the whole outer
// loop of the other cap is filleted (agent-docs/modify-design.md §3.1f). It
// shells the prism without that fillet, then rounds the outer floor by the
// recorded radius r and the inner floor by r − t. The inner edge stays sharp
// where r ≤ t. The cavity is built for a held thickness beside t whose inset is
// exact, and every reading of it is charged the difference. taken is false when b
// is not that shape or the inset is not exact, and the caller's own refusal follows.
func roundedFloorShell(ctx context.Context, env topo.Env, b *topo.Body, call ShellCall) (*topo.Body, bool, error) {
	bp, ok := b.Payload.(breprecord.Payload)
	if !ok || !call.Inward || len(call.Removed) != 1 || len(bp.LoopBands) != 1 {
		return nil, false, nil
	}
	pp, open, ok, err := sharpFloorPrism(ctx, bp)
	if err != nil || !ok || topobuild.FacesByRole(b)[bp.Faces[open].Role] != call.Removed[0] {
		return nil, false, err
	}
	radius := bp.LoopBands[0].Setback
	sharp := radius.Dc <= call.Tmm
	if gap := math.Abs(radius.Dc - call.Tmm); call.TDelta != 0 && !(gap > 2*call.TDelta) {
		return nil, false, nil // r and t are too close to say which is larger
	}
	held, heldDelta := gridThickness(pp.Profile.Outer, call.Tmm, call.TDelta)
	if !(held > 0) {
		return nil, false, nil
	}
	removedEnd := bp.Faces[open].Outward
	plan, err := cupwall.PlanCapShell(ctx, prismshell.CapShellInput{
		Prism: pp, KeptCaps: 1, Sense: 1, Thickness: call.T, HeldThickness: held, ThicknessDelta: heldDelta,
	}, removedEnd)
	if err != nil {
		return nil, true, err
	}
	stack, ok, err := plan.ExactStack(ctx)
	if err != nil || !ok {
		return nil, false, err
	}
	view, roles, err := breprecord.OfStackedWithRoles(ctx, stack)
	if err != nil {
		return nil, true, err
	}
	outerRole, innerRole := provenance.RoleCapStart, "floor(0,0)"
	if !removedEnd {
		outerRole, innerRole = provenance.RoleCapEnd, "ceiling(0,0)"
	}
	outer, inner := slices.Index(roles, outerRole), slices.Index(roles, innerRole)
	if outer < 0 || inner < 0 {
		return nil, false, nil
	}
	// The authenticated outer fillet and exact inset above give a nested
	// solid and cavity by the erosion construction in §3.1f. The two components
	// of this rewrite share that proof, including the intermediate floor faces.
	if !sharp {
		left := radius.Dc - held
		if !(left > 0) || proofbound.ExactSumRound(left, radius.Dc, -held) != 0 {
			return nil, false, nil
		}
		r, loops, err := readFloorLoop(ctx, view, inner, capblend.Setback{Dc: left, Ds: left})
		if err != nil {
			return nil, true, err
		}
		if heldDelta != 0 {
			r.state.Displaced = &breploop.Displaced{Inset: heldDelta}
		}
		if err := r.state.RequireBandReach(loops); err != nil {
			return nil, true, err
		}
		if view, err = r.state.RewriteAuditedLoopFaces(ctx, loops, nil); err != nil {
			return nil, true, err
		}
	}
	r, loops, err := readFloorLoop(ctx, view, outer, radius)
	if err != nil {
		return nil, true, err
	}
	out, err := r.buildRewrittenLoops(ctx, env, loops, nil, r.state.RewriteAuditedLoopFaces)
	return out, true, err
}

// gridThickness is t rounded to a multiple of the spacing of floats at the
// largest coordinate of loop, so that a coordinate of the loop moved inward by it
// has room to stay exact. The second result bounds its distance from the thickness
// asked for, which lies within tDelta of t. It is 0, 0 where the loop's extent does
// not say.
func gridThickness(loop sectionrecord.LoopRecord, t, tDelta float64) (float64, float64) {
	largest := t
	for _, seg := range loop.Segments {
		switch s := seg.(type) {
		case sectionrecord.LineSeg:
			largest = max(largest, math.Abs(s.Start.U), math.Abs(s.Start.V), math.Abs(s.End.U), math.Abs(s.End.V))
		case sectionrecord.ArcSeg:
			largest = max(largest, math.Abs(s.Start.U), math.Abs(s.Start.V), math.Abs(s.End.U), math.Abs(s.End.V))
		case sectionrecord.CircleSeg:
			largest = max(largest, math.Max(math.Abs(s.Center.U), math.Abs(s.Center.V))+s.Radius.Base())
		default:
			return 0, 0
		}
	}
	_, exp := math.Frexp(largest)
	held := math.Ldexp(math.RoundToEven(math.Ldexp(t, 53-exp)), exp-53)
	if held == t {
		return t, tDelta
	}
	return held, proofbound.AbsSumUpper(tDelta, proofbound.UpRound(math.Abs(t-held)))
}

// readFloorLoop reads bp for a fillet of the outer loop of its face at index
// face, and classifies that loop.
func readFloorLoop(ctx context.Context, bp breprecord.Payload, face int, setback capblend.Setback) (*brepLoopRead, []breploop.Sel, error) {
	r, err := newBrepLoopRead(ctx, bp, Request{Op: "shells", LoopKind: breprecord.BandFillet, Loop: &setback})
	if err != nil {
		return nil, nil, err
	}
	loops := []breploop.Sel{{Face: face, Setback: setback}}
	return r, loops, r.classifyLoops(loops)
}

// sharpFloorPrism is the prism whose one cap, filleted along its whole outer
// loop, is the record bp, beside the index of the other cap in bp. It fillets
// the prism again and answers false unless every face and the band come out
// equal to bp's.
func sharpFloorPrism(ctx context.Context, bp breprecord.Payload) (prismrecord.Payload, int, bool, error) {
	none := func() (prismrecord.Payload, int, bool, error) {
		return prismrecord.Payload{}, 0, false, ctx.Err()
	}
	band := bp.LoopBands[0]
	radius := band.Setback
	if band.Kind != breprecord.BandFillet || band.Sigma != -1 || band.Loop != 0 || band.Selected != nil ||
		radius.Dc != radius.Ds || radius.DcDelta != 0 || radius.DsDelta != 0 ||
		len(bp.Junctions) != 0 || bp.InsetRim || bp.CarrierCharge != 0 || bp.BossShell != nil || bp.PocketShell != nil {
		return none()
	}
	open := -1
	pp := prismrecord.Payload{Xform: bp.Xform}
	for i, f := range bp.Faces {
		switch {
		case !f.Planar():
			pp.Rounded = f.Rounded
		case i == band.Face:
		case open >= 0:
			return none()
		default:
			open = i
		}
	}
	if open < 0 || bp.Faces[open].Outward == bp.Faces[band.Face].Outward {
		return none()
	}
	floor, top := bp.Faces[band.Face], bp.Faces[open]
	pp.Frame = floor.Frame
	pp.Profile = momentinput.Profile{Outer: band.Orig, Holes: floor.Region.Holes}
	low, high := floor, top
	if floor.Outward {
		low, high = top, floor
	}
	pp.Z0, pp.Z0Delta, pp.Z1, pp.Z1Delta = low.Z0, low.Z0Delta, high.Z0, high.Z0Delta
	pp.Z0Denoted, pp.Z1Denoted = low.Denoted, high.Denoted

	// A refusal on the way back means bp is no such prism.
	view, err := breprecord.OfPrism(pp)
	if err != nil {
		return none()
	}
	if len(view.Faces) != len(bp.Faces) || !view.Faces[band.Face].Planar() {
		return none()
	}
	r, loops, err := readFloorLoop(ctx, view, band.Face, radius)
	if err != nil {
		return none()
	}
	again, err := r.state.RewriteLoopFaces(ctx, loops, nil)
	if err != nil || !reflect.DeepEqual(again.Faces, bp.Faces) || !reflect.DeepEqual(again.LoopBands, bp.LoopBands) {
		return none()
	}
	return pp, open, true, nil
}
