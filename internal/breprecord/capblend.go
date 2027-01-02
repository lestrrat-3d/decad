package breprecord

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// OfCapBlend is the face record of a prism with chamfered cap loops: the
// receiver prism's faces with one chamfer band per loop and cap, as route L
// records them (agent-docs/modify-design.md Part L). Each wall ends at its bands'
// side levels, and each cap's region ends at their contours. cbp is a built
// body's record, so its loops have passed the chamfer's own gates. ok is false
// where a loop band states less than the cap blend does, or where its mesh proof
// admits less (capblend.ExactOccupiedVolumeAdmission).
func OfCapBlend(ctx context.Context, cbp capblend.Payload) (Payload, bool, error) {
	if !cbp.PlainChamfer() {
		return Payload{}, false, nil
	}
	budget := proofbound.NewWorkBudget(ctx)
	refusal, err := capblend.ExactOccupiedVolumeAdmission(budget, cbp)
	if err != nil || refusal != nil {
		return Payload{}, false, err
	}
	bp, err := OfPrism(prismrecord.Payload{Profile: cbp.Profile, Frame: cbp.Frame, Xform: cbp.Xform,
		Z0: cbp.Z0, Z1: cbp.Z1, Z0Delta: cbp.Z0Delta, Z1Delta: cbp.Z1Delta})
	if err != nil {
		return Payload{}, false, err
	}
	// OfPrism lists the walls loop by loop, then the start cap and the end cap.
	start := len(bp.Faces) - 2
	for k, loops := range []map[int]bool{cbp.StartLoops, cbp.EndLoops} {
		f := bp.Faces[start+k]
		view := cbp
		view.Profile, view.StartLoops, view.EndLoops = *f.Region, nil, nil
		if k == 0 {
			view.StartLoops = loops
		} else {
			view.EndLoops = loops
		}
		region, err := capblend.MixedOffsetProfile(budget, view)
		if err != nil {
			return Payload{}, false, err
		}
		delta, wall := f.Delta, 0
		for li, loop := range view.Loops() {
			first := wall
			wall += len(loop.Segments)
			if !loops[li] {
				continue
			}
			band := LoopBand{Face: start + k, Loop: li, Orig: sectionrecord.CloneLoopRecord(loop),
				Setback: view.LoopSetback(li), Sigma: -1, Kind: BandChamfer, ShortWall: view.ShortWall}
			contour, err := view.LoopContourDelta(ctx, li, band.Orig, band.Setback.Dc, band.Setback.DcDelta)
			if err != nil {
				return Payload{}, false, err
			}
			delta = math.Max(delta, contour)
			side, sideDelta := band.SideLevel(f)
			for wi := first; wi < wall; wi++ {
				if w := &bp.Faces[wi]; k == 0 {
					w.Z0, w.Z0Delta = side, proofbound.AbsSumUpper(w.Z0Delta, sideDelta)
				} else {
					w.Z1, w.Z1Delta = side, proofbound.AbsSumUpper(w.Z1Delta, sideDelta)
				}
			}
			bp.LoopBands = append(bp.LoopBands, band)
		}
		bp.Faces[start+k].Region, bp.Faces[start+k].Delta = &region, delta
	}
	bp.AssignRoles()
	return bp, true, nil
}
