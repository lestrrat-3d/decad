package brepmodify

import (
	"context"
	"fmt"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// RequireRimBlendProof prevents a retained blend from dropping the
// restriction on later trims, even when the selection is on another lump.
func RequireRimBlendProof(b *topo.Body) error {
	if booleaneval.HasInsetRim(b) {
		return fmt.Errorf(`%w: a second blend on a rounded inset rim needs a new clearance proof`, decaderr.ErrUnsupported)
	}
	return nil
}

// insetEndRim authenticates a set of live edges before the face-view
// matcher checks the unique record selection.
func insetEndRim(b *topo.Body, edges []*topo.Edge) bool {
	if len(edges) != 4 {
		return false
	}
	endCap := CapsOf(b).End
	if endCap == nil || endCap.Body != b || len(endCap.Loops) != 2 || !endCap.Loops[0].Outer || len(endCap.Loops[0].CoEdges) != 4 {
		return false
	}
	roles := topobuild.FacesByRole(b)
	seen := map[*topo.Face]bool{}
	for _, role := range []string{"side(0,0)", "side(0,1)", "side(0,2)", "side(0,3)"} {
		wall := roles[role]
		if wall == nil || wall.Body != b || seen[wall] {
			return false
		}
		seen[wall] = true
		found := false
		for _, ce := range endCap.Loops[0].CoEdges {
			e := ce.Edge
			if e == nil || len(e.Faces) != 2 || !slices.Contains(e.Faces, endCap) || !slices.Contains(e.Faces, wall) {
				continue
			}
			if found || !slices.Contains(edges, e) {
				return false
			}
			found = true
		}
		if !found {
			return false
		}
	}
	return true
}

// A straight side's signed distance from an outer support line
// interpolates between its endpoint distances. The fillet removes
// material only within r of those lines. Reserve the entire cavity
// bound and the band contour error before accepting the separation.
func insetRimClear(pp prismrecord.Payload, r, cavity, band float64) bool {
	rat := func(v float64) *big.Rat { return new(big.Rat).SetFloat64(v) }
	if proofbound.IsNonFinite(band) || proofbound.IsNonFinite(r) || !(r > 0) {
		return false
	}
	reach := new(big.Rat).Add(rat(r), rat(cavity))
	reach.Add(reach, rat(band))
	if new(big.Rat).Sub(rat(pp.Z1), rat(pp.Z0)).Cmp(rat(r)) <= 0 {
		return false
	}
	for _, seg := range pp.Profile.Holes[0].Segments {
		line, ok := seg.(sectionrecord.LineSeg)
		if !ok {
			return false
		}
		for _, outer := range pp.Profile.Outer.Segments {
			side, ok := outer.(sectionrecord.LineSeg)
			if !ok {
				return false
			}
			a, b := line.Start.U, side.Start.U
			if side.Start.V == side.End.V {
				a, b = line.Start.V, side.Start.V
			}
			d := new(big.Rat).Sub(rat(a), rat(b))
			if d.Abs(d).Cmp(reach) <= 0 {
				return false
			}
		}
	}
	return true
}

func insetRimFillet(ctx context.Context, env topo.Env, pp prismrecord.Payload, cr prismrecord.CarrierRecord, call Request) (Result, error) {
	miss := fmt.Errorf(`%w: cannot prove the outer rim clears the rounded cavity`, decaderr.ErrUnsupported)
	budget := proofbound.NewWorkBudget(ctx)
	if err := budget.Err(); err != nil {
		return Result{}, err
	}
	// Two passes over sixteen exact coordinate differences plus
	// the ordered record and incidence checks on this fixed-size box.
	if err := budget.SpendWork(128); err != nil {
		return Result{}, err
	}
	h := cr.LoopH(1)
	if !insetRimClear(pp, call.Loop.Dc, h, 0) {
		return Result{}, miss
	}
	bp, err := breprecord.OfPrism(pp)
	if err != nil {
		return Result{}, err
	}
	if len(bp.Faces) != 10 || bp.SectionDelta() != 0 {
		return Result{}, miss
	}
	read, err := newBrepLoopRead(ctx, bp, call)
	if err != nil {
		return Result{}, err
	}
	if err = read.matchEdges(); err != nil {
		return Result{}, err
	}
	loops, err := read.fullSelection().admitLoops()
	if err != nil {
		return Result{}, err
	}
	if len(loops) != 1 || loops[0].Face != 9 || loops[0].Loop != 0 {
		return Result{}, miss
	}
	if err = read.state.ClassifyLoop(&loops[0]); err != nil {
		return Result{}, err
	}
	if err = read.assignLoopSetbacks(loops); err != nil {
		return Result{}, err
	}
	if err = read.state.RequireBandReach(loops); err != nil {
		return Result{}, err
	}
	out, err := read.state.RewriteLoopFaces(ctx, loops, nil)
	if err != nil {
		return Result{}, err
	}
	if len(out.Faces) != 10 || len(out.LoopBands) != 1 || !insetRimClear(pp, call.Loop.Dc, h, out.Faces[9].Delta) {
		return Result{}, miss
	}
	for _, view := range []breprecord.Payload{bp, out} {
		for i, seg := range pp.Profile.Holes[0].Segments {
			f := view.Faces[4+i]
			if f.Wall != seg || f.Frame != pp.Frame || f.Z0 != pp.Z0 || f.Z1 != pp.Z1 || f.Z0Delta != 0 || f.Z1Delta != 0 {
				return Result{}, miss
			}
		}
		for i, z := range []float64{pp.Z0, pp.Z1} {
			f := view.Faces[8+i]
			if f.Region == nil || len(f.Region.Holes) != 1 || f.Frame != pp.Frame || f.Z0 != z || f.Z1 != z || f.Outward != (i == 1) || f.Z0Delta != 0 || f.Z1Delta != 0 {
				return Result{}, miss
			}
			same, err := momentinput.ExactLoopEqual(budget, f.Region.Holes[0], pp.Profile.Holes[0])
			if err != nil {
				return Result{}, err
			}
			if !same {
				return Result{}, miss
			}
		}
	}
	for i := 4; i < 10; i++ {
		out.Faces[i].Delta = max(h, out.Faces[i].Delta)
		out.Faces[i].InsetWall = i < 8
	}
	out.InsetRim = true
	body, err := breprecord.Build(ctx, env, out)
	if err != nil {
		return Result{}, err
	}
	if !(body.Volume.Value.Base() > 0) {
		return Result{}, miss
	}
	return Result{Body: body}, nil
}
