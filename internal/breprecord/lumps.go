package breprecord

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// ErrCavityOwner is a cavity of which the build cannot tell the lump that holds it.
var ErrCavityOwner = fmt.Errorf(`%w: a cavity may lie in more than one lump of the body, or in none`, decaderr.ErrUnsupported)

// solidLumps groups a body's faces into lumps and shells: a lump for each connected set of faces, and a void shell of the
// lump round it for a set proven to enclose a hole (agent-docs/prism-boolean-design.md Part G §4.2 "Cavities"). faces is the
// record's faces in order and then its bands' patches, and strips is what each band adds to three times the volume.
//
// The faces are the whole boundary of a bounded solid, so a shell with its material outside lies in some lump. A lump whose
// box does not reach round the shell's box is not that lump, and the shell belongs to the one lump left.
func (bp Payload) solidLumps(ctx context.Context, alloc topo.Alloc, btopo *Topology, faces []*topo.Face,
	strips []proofbound.RatInterval) ([]*topo.Lump, error) {
	lumps := topobuild.SheetLumps(alloc, faces)
	if len(lumps) < 2 || bp.BossShell != nil || bp.PocketShell != nil {
		return lumps, nil
	}
	read, err := bp.faceMeasures(ctx, btopo)
	if err != nil {
		return nil, err
	}
	at := make(map[*topo.Face]int, len(bp.Faces))
	for i := range bp.Faces {
		at[faces[i]] = i
	}
	items := make([][]int, len(lumps)) // the faces of each lump, then its bands, as extentReader counts them
	var outer, voids []int
	for li, lump := range lumps {
		on := map[int]struct{}{}
		for _, f := range lump.Shells[0].Faces {
			if i, ok := at[f]; ok {
				items[li], on[i] = append(items[li], i), struct{}{}
			}
		}
		own, sum := items[li], zeroBandMass().vol3
		for bi, b := range bp.LoopBands {
			if _, ok := on[b.Face]; ok {
				items[li], sum = append(items[li], len(bp.Faces)+bi), proofbound.IntervalAdd(sum, strips[bi])
			}
		}
		sense, err := brepgeom.ShellSense(ctx, own, read, sum)
		if err != nil {
			return nil, err
		}
		if sense < 0 && !lump.Shells[0].Open {
			voids = append(voids, li)
			continue
		}
		outer = append(outer, li)
	}
	if len(voids) == 0 {
		return lumps, nil
	}
	type box struct {
		lo, hi r3.Vec
		bound  float64
	}
	boxes := make([]box, len(lumps))
	whole := bp.extentReader()
	for li, of := range items {
		b := &boxes[li]
		b.lo, b.hi, b.bound, err = brepgeom.Bounds(ctx, len(of), func(ctx context.Context, item int, axis r3.Vec,
			work *freeform.FreeformWork) (float64, float64, float64, bool, error) {
			return whole(ctx, of[item], axis, work)
		}, bp.SectionDelta(), bp.AxialDelta())
		if err != nil {
			return nil, err
		}
	}
	for _, v := range voids {
		in, holders := boxes[v], 0
		var holder *topo.Lump
		for _, o := range outer {
			room := proofbound.AbsSumUpper(in.bound, boxes[o].bound)
			past := false
			for _, side := range [3][4]float64{
				{boxes[o].lo.X, in.lo.X, in.hi.X, boxes[o].hi.X},
				{boxes[o].lo.Y, in.lo.Y, in.hi.Y, boxes[o].hi.Y},
				{boxes[o].lo.Z, in.lo.Z, in.hi.Z, boxes[o].hi.Z},
			} {
				past = past || -proofbound.UpRound(side[1]-side[0]) > room || -proofbound.UpRound(side[3]-side[2]) > room
			}
			if !past {
				holder = lumps[o]
				holders++
			}
		}
		if holders != 1 {
			return nil, ErrCavityOwner
		}
		shell := lumps[v].Shells[0]
		shell.Void = true
		holder.Shells = append(holder.Shells, shell)
	}
	kept := make([]*topo.Lump, len(outer))
	for i, o := range outer {
		kept[i] = lumps[o]
	}
	return kept, nil
}
