package pointquery

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// This file reads a rounded shell of a block in closed form (agent-docs/point-containment-design.md §9.4).

// roundedShellReading is the points within thickness of the block [lo, hi] and not inside it, cut off at the plane of
// each removed face.
type roundedShellReading struct {
	into    partMap
	lo, hi  ratVec
	removed [3][2]bool
	reach   *big.Rat // the thickness squared
}

func readRoundedShell(shell breprecord.RoundedShell, xform r3.Transform) reading {
	into, ok := prismMap(shell.Frame, xform)
	if !ok {
		return unread{}
	}
	s := shell.Shell
	out := &roundedShellReading{into: into, removed: s.Removed,
		lo: exactVec(r3.NewVec(s.Lo[0], s.Lo[1], s.Lo[2])), hi: exactVec(r3.NewVec(s.Hi[0], s.Hi[1], s.Hi[2]))}
	t := new(big.Rat).SetFloat64(s.Thickness)
	if t == nil || !finiteRatVec(out.lo) || !finiteRatVec(out.hi) {
		return unread{}
	}
	out.reach = t.Mul(t, t)
	return out
}

// locate reads how far p lies from the block. Outside the block that squared distance places p against the round skin.
// On or inside it, p is in the cavity or on the cavity's wall.
func (r *roundedShellReading) locate(budget *proofbound.WorkBudget, p *queryPoint) (Location, bool, error) {
	if err := budget.Step(); err != nil {
		return Undecided, false, err
	}
	x := r.into.exact(p)
	distance := new(big.Rat)
	onCut, onKept := false, false
	for a := range x {
		below, above := x[a].Cmp(r.lo[a]), x[a].Cmp(r.hi[a])
		for end, side := range [2]struct {
			past int // positive beyond this face's plane, zero on it
			at   *big.Rat
		}{{-below, r.lo[a]}, {above, r.hi[a]}} {
			switch {
			case side.past > 0 && r.removed[a][end]:
				return Outside, true, nil
			case side.past > 0:
				d := new(big.Rat).Sub(x[a], side.at)
				distance.Add(distance, d.Mul(d, d))
			case side.past == 0 && r.removed[a][end]:
				onCut = true
			case side.past == 0:
				onKept = true
			}
		}
	}
	switch distance.Cmp(r.reach) {
	case 1:
		return Outside, true, nil
	case 0:
		return OnBoundary, true, nil
	}
	switch {
	case distance.Sign() > 0 && onCut: // the rim
		return OnBoundary, true, nil
	case distance.Sign() > 0:
		return Inside, true, nil
	case onKept: // a wall of the cavity, or the inner edge of the rim
		return OnBoundary, true, nil
	}
	return Outside, true, nil
}
