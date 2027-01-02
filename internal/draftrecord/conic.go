package draftrecord

import (
	"errors"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/cornerfamily"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// This file is the draft body's use of the offset family of a section where a
// line meets an arc at an angle (agent-docs/modify-design.md Part D §15,
// internal/cornerfamily): every wall moves with the offset amount.

// iv is a rational interval.
type iv = cornerfamily.IV

var (
	ivF     = cornerfamily.F
	ivQ     = cornerfamily.Q
	add     = cornerfamily.Add
	sub     = cornerfamily.Sub
	mul     = cornerfamily.Mul
	sq      = cornerfamily.Square
	above   = cornerfamily.Above
	below   = cornerfamily.Below
	floatOf = cornerfamily.FloatOf
	errorOf = cornerfamily.ErrorOf
)

var (
	errConicUnbounded = fmt.Errorf(`%w: this evaluator cannot enclose a corner where a line meets an arc at an angle for this section (draft SD24)`, decaderr.ErrUnsupported)
	errConicRange     = fmt.Errorf(`%w: the taper carries a corner where a line meets an arc to the point the two no longer meet, or consumes a wall there, before the far end (draft SD24)`, decaderr.ErrUnsupported)
)

// conicError puts the draft's own refusal in place of the family's.
func conicError(err error) error {
	switch {
	case errors.Is(err, cornerfamily.ErrRange):
		return errConicRange
	case errors.Is(err, cornerfamily.ErrUnbounded):
		return errConicUnbounded
	}
	return err
}

func quo(a, b iv) (iv, error) {
	out, err := cornerfamily.Quo(a, b)
	return out, conicError(err)
}

func root(a iv) (iv, error) {
	out, err := cornerfamily.Root(a)
	return out, conicError(err)
}

// analyzeConic resolves a section that holds a corner where a line meets an arc
// at an angle. It reports false for every other section,
// including one with an arc-arc corner or a free-form walk, which the
// straight-ruled path refuses under its own rows.
func analyzeConic(budget *proofbound.WorkBudget, profile momentinput.Profile, work *freeform.FreeformWork) (*cornerfamily.Family, bool, error) {
	records := append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...)
	walks := make([][]survey2d.SideWalk, len(records))
	found := false
	for li, loop := range records {
		raw := make([]survey2d.SideWalk, len(loop.Segments))
		for i, seg := range loop.Segments {
			if err := survey2d.WallBudgetStep(budget); err != nil {
				return nil, false, err
			}
			w, err := boundarywalk.WalkOf(seg, work)
			if err != nil {
				return nil, false, err
			}
			analytic := boundarywalk.RequireAnalyticWalk(w, "a tapered extrude") == nil
			if !analytic {
				return nil, false, nil
			}
			raw[i] = survey2d.SideWalk{SegmentWalk: w, Segs: []int{i}}
		}
		merged, err := boundarywalk.CoalesceWalksBudget(raw, budget)
		if err != nil {
			return nil, false, err
		}
		if len(merged) == 0 || (len(merged) == 1 && !merged[0].Closed) {
			return nil, false, nil
		}
		walks[li] = merged
		for i := range merged {
			prev, cur := merged[(i+len(merged)-1)%len(merged)], merged[i]
			if cur.Closed || cornerfamily.G1(prev, cur) {
				continue
			}
			switch {
			case prev.IsCircular() && cur.IsCircular():
				return nil, false, nil
			case prev.IsCircular() || cur.IsCircular():
				found = true
			}
		}
	}
	if !found {
		return nil, false, nil
	}
	family, err := cornerfamily.New(records, walks, nil)
	if err != nil {
		return nil, false, conicError(err)
	}
	return family, true, nil
}

// readConic integrates the section readings from 0 to d. With farOnly it reads
// only the section at d.
func readConic(budget *proofbound.WorkBudget, family *cornerfamily.Family, d iv, farOnly bool) (cornerfamily.Reading, error) {
	out, err := family.Read(budget, d, farOnly)
	return out, conicError(err)
}
