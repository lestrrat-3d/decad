package cupwall

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismshell"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// CapShell is the offset stage of a cap-removing shell of a straight prism:
// the cavity's section and floor limits, S11a as the offset is built, then
// the offset section's audit (agent-docs/modify-design.md §4/§5). It exists so a
// caller can mint the result's producer identity only after that stage has
// passed, and spend it in Build.
type CapShell struct {
	in         prismshell.CapShellInput
	offset     momentinput.Profile
	budget     *proofbound.WorkBudget
	removedEnd bool
	// merged lists the receiver's holes whose grown loops the cavity's outline
	// took in, and mergedDelta is that section's proven displacement.
	merged      []int
	mergedDelta float64
}

// PlanCapShell runs the offset stage for in. removedEnd says which cap a
// one-cap shell opens: the end cap when true, the start cap when false.
func PlanCapShell(ctx context.Context, in prismshell.CapShellInput, removedEnd bool) (*CapShell, error) {
	budget := proofbound.NewWorkBudget(ctx)
	if err := budget.Err(); err != nil {
		return nil, err
	}
	// Stages 3 and 4 (§4/§5): S18 and S10, the cavity's section and floor
	// limits (inward only), S11a as the offset is built, then the offset
	// section's audit.
	cavity, err := in.CavitySection(ctx, budget)
	if err != nil {
		return nil, err
	}
	return &CapShell{in: in, offset: cavity.Section, budget: budget, removedEnd: removedEnd,
		merged: cavity.Merged, mergedDelta: cavity.Delta}, nil
}

// Build builds the shell: a tube when both caps go and the section has no
// hole, one band around the outer loop plus one lining each hole (B4 / reach
// BX8) when both go otherwise, and a cup (B5/B6) when one cap stays.
func (c *CapShell) Build(ctx context.Context, env topo.Env) (*topo.Body, error) {
	bothCaps := c.in.KeptCaps == 0
	if bothCaps && len(c.in.Prism.Profile.Holes) == 0 {
		return prismshell.BuildTube(ctx, env, c.in, c.offset, c.budget)
	}
	offsetDelta, err := c.sectionDelta()
	if err != nil {
		return nil, err
	}
	if bothCaps {
		return prismshell.BuildBands(ctx, env, c.in, c.offset, offsetDelta)
	}
	cup, err := c.record(ctx, offsetDelta)
	if err != nil {
		return nil, err
	}
	return Build(ctx, env, cup)
}

// record is a one-cap shell's cup, for any k ≥ 0: the offset section's loops are
// proven simple and correctly nested by the §5 audit, and the cup wraps a
// wall band around each post, all hanging off the one floor slab (one
// lump). It records the offset section's displacement beside it (§9).
func (c *CapShell) record(ctx context.Context, offsetDelta float64) (Payload, error) {
	view := ViewFor(c.in, c.offset, offsetDelta, c.removedEnd)
	view.Merged = c.merged
	return view.Payload(ctx)
}

func (c *CapShell) sectionDelta() (float64, error) {
	if len(c.merged) > 0 {
		return c.mergedDelta, nil
	}
	return c.in.SectionDelta(c.budget)
}

// ExactStack is the slabs of a one-cap inward shell whose offset section is
// exactly its prism's section moved inward by the held thickness
// (offset2d.ExactAxisOffset). They carry the section's displacement only where the
// thickness has a delta. ok is false where the section is not that exact.
func (c *CapShell) ExactStack(ctx context.Context) (stack stackedrecord.Payload, ok bool, err error) {
	if c.in.KeptCaps != 1 || c.in.Sense < 0 || c.in.Prism.SectionDelta != 0 ||
		!offset2d.ExactAxisOffset(c.in.Prism.Profile, c.offset, c.in.HeldThickness) {
		return stackedrecord.Payload{}, false, nil
	}
	delta := 0.0
	if c.in.ThicknessDelta != 0 {
		if delta, err = c.in.SectionDelta(c.budget); err != nil {
			return stackedrecord.Payload{}, false, err
		}
	}
	cup, err := c.record(ctx, delta)
	return cup.Stack, err == nil, err
}
