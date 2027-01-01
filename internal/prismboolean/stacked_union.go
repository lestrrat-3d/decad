package prismboolean

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/cupwall"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/stackedunion"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file is agent-docs/prism-boolean-design.md Part G §3's class A1: a Union of two
// co-directional prisms (or stacked prisms) whose sweep intervals overlap or
// touch without being equal. The distinct levels of both operands, compared
// exactly, cut the union into slabs. A slab one operand reaches takes that
// operand's region verbatim. A slab both reach takes the select-all merge of
// prism-boolean §4.2, or the containing operand's region verbatim when the
// clean-nesting match proves one region holds the other's whole. For
// a stackedrecord.Payload, each differing interface uses that match: the
// narrower outer must come back whole as a hole of the wider region's
// cell, whose exposed record is that wider region with the hole.
//
// Admission is reject-only and silent up to the first private scene: G1-G4
// on the two operands' outer prisms, G4 on every slab region (a holed region
// goes to the brep build, which admits it only under the shared-span gate,
// general-boolean §3 "A1 as a brep"), prism-boolean's trimmed-circular
// refusal, and the interval relation
// `z0_b' <= z1_a && z0_a <= z1_b'` over big.Rat. Past that point an
// unresolved topology still falls back to the mesh path, as prism-boolean
// §4.4 states: a disjoint overlap, and a cell the match cannot find.
// When a stacked record cannot state an interface, or an operand requires
// a BRep, internal/stackedunion/brep.go rebuilds result slabs from the
// admitted operand slabs and classifies their exposed interfaces. A pair
// that build does not cover takes the mesh path.

// TryStackedUnion is general-boolean §3 A1. The payload is a
// stackedrecord.Payload when brepOnly is false and every interface matches.
// Direct BRep routing or an interface miss can produce a breprecord.Payload.
func TryStackedUnion(ctx context.Context, a, b topo.Payload) (topo.Payload, bool, error) {
	return pairUnion(ctx, a, b, false)
}

// TryEnclosingUnion is TryStackedUnion that also admits a trimmed section
// strictly inside a disc of the pair, such as a shaft with a flat beside a
// wider collar (Part G §3 "Section strictly inside a disc"). It is for a pair
// every other route missed.
func TryEnclosingUnion(ctx context.Context, a, b topo.Payload) (topo.Payload, bool, error) {
	return pairUnion(ctx, a, b, true)
}

func pairUnion(ctx context.Context, a, b topo.Payload, enclose bool) (topo.Payload, bool, error) {
	p, ok, err := admitStackedPair(ctx, a, b, enclose)
	if !ok || err != nil {
		return nil, false, err
	}
	if p.brepOnly {
		// Holes that stay clear of the other operand pass through the stacked
		// join unchanged; every other holed pair is the brep build's.
		if out, ok, err := stackedunion.JoinClearHoles(ctx, p.budget, p.va, p.vb, p.reexpress, p.levels, p.shift); ok || err != nil {
			return out, ok, err
		}
	}
	join := stackedunion.Join
	if enclose {
		join = stackedunion.JoinEnclosing
	}
	return join(ctx, p.budget, p.va, p.vb, p.reexpress, p.levels, p.shift, p.brepOnly)
}

// TryCavityUnion is the Union of a stacked prism that encloses a cavity with a
// prism that stays clear of every hole and the cavity (Part G §3 "Holes that stay
// clear"), in either order. The record stands on the stack's frame. The brep
// build misses every union with a closed cavity, so this takes no pair from it.
func TryCavityUnion(ctx context.Context, a, b topo.Payload) (topo.Payload, bool, error) {
	if _, ok := a.(stackedrecord.Payload); !ok {
		a, b = b, a
	}
	sp, ok := a.(stackedrecord.Payload)
	if _, prism := b.(prismrecord.Payload); !ok || !prism {
		return nil, false, nil
	}
	cavity, err := sp.EnclosesCavity()
	if prismcells.TrialDeclined(err) || err == nil && !cavity {
		return nil, false, ctx.Err()
	}
	if err != nil {
		return nil, false, err
	}
	p, ok, err := admitStackedPair(ctx, a, b, false)
	if !ok || err != nil {
		return nil, false, err
	}
	return stackedunion.JoinClearCavity(ctx, p.budget, p.va, p.vb, p.reexpress, p.levels, p.shift)
}

// stackedPair is an admitted A1 pair: its operands read as slabs, b's section
// re-expression into a's frame, and the levels of both intervals.
type stackedPair struct {
	budget    *proofbound.WorkBudget
	va, vb    stackedunion.Operand
	reexpress *prismcells.Reexpression
	levels    []stackedrecord.UnionLevel
	shift     *big.Rat
	// brepOnly reports a holed or many-region slab, or a brep operand.
	brepOnly bool
}

// admitStackedPair admits a pair for A1. ok=false is a miss.
func admitStackedPair(ctx context.Context, a, b topo.Payload, enclose bool) (stackedPair, bool, error) {
	miss := stackedPair{}
	va, aok := stackedunion.OperandFromPayload(CupStack(a))
	vb, bok := stackedunion.OperandFromPayload(CupStack(b))
	if !aok || !bok {
		return miss, false, nil
	}
	budget := proofbound.NewWorkBudget(ctx)
	if err := budget.Err(); err != nil {
		return miss, false, err
	}
	// G1-G4 on the outer prisms; G4, G6 and the trimmed-circular refusal on
	// every region, since a stacked operand's proxy names its first slab only.
	// A trimmed circular region passes only where it is inscribed in a disc of
	// the pair (stackedunion.Inscribed): no scene ever rebuilds it.
	if _, _, ok, err := prismcells.AdmitPairBudget(budget, meshbool.OpUnion, va.Proxy, vb.Proxy); err != nil || !ok {
		return miss, false, err
	}
	// A brep operand, or a slab holding several regions, is the brep build's
	// alone: the stacked record states one region per slab.
	brepOnly := va.Brep || vb.Brep
	// inscribed marks a pair that holds a trimmed circular region inscribed in a disc.
	inscribed := false
	for _, op := range []stackedunion.Operand{va, vb} {
		for _, slab := range op.Slabs {
			if len(slab.Regions) == 0 {
				return miss, false, nil
			}
			if len(slab.Regions) != 1 {
				brepOnly = true
			}
			for _, region := range slab.Regions {
				if len(region.Holes) != 0 {
					// A holed region is the brep build's alone, which admits it
					// only under the shared-span gate.
					brepOnly = true
				}
				analytic, err := prismcells.ProfileAnalytic(budget, region) // G4
				if err != nil || !analytic {
					return miss, false, err
				}
				trimmed, err := prismcells.ProfileHasTrimmedCircularSource(budget, region.Outer, region.Holes)
				if err != nil {
					return miss, false, err
				}
				if !trimmed {
					continue
				}
				held, err := inscribedInPair(budget, va, vb, region, enclose)
				if err != nil || !held {
					return miss, false, err
				}
				inscribed = true
			}
		}
	}
	if inscribed && !plainSlabs(va, vb) {
		return miss, false, nil
	}
	shift := prismplacement.ZShift(va.Proxy.PlacementOperand(), vb.Proxy.PlacementOperand())
	levels, ok := stackedrecord.UnionLevels(va.Slabs, vb.Slabs, shift)
	if !ok || len(levels) < 3 {
		// Equal intervals are prism-boolean §3.2's Union row, not a stack.
		return miss, false, nil
	}
	a0 := proofarith.FloatRat(va.Slabs[0].Z0)
	a1 := proofarith.FloatRat(va.Slabs[len(va.Slabs)-1].Z1)
	b0 := proofarith.FloatRat(vb.Slabs[0].Z0)
	b1 := proofarith.FloatRat(vb.Slabs[len(vb.Slabs)-1].Z1)
	b0.Add(b0, shift)
	b1.Add(b1, shift)
	if b0.Cmp(a1) > 0 || a0.Cmp(b1) > 0 { // G5 for a stacked union: the intervals overlap or touch
		return miss, false, nil
	}
	reexpress, err := prismcells.NewReexpression(va.Proxy.PlacementOperand(), vb.Proxy.PlacementOperand())
	if err != nil {
		return miss, false, err
	}

	return stackedPair{budget: budget, va: va, vb: vb, reexpress: reexpress, levels: levels, shift: shift,
		brepOnly: brepOnly}, true, nil
}

// inscribedInPair reports whether region lies inside a disc of one of the
// operands, both recorded in one frame: inscribed in it without section
// displacement, or, where enclose is set, strictly inside it by more than the
// pair's displacements (stackedunion.Enclosed).
func inscribedInPair(budget *proofbound.WorkBudget, va, vb stackedunion.Operand, region momentinput.Profile,
	enclose bool) (bool, error) {
	exact := va.Proxy.SectionDelta == 0 && vb.Proxy.SectionDelta == 0
	margin := proofbound.AbsSumUpper(va.Proxy.SectionDelta, vb.Proxy.SectionDelta)
	for _, op := range []stackedunion.Operand{va, vb} {
		for _, slab := range op.Slabs {
			for _, disc := range slab.Regions {
				held, err := false, error(nil)
				if exact {
					held, err = stackedunion.Inscribed(budget, disc, region)
				}
				if err == nil && !held && enclose {
					held, err = stackedunion.Enclosed(budget, disc, region, margin)
				}
				if err != nil || held {
					return held, err
				}
			}
		}
	}
	return false, nil
}

// plainSlabs reports whether every slab of both operands is one region without
// holes. A pair with an inscribed region is admitted only so: the holed builds
// arrange every region they read.
func plainSlabs(va, vb stackedunion.Operand) bool {
	for _, op := range []stackedunion.Operand{va, vb} {
		for _, slab := range op.Slabs {
			if len(slab.Regions) != 1 || len(slab.Regions[0].Holes) != 0 {
				return false
			}
		}
	}
	return true
}

// TryFusedBoreUnion is the Union of two prisms that record one holed section
// exactly (exactSection) in one frame and overlap or touch along it: the one prism over both intervals.
// ok=false is a miss.
func TryFusedBoreUnion(ctx context.Context, a, b topo.Payload) (topo.Payload, bool, error) {
	pa, okA := a.(prismrecord.Payload)
	pb, okB := b.(prismrecord.Payload)
	if !okA || !okB || len(pa.Profile.Holes) == 0 || !exactSection(pa) || !exactSection(pb) {
		return nil, false, nil
	}
	p, ok, err := admitStackedPair(ctx, a, b, false)
	if !ok || err != nil {
		return nil, false, err
	}
	if p.va.Brep || p.vb.Brep || !p.reexpress.Identity {
		return nil, false, nil
	}
	if same, err := oneSection(p.budget, p.va, p.vb); !same || err != nil {
		return nil, false, err
	}
	return onePrism(p), true, nil
}

// exactSection reports that the recorded section is the denoted one. Two records
// that hold the same floats may otherwise denote different walls, as where a
// placed tool's bore rounds onto another bore's centre.
func exactSection(p prismrecord.Payload) bool {
	return p.SectionDelta == 0 && p.Rounded == nil && p.Carriers == nil && p.BlendCarriers == nil &&
		p.ExactCarriers == nil && !p.InsetBlend
}

// onePrism is the union of slabs that all record one section and overlap or
// touch: the prism over their whole interval. No level exposes any face, so no
// stack is stated.
func onePrism(p stackedPair) prismrecord.Payload {
	out, lo, hi := p.va.Proxy, p.levels[0], p.levels[len(p.levels)-1]
	out.Profile = p.va.Slabs[0].Regions[0]
	out.SectionDelta = max(out.SectionDelta, p.vb.Proxy.SectionDelta)
	out.Z0, out.Z0Delta, out.Z0Denoted = lo.Held, lo.Delta, lo.Denotation()
	out.Z1, out.Z1Delta, out.Z1Denoted = hi.Held, hi.Delta, hi.Denotation()
	out.Walks = nil
	return out
}

// oneSection reports whether every slab of both operands records the same
// region, outer loop and holes in the same order.
func oneSection(budget *proofbound.WorkBudget, va, vb stackedunion.Operand) (bool, error) {
	first := va.Slabs[0].Regions[0]
	for _, slab := range append(append([]stackedrecord.Slab{}, va.Slabs...), vb.Slabs...) {
		if len(slab.Regions) != 1 {
			return false, nil
		}
		region := slab.Regions[0]
		if len(region.Holes) != len(first.Holes) {
			return false, nil
		}
		same, err := momentinput.ExactLoopEqual(budget, first.Outer, region.Outer)
		if err != nil || !same {
			return false, err
		}
		for i, hole := range region.Holes {
			same, err = momentinput.ExactLoopEqual(budget, first.Holes[i], hole)
			if err != nil || !same {
				return false, err
			}
		}
	}
	return true, nil
}

// CupStack reads a cup as the stacked record it stores: a floor slab under the
// wall bands (modify-design Part R §9.1). A cup whose offset section is
// displaced stays a cup, which no Union or Cut reads: the stacked record charges
// no displacement to one loop alone.
func CupStack(payload topo.Payload) topo.Payload {
	if cup, ok := payload.(cupwall.Payload); ok && cup.OffsetDelta == 0 {
		return cup.Stack
	}
	return payload
}

// CupCutTarget is the stacked record a Cut reads a cup as (CupStack), where the
// tool's one loop is proven clear of every loop of that record; otherwise it is
// the payload itself. A tool that touches the cup's outline in plan would leave
// a face whose loops touch, which no mesh of the record can state, so such a
// pair stays on the routes it had.
func CupCutTarget(ctx context.Context, a, b topo.Payload) (topo.Payload, error) {
	stack, ok := CupStack(a).(stackedrecord.Payload)
	tool, isPrism := b.(prismrecord.Payload)
	if _, isCup := a.(cupwall.Payload); !isCup || !ok || !isPrism || len(tool.Profile.Holes) != 0 {
		return a, nil
	}
	budget := proofbound.NewWorkBudget(ctx)
	reexpress, err := prismcells.NewReexpression(stack.OuterPrism().PlacementOperand(), tool.PlacementOperand())
	if err != nil {
		return nil, err
	}
	section, displaced, ok, err := prismcells.RestatedOuter(ctx, budget, tool.Profile.Outer, reexpress)
	if prismcells.TrialDeclined(err) {
		return a, budget.Err()
	}
	if err != nil || !ok {
		return a, err
	}
	displaced = proofbound.AbsSumUpper(displaced, tool.SectionDelta, stack.SectionDelta)
	var loops []sectionrecord.LoopRecord
	for _, slab := range stack.Slabs {
		for _, region := range slab.Regions {
			loops = append(append(loops, region.Outer), region.Holes...)
		}
	}
	clears, err := prismcells.LoopClear(budget, section, loops, displaced)
	if prismcells.TrialDeclined(err) {
		return a, budget.Err()
	}
	if err != nil || !clears {
		return a, err
	}
	return stack, nil
}
