package stackedunion

import (
	"context"
	"math"
	"math/big"
	"reflect"

	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

// JoinClearHoles joins a prism with holes to a hole-free operand whose section
// stays clear of every hole (agent-docs/prism-boolean-design.md Part G §3 "Holes
// that stay clear"). With F the prism without its holes and H the hole prisms,
// A = F minus H, and B shares no point with H, so A ∪ B = (F ∪ B) minus H: the
// stacked join of F and B, with A's holes put back in every slab A reaches.
//
// It only misses: a stacked or brep operand, holes on b, a displaced section, a
// join the stacked record does not state, a hole whose box is not apart from b's,
// and every refusal met on the way leave the pair to the routes after it.
func JoinClearHoles(ctx context.Context, budget *proofbound.WorkBudget, va, vb Operand,
	reexpress *prismReexpression, levels []stackedrecord.UnionLevel, shift *big.Rat) (topo.Payload, bool, error) {
	if len(va.Slabs) != 1 || len(va.Slabs[0].Regions) != 1 || len(va.Slabs[0].Regions[0].Holes) == 0 {
		return nil, false, nil
	}
	return joinClear(ctx, budget, va, vb, reexpress, levels, shift)
}

// JoinClearCavity is JoinClearHoles for a stacked a that encloses a cavity
// (Part G §3 "Holes that stay clear"): its slabs hold one region each, all
// round one outer loop, so F is the prism of that outer over a's whole interval
// and H the hole prisms of every slab. It misses where JoinClearHoles does, and
// where a's holes change across a level that also changes the joined outer.
func JoinClearCavity(ctx context.Context, budget *proofbound.WorkBudget, va, vb Operand,
	reexpress *prismReexpression, levels []stackedrecord.UnionLevel, shift *big.Rat) (topo.Payload, bool, error) {
	for _, slab := range va.Slabs {
		if len(slab.Regions) != 1 || !reflect.DeepEqual(slab.Regions[0].Outer, va.Slabs[0].Regions[0].Outer) {
			return nil, false, nil
		}
	}
	return joinClear(ctx, budget, va, vb, reexpress, levels, shift)
}

// joinClear is the join of JoinClearHoles over an a whose slabs share one outer.
func joinClear(ctx context.Context, budget *proofbound.WorkBudget, va, vb Operand,
	reexpress *prismReexpression, levels []stackedrecord.UnionLevel, shift *big.Rat) (topo.Payload, bool, error) {
	if va.Brep || vb.Brep || va.Proxy.SectionDelta != 0 || vb.Proxy.SectionDelta != 0 || va.Proxy.Rounded != nil {
		return nil, false, nil
	}
	for _, slab := range vb.Slabs {
		if len(slab.Regions) != 1 || len(slab.Regions[0].Holes) != 0 {
			return nil, false, nil
		}
	}
	filled := va
	last := va.Slabs[len(va.Slabs)-1]
	filled.Slabs = []stackedrecord.Slab{va.Slabs[0]}
	filled.Slabs[0].Regions = []profileRecord{{Outer: va.Slabs[0].Regions[0].Outer}}
	filled.Slabs[0].Z1, filled.Slabs[0].Z1Delta, filled.Slabs[0].Z1Denoted = last.Z1, last.Z1Delta, last.Z1Denoted
	// The routes after a miss read reexpress with no charge of this trial.
	own := *reexpress
	st := newUnionState(budget, filled, vb, &own)
	reach, ok := unionReach(filled, vb, levels, shift)
	slabs, within := unionReach(va, vb, levels, shift)
	if !ok || !within {
		return nil, false, nil
	}
	var other box
	for ib := range vb.Slabs {
		region, ok, err := st.bRegion(ctx, ib)
		if err != nil || !ok {
			return nil, false, missOf(budget, err)
		}
		if !other.add(budget, region.Outer) {
			return nil, false, budget.Err()
		}
	}
	for _, slab := range va.Slabs {
		for _, hole := range slab.Regions[0].Holes {
			var around box
			if !around.add(budget, hole) {
				return nil, false, budget.Err()
			}
			if !around.apart(other) {
				return nil, false, nil
			}
		}
	}
	sp, state, err := st.stacked(ctx, levels, reach)
	if err != nil || state != stackBuilt {
		return nil, false, missOf(budget, err)
	}
	// A zero displacement makes every record of the join the exact section it
	// states, b's records in a's frame among them. Reading those can charge the
	// displacement, so this check follows them.
	if st.sectionDelta() != 0 {
		return nil, false, nil
	}
	// The holes of the slab of a that reaches result slab k.
	holesAt := func(k int) []sectionrecord.LoopRecord {
		if slabs[k][0] < 0 {
			return nil
		}
		return va.Slabs[slabs[k][0]].Regions[0].Holes
	}
	for k := range sp.Slabs {
		if len(holesAt(k)) == 0 {
			continue
		}
		region := &sp.Slabs[k].Regions[0]
		region.Holes = append([]sectionrecord.LoopRecord(nil), holesAt(k)...)
		if err := prismcells.AuditMergeSection(budget, prismrecord.Payload{Profile: *region}, *region); err != nil {
			return nil, false, missOf(budget, err)
		}
	}
	for k := range sp.Interfaces {
		lower, upper := sp.Slabs[k].Regions[0], sp.Slabs[k+1].Regions[0]
		boundary := &sp.Interfaces[k]
		if slabs[k][0] >= 0 && slabs[k+1][0] >= 0 {
			// Both slabs are a's. A hole both record passes the interface as a
			// wall column; one only one side records ends on the other side.
			lowerOnly, upperOnly := stackedrecord.ExclusiveHoles(
				profileRecord{Holes: holesAt(k)}, profileRecord{Holes: holesAt(k + 1)})
			if len(lowerOnly) == 0 && len(upperOnly) == 0 {
				continue
			}
			if len(lowerOnly) != 0 && len(upperOnly) != 0 ||
				len(boundary.LowerExposed) != 0 || len(boundary.UpperExposed) != 0 {
				return nil, false, nil
			}
			if boundary.LowerExposed, err = stackedrecord.Exposed(ctx, upperOnly); err == nil {
				boundary.UpperExposed, err = stackedrecord.Exposed(ctx, lowerOnly)
			}
			if err != nil {
				return nil, false, missOf(budget, err)
			}
			continue
		}
		if len(holesAt(k)) == 0 && len(holesAt(k+1)) == 0 {
			continue
		}
		// The holes end here, on the exposed patch of the side that holds them.
		switch {
		case slabs[k][0] >= 0 && len(boundary.LowerExposed) == 1 && len(boundary.UpperExposed) == 0:
			boundary.LowerExposed, err = stackedrecord.UnionExposed(ctx, lower, upper)
		case slabs[k+1][0] >= 0 && len(boundary.UpperExposed) == 1 && len(boundary.LowerExposed) == 0:
			boundary.UpperExposed, err = stackedrecord.UnionExposed(ctx, upper, lower)
		default:
			return nil, false, nil
		}
		if err != nil {
			return nil, false, missOf(budget, err)
		}
	}
	if err := stackedrecord.Falsify(ctx, stackedrecord.Record{Slabs: sp.Slabs, Interfaces: sp.Interfaces}); err != nil {
		return nil, false, missOf(budget, err)
	}
	return sp, true, nil
}

// missOf turns a refusal met on the way, such as a scene over the arrangement
// cap, into a miss: the routes after this one may still take the pair. A
// cancellation and any other error stay errors.
func missOf(budget *proofbound.WorkBudget, err error) error {
	if prismcells.TrialDeclined(err) {
		return budget.Err()
	}
	return err
}

// box is an exact enclosure of loops in one plane: every point of them lies
// within [lo, hi] on both axes.
type box struct {
	lo, hi [2]*big.Rat
}

// include widens the box to the square of half-width reach round (u, v).
func (b *box) include(u, v, reach *big.Rat) {
	for axis, at := range [2]*big.Rat{u, v} {
		lo, hi := new(big.Rat).Sub(at, reach), new(big.Rat).Add(at, reach)
		if b.lo[axis] == nil || lo.Cmp(b.lo[axis]) < 0 {
			b.lo[axis] = lo
		}
		if b.hi[axis] == nil || hi.Cmp(b.hi[axis]) > 0 {
			b.hi[axis] = hi
		}
	}
}

// add encloses a loop of lines, circles and arcs; a circle or arc counts as its
// whole disc. It reports false for any other segment, a value that is no finite
// float, and a spent budget. Each segment is one budget step.
func (b *box) add(budget *proofbound.WorkBudget, loop sectionrecord.LoopRecord) bool {
	zero := new(big.Rat)
	point := func(p sectionrecord.Point2) (u, v *big.Rat, ok bool) {
		u, v = proof.FloatRat(p.U), proof.FloatRat(p.V)
		return u, v, u != nil && v != nil
	}
	for _, segment := range loop.Segments {
		if budget.Step() != nil {
			return false
		}
		switch s := segment.(type) {
		case sectionrecord.LineSeg:
			for _, p := range []sectionrecord.Point2{s.Start, s.End} {
				u, v, ok := point(p)
				if !ok {
					return false
				}
				b.include(u, v, zero)
			}
		case sectionrecord.CircleSeg:
			u, v, ok := point(s.Center)
			r, err := s.Radius.In(units.Millimeter)
			// One float up covers a radius the unit reading rounded down.
			reach := proof.FloatRat(math.Nextafter(r, math.Inf(1)))
			if !ok || err != nil || reach == nil || !(r > 0) {
				return false
			}
			b.include(u, v, reach)
		case sectionrecord.ArcSeg:
			u, v, ok := point(s.Center)
			su, sv, okStart := point(s.Start)
			if !ok || !okStart {
				return false
			}
			// The radius is the start's distance from the centre: take a float
			// whose exact square is at least that distance's.
			du, dv := su.Sub(su, u), sv.Sub(sv, v)
			square := du.Add(du.Mul(du, du), dv.Mul(dv, dv))
			approx, _ := square.Float64()
			r := math.Sqrt(approx)
			reach := proof.FloatRat(r)
			for tries := 0; reach != nil && new(big.Rat).Mul(reach, reach).Cmp(square) < 0; tries++ {
				if tries == 4 {
					return false
				}
				r = math.Nextafter(r, math.Inf(1))
				reach = proof.FloatRat(r)
			}
			if reach == nil {
				return false
			}
			b.include(u, v, reach)
		default:
			return false
		}
	}
	return b.lo[0] != nil
}

// apart reports whether the two boxes share no point.
func (b box) apart(other box) bool {
	if b.lo[0] == nil || other.lo[0] == nil {
		return false
	}
	for axis := range 2 {
		if b.hi[axis].Cmp(other.lo[axis]) < 0 || other.hi[axis].Cmp(b.lo[axis]) < 0 {
			return true
		}
	}
	return false
}
