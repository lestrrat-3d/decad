package prismcells

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// widenedGap is how far in mm the tool must stay from the outline and every hole it leaves, so that no result has a
// wall too thin to mesh. It only rejects.
const widenedGap = 1.0 / (1 << 20)

// widenedCut is the Cut where a round tool takes the place of holes of the target (agent-docs/prism-boolean-design.md
// §4.2, "Widened hole"): the tool's circle strictly holds at least one hole and clears the outline and every other
// hole by widenedGap, all compared exactly on the recorded numbers. It asks no sketch scene, which cannot tell apart two circles
// that lie within its tolerance of each other. It answers false, never an error of its own, where that is not proven.
func widenedCut(budget *proofbound.WorkBudget, target, tool prismrecord.Payload, reexpress *Reexpression) (prismrecord.Payload, bool, error) {
	circle, round := wholeCircleLoop(tool.Profile.Outer)
	if !round || len(tool.Profile.Holes) != 0 || len(target.Profile.Holes) == 0 || !reexpress.Identity ||
		reexpress.Reflected || target.SectionDelta != 0 || tool.SectionDelta != 0 {
		return prismrecord.Payload{}, false, nil
	}
	disc, ok := discOf(circle)
	if !ok {
		return prismrecord.Payload{}, false, nil
	}
	if err := budget.Step(); err != nil {
		return prismrecord.Payload{}, false, err
	}
	reach := exactDisc{u: disc.u, v: disc.v, r: new(big.Rat).Add(disc.r, proof.FloatRat(widenedGap))}
	// The outline clears the disc, so the disc lies wholly inside it or wholly outside it. A held hole puts it inside.
	if outer, ok := wholeCircleLoop(target.Profile.Outer); ok {
		out, ok := discOf(outer)
		if !ok || !out.holds(reach) {
			return prismrecord.Payload{}, false, nil
		}
	} else if clear, err := reach.clearOfLines(budget, target.Profile.Outer); err != nil || !clear {
		return prismrecord.Payload{}, false, err
	}
	var kept []LoopRecord
	for _, loop := range target.Profile.Holes {
		if err := budget.Step(); err != nil {
			return prismrecord.Payload{}, false, err
		}
		if c, ok := wholeCircleLoop(loop); ok {
			hole, ok := discOf(c)
			switch {
			case !ok:
				return prismrecord.Payload{}, false, nil
			case disc.holds(hole):
			case reach.apart(hole):
				kept = append(kept, loop)
			default:
				return prismrecord.Payload{}, false, nil
			}
			continue
		}
		inside, err := disc.holdsLines(budget, loop)
		if err != nil {
			return prismrecord.Payload{}, false, err
		}
		if inside {
			continue
		}
		clear, err := reach.clearOfLines(budget, loop)
		if err != nil || !clear {
			return prismrecord.Payload{}, false, err
		}
		kept = append(kept, loop)
	}
	if len(kept) == len(target.Profile.Holes) {
		return prismrecord.Payload{}, false, nil
	}
	hole, err := offset2d.ReverseLoopRecordBudget(budget, tool.Profile.Outer)
	if err != nil {
		return prismrecord.Payload{}, false, err
	}
	result := target
	result.Profile.Holes = append(kept, hole)
	if result.ExactCarriers, err = prismrecord.ListExactCarriers(budget, result, target); err != nil {
		return prismrecord.Payload{}, false, err
	}
	return result, true, nil
}

// exactDisc is a recorded circle read as rationals.
type exactDisc struct{ u, v, r *big.Rat }

func discOf(c CircleSeg) (exactDisc, bool) {
	d := exactDisc{u: proof.FloatRat(c.Center.U), v: proof.FloatRat(c.Center.V), r: proof.FloatRat(c.Radius.Base())}
	return d, d.u != nil && d.v != nil && d.r != nil && d.r.Sign() > 0
}

// holds reports whether d holds o strictly inside: the radius of d is larger than that of o plus their centre distance.
func (d exactDisc) holds(o exactDisc) bool {
	slack := new(big.Rat).Sub(d.r, o.r)
	return slack.Sign() > 0 && sqLength(new(big.Rat).Sub(o.u, d.u), new(big.Rat).Sub(o.v, d.v)).Cmp(slack.Mul(slack, slack)) < 0
}

// apart reports whether the two closed discs share no point.
func (d exactDisc) apart(o exactDisc) bool {
	reach := new(big.Rat).Add(d.r, o.r)
	return sqLength(new(big.Rat).Sub(o.u, d.u), new(big.Rat).Sub(o.v, d.v)).Cmp(reach.Mul(reach, reach)) > 0
}

// holdsLines reports whether every segment of loop is a whole line with both ends strictly inside d. The disc is convex,
// so it then holds the loop.
func (d exactDisc) holdsLines(budget *proofbound.WorkBudget, loop LoopRecord) (bool, error) {
	limit := new(big.Rat).Mul(d.r, d.r)
	return d.everyLine(budget, loop, func(au, av, bu, bv *big.Rat) bool {
		return sqLength(au, av).Cmp(limit) < 0 && sqLength(bu, bv).Cmp(limit) < 0
	})
}

// clearOfLines reports whether every segment of loop is a whole line that no point of the closed disc lies on.
func (d exactDisc) clearOfLines(budget *proofbound.WorkBudget, loop LoopRecord) (bool, error) {
	limit := new(big.Rat).Mul(d.r, d.r)
	return d.everyLine(budget, loop, func(au, av, bu, bv *big.Rat) bool {
		du, dv := new(big.Rat).Sub(bu, au), new(big.Rat).Sub(bv, av)
		along := new(big.Rat).Add(new(big.Rat).Mul(au, du), new(big.Rat).Mul(av, dv))
		along.Neg(along) // the centre's parameter on the line, times the squared length
		long := sqLength(du, dv)
		switch {
		case along.Sign() <= 0:
			return sqLength(au, av).Cmp(limit) > 0
		case along.Cmp(long) >= 0:
			return sqLength(bu, bv).Cmp(limit) > 0
		}
		cross := new(big.Rat).Sub(new(big.Rat).Mul(au, dv), new(big.Rat).Mul(av, du))
		return cross.Mul(cross, cross).Cmp(long.Mul(long, limit)) > 0
	})
}

// everyLine reports whether loop holds whole lines only and ok accepts the ends of each, taken from d's centre.
func (d exactDisc) everyLine(budget *proofbound.WorkBudget, loop LoopRecord, ok func(au, av, bu, bv *big.Rat) bool) (bool, error) {
	for _, seg := range loop.Segments {
		if err := budget.Step(); err != nil {
			return false, err
		}
		line, straight := seg.(LineSeg)
		if !straight || !WholeSegmentRange(line.TStart, line.TEnd) {
			return false, nil
		}
		au, av := proof.FloatRat(line.Start.U), proof.FloatRat(line.Start.V)
		bu, bv := proof.FloatRat(line.End.U), proof.FloatRat(line.End.V)
		if au == nil || av == nil || bu == nil || bv == nil || !ok(au.Sub(au, d.u), av.Sub(av, d.v), bu.Sub(bu, d.u), bv.Sub(bv, d.v)) {
			return false, nil
		}
	}
	return len(loop.Segments) > 0, nil
}

func sqLength(u, v *big.Rat) *big.Rat {
	return new(big.Rat).Add(new(big.Rat).Mul(u, u), new(big.Rat).Mul(v, v))
}
