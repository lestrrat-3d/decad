package prismcells

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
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
	} else if free, err := reach.clearOfLines(budget, target.Profile.Outer); err != nil || !free {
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
		free, err := reach.clearOfLines(budget, loop)
		if err != nil || !free {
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
	// Only the geometry: the target's blend markers index its holes in their old order.
	result := prismrecord.Payload{
		Profile: momentinput.Profile{Outer: target.Profile.Outer, Holes: append(kept, hole)},
		Frame:   target.Frame, Xform: target.Xform,
		Z0: target.Z0, Z1: target.Z1, Z0Delta: target.Z0Delta, Z1Delta: target.Z1Delta,
		Z0Denoted: target.Z0Denoted, Z1Denoted: target.Z1Denoted,
	}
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

// everyLine reports whether loop holds whole lines only, each ending where the next one starts, and ok accepts the ends of
// each, taken from d's centre. Where two ends differ, the prism denotes the corner their lines cross at, which lies off
// both recorded ends.
func (d exactDisc) everyLine(budget *proofbound.WorkBudget, loop LoopRecord, ok func(au, av, bu, bv *big.Rat) bool) (bool, error) {
	ends := make([][2]*freeform.RatPoint, len(loop.Segments))
	for i, seg := range loop.Segments {
		if err := budget.Step(); err != nil {
			return false, err
		}
		line, straight := seg.(LineSeg)
		if !straight || !WholeSegmentRange(line.TStart, line.TEnd) {
			return false, nil
		}
		from, to := momentinput.ExactLineEnds(line)
		if from == nil || to == nil {
			return false, nil
		}
		ends[i] = [2]*freeform.RatPoint{from, to}
	}
	for i, e := range ends {
		next := ends[(i+1)%len(ends)][0]
		if e[1].U.Cmp(next.U) != 0 || e[1].V.Cmp(next.V) != 0 ||
			!ok(new(big.Rat).Sub(e[0].U, d.u), new(big.Rat).Sub(e[0].V, d.v), new(big.Rat).Sub(e[1].U, d.u), new(big.Rat).Sub(e[1].V, d.v)) {
			return false, nil
		}
	}
	return len(ends) > 0, nil
}

func sqLength(u, v *big.Rat) *big.Rat {
	return new(big.Rat).Add(new(big.Rat).Mul(u, u), new(big.Rat).Mul(v, v))
}
