package chamferarea

import (
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// rounded is a solid whose section at each height is one convex polygon, core, grown by a radius. knots are heights,
// strictly rising, each with the radius there, which is linear between them.
type rounded struct {
	frame       r3.Frame
	core, knots []point
}

// ApplyUnion reads the area of the Union of a and b that built body, a mesh Boolean that shifted no operand, where both
// grow one core, and gives body that area where it is tighter (agent-docs/evaluator-design.md §9 "Area of coaxial rounded
// prisms"). Any other pair leaves body as it was.
func ApplyUnion(a, b, body *topo.Body) {
	x, okX := roundedOf(a)
	y, okY := roundedOf(b)
	if okX && okY && x.frame.U() == y.frame.U() && x.frame.V() == y.frame.V() && slices.EqualFunc(x.core, y.core, samePoint) {
		if area, ok := x.union(y); ok {
			tighten(body, area)
		}
	}
}

func samePoint(p, q point) bool { return p[0].Cmp(q[0]) == 0 && p[1].Cmp(q[1]) == 0 }

func add(a, b *big.Rat) *big.Rat { return new(big.Rat).Add(a, b) }

// roundedOf reads b where it is exactly the extrusion on record, its outline plain or chamfered all round at either end.
func roundedOf(b *topo.Body) (rounded, bool) {
	var p prismrecord.Payload
	var ends [2]capblend.Setback
	plain := true
	switch from := b.Payload.(type) {
	case prismrecord.Payload:
		p = from
	case capblend.Payload:
		plain = from.PlainChamfer() && !from.ConeCorners
		p = from.PrismLike(from.Z0, from.Z1)
		p.Profile, p.Z1Denoted = from.Profile, from.Z1Denoted
		for i, loops := range [2]map[int]bool{from.StartLoops, from.EndLoops} {
			if loops[0] {
				ends[i] = [2]capblend.Setback{from.Start, from.End}[i]
			}
		}
	}
	if !plain || !b.Solid || b.Kind != topo.BodySolid || !exactSweep(p) || len(p.Profile.Holes) != 0 {
		return rounded{}, false
	}
	origin := proof.DyVec(p.Frame.Origin())
	along := func(v r3.Vec) *big.Rat { return proof.DvDot(origin, proof.DyVec(v)).Rat() }
	core, r, ok := coreOf(p.Profile.Outer, point{along(p.Frame.U()), along(p.Frame.V())})
	if !ok {
		return rounded{}, false
	}
	var at [2][2]point // of each end: its face, and where its chamfer leaves the wall
	for i, z := range [2]*big.Rat{p.DenotedZ0(), p.DenotedZ1()} {
		across, down := proof.FloatRat(ends[i].Dc), proof.FloatRat(ends[i].Ds)
		if ends[i].DcDelta != 0 || ends[i].DsDelta != 0 || across == nil || down == nil {
			return rounded{}, false
		}
		if i == 1 {
			down.Neg(down)
		}
		z = add(z, along(p.Frame.N()))
		at[i] = [2]point{{z, new(big.Rat).Sub(r, across)}, {add(z, down), r}}
	}
	knots := slices.CompactFunc([]point{at[0][0], at[0][1], at[1][1], at[1][0]}, samePoint)
	for i, k := range knots {
		if k[1].Sign() <= 0 || i > 0 && k[0].Cmp(knots[i-1][0]) <= 0 {
			return rounded{}, false
		}
	}
	return rounded{p.Frame, core, knots}, true
}

// coreOf reads loop, moved by shift, as a convex polygon grown by a radius: whole arcs of that radius and whole lines in
// turn, each line beside the side between the centres of the arcs at its ends. A recorded outline does not cross itself,
// so where every corner turns left the polygon is convex.
func coreOf(loop sectionrecord.LoopRecord, shift point) ([]point, *big.Rat, bool) {
	var core []point
	segs := slices.Clone(loop.Segments)
	if len(segs) < 6 || len(segs)%2 != 0 || len(segs) > loopLimit {
		return nil, nil, false
	}
	if _, line := segs[0].(sectionrecord.LineSeg); line {
		segs = append(segs[1:], segs[0])
	}
	r2 := new(big.Rat)
	for i := 0; i < len(segs); i += 2 {
		arc, isArc := segs[i].(sectionrecord.ArcSeg)
		line, isLine := segs[i+1].(sectionrecord.LineSeg)
		next, nextArc := segs[(i+2)%len(segs)].(sectionrecord.ArcSeg)
		if !isArc || !isLine || !nextArc || arc.TStart != 0 || arc.TEnd != 1 || line.TStart != 0 || line.TEnd != 1 {
			return nil, nil, false
		}
		var at [5]point
		for k, q := range [5]sectionrecord.Point2{arc.Center, arc.Start, arc.End, next.Center, next.Start} {
			at[k] = point{proof.MustDyOf(q.U).Rat(), proof.MustDyOf(q.V).Rat()}
		}
		in, out, side := sub(at[1], at[0]), sub(at[2], at[0]), sub(at[3], at[0])
		// The next arc starts at the same offset from its centre as this one ends, so every arc has the radius of the first,
		// and turns from one side's direction to the next one's.
		if line.Start != arc.End || line.End != next.Start || dot(in, in).Cmp(dot(out, out)) != 0 || cross(in, out).Sign() <= 0 ||
			!samePoint(sub(at[4], at[2]), side) || dot(out, side).Sign() != 0 || cross(side, out).Sign() >= 0 {
			return nil, nil, false
		}
		core, r2 = append(core, point{add(at[0][0], shift[0]), add(at[0][1], shift[1])}), dot(in, in)
	}
	r := new(big.Rat).SetFrac(new(big.Int).Sqrt(r2.Num()), new(big.Int).Sqrt(r2.Denom()))
	return core, r, r.Sign() > 0 && square(r).Cmp(r2) == 0
}

// between is the point at height z of the line through p and q.
func between(p, q point, z *big.Rat) point {
	d := sub(q, p)
	t := new(big.Rat).Quo(new(big.Rat).Sub(z, p[0]), d[0])
	return point{z, t.Add(t.Mul(t, d[1]), p[1])}
}

// union is the area of s and o together, whose cores are one. ok is false where a gap parts them.
func (s rounded) union(o rounded) (proofbound.RatInterval, bool) {
	length, twice := proofbound.PointInterval(new(big.Rat)), new(big.Rat)
	for i, p := range s.core {
		q := s.core[(i+1)%len(s.core)]
		d := sub(q, p)
		side, _ := proofbound.SqrtFixed(dot(d, d))
		length, twice = proofbound.IntervalAdd(length, side), twice.Add(twice, cross(p, q))
	}
	area := proofbound.PointInterval(twice) // both end faces' cores
	// put adds to area what the outline from radius r to radius q sweeps along a line of the given length.
	put := func(r, q *big.Rat, run proofbound.RatInterval) {
		around := proofbound.IntervalAdd(length, proofbound.IntervalScale(pi(), add(r, q)))
		area = proofbound.IntervalAdd(area, proofbound.IntervalMul(around, run))
	}
	at := new(big.Rat) // the radius below the level read
	var span func(lo, hi *big.Rat) bool
	span = func(lo, hi *big.Rat) bool {
		var ends [][2]point
		for _, knots := range [2][]point{s.knots, o.knots} {
			for k := 1; k < len(knots); k++ {
				if p, q := knots[k-1], knots[k]; p[0].Cmp(lo) <= 0 && q[0].Cmp(hi) >= 0 {
					ends = append(ends, [2]point{between(p, q, lo), between(p, q, hi)})
				}
			}
		}
		if len(ends) == 0 {
			return false
		}
		top := ends[0]
		if len(ends) == 2 {
			d0, d1 := sub(ends[1][0], top[0])[1], sub(ends[1][1], top[1])[1]
			if d0.Sign()*d1.Sign() < 0 {
				meet := between(point{d0, lo}, point{d1, hi}, new(big.Rat))[1]
				return span(lo, meet) && span(meet, hi)
			}
			if d0.Sign() > 0 || d1.Sign() > 0 {
				top = ends[1]
			}
		}
		step, rise := new(big.Rat).Sub(top[0][1], at), sub(top[1], top[0])
		slant, _ := proofbound.SqrtFixed(dot(rise, rise))
		put(at, top[0][1], proofbound.PointInterval(step.Abs(step))) // a flat ledge, or the low end face
		put(top[0][1], top[1][1], slant)
		at = top[1][1]
		return true
	}
	levels := slices.SortedFunc(slices.Values(slices.Concat(s.knots, o.knots)), func(p, q point) int { return p[0].Cmp(q[0]) })
	for i := 1; i < len(levels); i++ {
		if lo, hi := levels[i-1][0], levels[i][0]; lo.Cmp(hi) < 0 && !span(lo, hi) {
			return area, false
		}
	}
	put(at, new(big.Rat), proofbound.PointInterval(at)) // the high end face
	return area, true
}
