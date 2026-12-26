package offset2d

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/capcontour"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// This file offsets a section inward by a wall at least as thick as one of its
// convex rounds (agent-docs/modify-design.md §7, the swallowed round). The
// round leaves no feature on the offset: its two straight neighbours meet in
// the sharp corner their own offsets make. Every other lost feature stays
// ErrDrop.

// WallProfile is OffsetProfile for a shell's wall. Inward (s = +1) it leaves
// out each round SwallowRounds proves swallowed.
func WallProfile(budget *proofbound.WorkBudget, profile momentinput.Profile, s, t, tol float64) (momentinput.Profile, error) {
	loops, err := wallLoops(budget, profile, s, t, 0, tol)
	if err != nil {
		return momentinput.Profile{}, err
	}
	out := make([]sectionrecord.LoopRecord, len(loops))
	for i, walks := range loops {
		segs, err := BuildLoop(budget, walks, s, t, tol)
		if err != nil {
			return momentinput.Profile{}, InLoop(err, i)
		}
		out[i] = sectionrecord.LoopRecord{Segments: segs}
	}
	return momentinput.Profile{Outer: out[0], Holes: out[1:]}, nil
}

// WallSectionDelta is OffsetSectionDelta for the section WallProfile records.
// It proves each swallowed round again over every thickness within tDelta of t.
func WallSectionDelta(budget *proofbound.WorkBudget, profile momentinput.Profile, s, t, tDelta, tol float64) (float64, error) {
	amount, err := OffsetAmount(s, t, tDelta)
	if err != nil {
		return 0, err
	}
	loops, err := wallLoops(budget, profile, s, t, tDelta, tol)
	if err != nil {
		return 0, err
	}
	return SectionDeltaFromWalks(budget, loops, s, t, amount, tol)
}

func wallLoops(budget *proofbound.WorkBudget, profile momentinput.Profile, s, t, tDelta, tol float64) ([][]survey2d.SideWalk, error) {
	if err := survey2d.WallBudgetErr(budget); err != nil {
		return nil, err
	}
	loops, err := ProfileCornerLoopsBudget(budget, profile)
	if err != nil {
		return nil, err
	}
	out := make([][]survey2d.SideWalk, len(loops))
	for i, loop := range loops {
		if out[i], err = SwallowRounds(budget, loop.Walks, true, s, t, tDelta, tol); err != nil {
			return nil, err
		}
	}
	return out, nil
}

// SwallowRounds returns walks without the convex rounds an inward wall of
// thickness t swallows, for every thickness within tDelta of t. closed says the
// last walk meets the first; the two end walks of an open chain keep their
// place, because a round there has a neighbour the shell does not keep. Only a
// circular walk whose offset radius collapses is a candidate. A candidate
// roundSwallowed does not prove is ErrDrop. The straight neighbours keep their
// own records, so the corner they now meet in is CornerJoin's miter and its
// displacement is cornerReach's.
func SwallowRounds(budget *proofbound.WorkBudget, walks []survey2d.SideWalk, closed bool, s, t, tDelta, tol float64) ([]survey2d.SideWalk, error) {
	n := len(walks)
	var amount proofbound.RatInterval
	drop := map[int]struct{}{}
	for i, w := range walks {
		if err := survey2d.WallBudgetStep(budget); err != nil {
			return nil, err
		}
		if !w.IsCircular() {
			continue
		}
		if _, ok := OffsetRadius(w, s, t, tol); ok {
			continue
		}
		if s < 0 || n < 3 || (!closed && (i == 0 || i == n-1)) {
			return nil, ErrDrop
		}
		if len(drop) == 0 {
			var err error
			if amount, err = OffsetAmount(s, t, tDelta); err != nil {
				return nil, err
			}
		}
		if !roundSwallowed(walks[(i+n-1)%n], w, walks[(i+1)%n], s, t, amount, tol) {
			return nil, ErrDrop
		}
		drop[i] = struct{}{}
	}
	if len(drop) == 0 {
		return walks, nil
	}
	out := make([]survey2d.SideWalk, 0, n-len(drop))
	for i, w := range walks {
		if _, ok := drop[i]; !ok {
			out = append(out, w)
		}
	}
	return out, nil
}

// roundSwallowed proves that leaving out the round w between the straight walks
// prev and next does not change the region at least t from the boundary, for
// every t the amount holds.
//
// Let q be the point where the two walls' offset lines meet and W the wedge
// between those lines, the points at least t from both. The proof has three
// parts. It holds the round as c + ρû, where û lies between the directions û1
// and û2 of its two ends and ρ between their distances from the centre c.
//
//   - Every point of the round lies in the normal cone of W at q, so q is the
//     point of W nearest to it: (a − q)·d ≤ 0 along each side d of W.
//   - Every point of the round is at least t from q. With v = q − c,
//     |a − q|² = |v|² + ρ² − 2ρ v·û, and v·û is at most the larger of v·û1 and
//     v·û2 where both are at most zero.
//   - Each wall runs on for at least 2t past the round, so a disc of radius t
//     that reaches the round cannot pass the wall's far end.
//
// All three are read over rational intervals. A test the intervals leave open
// answers false.
func roundSwallowed(prev, w, next survey2d.SideWalk, s, t float64, amount proofbound.RatInterval, tol float64) bool {
	if !prev.IsLine() || !next.IsLine() || w.Closed || w.Th1 <= w.Th0 || amount.Lo.Sign() <= 0 {
		return false
	}
	for _, pair := range [][2]survey2d.SideWalk{{prev, w}, {w, next}} {
		if j, err := CornerJoin(pair[0], pair[1], s, t, tol); err != nil || !j.G1 {
			return false
		}
	}
	lineA, okA := capcontour.OffsetCarrierEnclosure(prev, amount)
	lineB, okB := capcontour.OffsetCarrierEnclosure(next, amount)
	c, okC := capcontour.ExactPoint(w.CU, w.CV)
	if !okA || !okB || !okC || ivCross(lineA.Dir, lineB.Dir).Lo.Sign() <= 0 {
		return false
	}
	cands, ok := capcontour.Intersect(lineA, lineB)
	if !ok || len(cands) != 1 {
		return false
	}
	q := cands[0]

	e1, ok1 := roundEnd(prev.EndU, prev.EndV, prev.EndBound, w.StartU, w.StartV, w.StartBound)
	e2, ok2 := roundEnd(next.StartU, next.StartV, next.StartBound, w.EndU, w.EndV, w.EndBound)
	f1, ok3 := capcontour.WalkPointEnclosure(prev.StartU, prev.StartV, prev.StartBound)
	f2, ok4 := capcontour.WalkPointEnclosure(next.EndU, next.EndV, next.EndBound)
	if !ok1 || !ok2 || !ok3 || !ok4 {
		return false
	}
	twice := new(big.Rat).Add(amount.Hi, amount.Hi)
	reach := new(big.Rat).Mul(twice, twice)
	if ivNorm2(ivSub(f1, e1)).Lo.Cmp(reach) < 0 || ivNorm2(ivSub(f2, e2)).Lo.Cmp(reach) < 0 {
		return false
	}

	w1, w2 := ivSub(e1, c), ivSub(e2, c)
	r1, ok1 := proofbound.IntervalSqrt(ivNorm2(w1))
	r2, ok2 := proofbound.IntervalSqrt(ivNorm2(w2))
	if !ok1 || !ok2 || r1.Lo.Sign() <= 0 || r2.Lo.Sign() <= 0 {
		return false
	}
	u1, ok1 := ivOver(w1, r1)
	u2, ok2 := ivOver(w2, r2)
	if !ok1 || !ok2 {
		return false
	}
	sweep := ivCross(u1, u2) // the sine of a sweep below a half turn
	if sweep.Lo.Sign() <= 0 {
		return false
	}
	rho := capcontour.IntervalHull(r1, r2)
	v := ivSub(q, c)

	// The normal cone. û = αû1 + βû2 with α and β from zero to 1/sweep.
	zero := new(big.Rat)
	for _, d := range []capcontour.Point{
		{U: proofbound.IntervalNeg(lineA.Dir.U), V: proofbound.IntervalNeg(lineA.Dir.V)}, lineB.Dir,
	} {
		over := new(big.Rat).Add(ratMax(ivDot(u1, d).Hi, zero), ratMax(ivDot(u2, d).Hi, zero))
		over.Quo(over, sweep.Lo).Mul(over, rho.Hi)
		if over.Cmp(ivDot(v, d).Lo) > 0 {
			return false
		}
	}

	// The distance from q.
	along := ratMax(ivDot(v, u1).Hi, ivDot(v, u2).Hi)
	if along.Sign() > 0 {
		return false
	}
	near := new(big.Rat).Mul(rho.Lo, rho.Lo)
	near.Add(near, ivNorm2(v).Lo)
	near.Sub(near, new(big.Rat).Mul(new(big.Rat).Add(rho.Lo, rho.Lo), along))
	return near.Cmp(new(big.Rat).Mul(amount.Hi, amount.Hi)) >= 0
}

// roundEnd encloses the point where a wall and the round meet, as either of
// them records it.
func roundEnd(au, av float64, ab proofbound.WalkEndBound, bu, bv float64, bb proofbound.WalkEndBound) (capcontour.Point, bool) {
	a, okA := capcontour.WalkPointEnclosure(au, av, ab)
	b, okB := capcontour.WalkPointEnclosure(bu, bv, bb)
	if !okA || !okB {
		return capcontour.Point{}, false
	}
	return capcontour.Union(a, b), true
}

func ivSub(a, b capcontour.Point) capcontour.Point {
	return capcontour.Point{U: proofbound.IntervalSub(a.U, b.U), V: proofbound.IntervalSub(a.V, b.V)}
}

func ivOver(a capcontour.Point, l proofbound.RatInterval) (capcontour.Point, bool) {
	u, okU := proofbound.IntervalQuo(a.U, l)
	v, okV := proofbound.IntervalQuo(a.V, l)
	return capcontour.Point{U: u, V: v}, okU && okV
}

func ivDot(a, b capcontour.Point) proofbound.RatInterval {
	return proofbound.IntervalAdd(proofbound.IntervalMul(a.U, b.U), proofbound.IntervalMul(a.V, b.V))
}

func ivCross(a, b capcontour.Point) proofbound.RatInterval {
	return proofbound.IntervalSub(proofbound.IntervalMul(a.U, b.V), proofbound.IntervalMul(a.V, b.U))
}

func ivNorm2(a capcontour.Point) proofbound.RatInterval {
	return proofbound.IntervalAdd(proofbound.IntervalSquare(a.U), proofbound.IntervalSquare(a.V))
}

func ratMax(a, b *big.Rat) *big.Rat {
	if a.Cmp(b) >= 0 {
		return a
	}
	return b
}
