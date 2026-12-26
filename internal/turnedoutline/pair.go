package turnedoutline

import (
	"cmp"
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// maxRectPairs caps the rectangle pairs one gap reading compares.
const maxRectPairs = 4096

// Reading is what two round parts about one line, or two parallel ones, prove of each other. Where Overlap is set they share volume, within
// Bound of Volume (cubic millimetres). Otherwise they lie apart by a distance from Lo to Hi (millimetres).
type Reading struct {
	Overlap       bool
	Volume, Bound float64
	Lo, Hi        float64
}

// Between reads two round parts (agent-docs/prism-boolean-design.md Part M) about one line or two parallel ones. It
// answers false where either is no such part, where their lines run different ways, and where they touch: the closures
// meet and the interiors do not. In the records' coordinates each rectangle pair lies the distance of its two annuli
// across the lines and of its two spans along them; parts on one line share the common cells turned, and parts on two
// share the lens areas of their annuli over the common heights. The shared placement carries both to the
// world: it scales a volume by the determinant of its held matrix, and a length by a factor whose square lies within
// that matrix's distance from a rotation.
func Between(ctx context.Context, a, b *topo.Body) (Reading, bool, error) {
	x, ok := read(a)
	if !ok {
		return Reading{}, false, ctx.Err()
	}
	y, ok := read(b)
	if !ok || x.axis.k != y.axis.k || x.axis.xform != y.axis.xform {
		return Reading{}, false, ctx.Err()
	}
	basis := x.axis.xform.Basis()
	var m [3][3]*big.Rat
	for j, column := range []r3.Vec{basis.EX, basis.EY, basis.EZ} {
		for i, c := range []float64{column.X, column.Y, column.Z} {
			if m[i][j] = proof.FloatRat(c); m[i][j] == nil {
				return Reading{}, false, ctx.Err()
			}
		}
	}
	det := massmoment.Determinant(m)
	det.Abs(det)
	stretch := massmoment.OrthonormalityDefect(m)
	one := big.NewRat(1, 1)
	if det.Sign() == 0 || stretch.Cmp(one) >= 0 {
		return Reading{}, false, ctx.Err()
	}
	d2 := new(big.Rat)
	for i := range x.axis.at {
		d2.Add(d2, sq(new(big.Rat).Sub(proof.FloatRat(x.axis.at[i]), proof.FloatRat(y.axis.at[i]))))
	}
	return measure(ctx, proofbound.NewWorkBudget(ctx), x, y, placed{d2: d2, det: det, stretch: stretch})
}

// placed is what two parts' records leave out: the square of the distance between their lines, and the determinant and
// the distance from a rotation of the placement they share.
type placed struct{ d2, det, stretch *big.Rat }

// measure reads the two parts, spending budget once per rectangle pair a scan compares.
func measure(ctx context.Context, budget *proofbound.WorkBudget, x, y part, at placed) (Reading, bool, error) {
	d2, det, stretch := at.d2, at.det, at.stretch
	one, ok := big.NewRat(1, 1), true
	// The cap comes before every scan of two parts on two lines, which compares each rectangle pair.
	if d2.Sign() != 0 && len(x.rects)*len(y.rects) > maxRectPairs {
		return Reading{}, false, ctx.Err()
	}
	var common proofbound.RatInterval
	var overlap bool
	var err error
	if d2.Sign() == 0 {
		common, err = cellVolume(budget, x, y)
		overlap = err == nil && common.Hi.Sign() > 0
	} else {
		overlap, err = anyShare(budget, x.rects, y.rects, d2)
		if err == nil && overlap {
			if len(x.rects)*len(y.rects) > maxLensPairs {
				return Reading{}, false, ctx.Err()
			}
			common, ok, err = lensVolume(budget, x.rects, y.rects, d2)
		}
	}
	if err != nil || !ok {
		return Reading{}, false, cmp.Or(err, ctx.Err())
	}
	if overlap {
		// v is the float nearest the volume's lower end, and the bound is its exact distance to the farther end. A
		// lower end at or below zero states no overlap.
		lo := new(big.Rat).Mul(common.Lo, det)
		v, _ := lo.Float64()
		if lo.Sign() <= 0 || math.IsInf(v, 0) {
			return Reading{}, false, ctx.Err()
		}
		far := new(big.Rat).Sub(new(big.Rat).Mul(common.Hi, det), proof.FloatRat(v))
		if near := new(big.Rat).Sub(proof.FloatRat(v), lo); near.Cmp(far) > 0 {
			far = near
		}
		return Reading{Overlap: true, Volume: v, Bound: proofbound.RatFloatUp(far)}, true, ctx.Err()
	}
	if len(x.rects)*len(y.rects) > maxRectPairs {
		return Reading{}, false, ctx.Err() // parts on one line reach the scan below uncapped
	}
	// least encloses the square of the distance.
	var least, most *big.Rat
	for _, p := range x.rects {
		for _, q := range y.rects {
			if err := budget.Step(); err != nil {
				return Reading{}, false, err
			}
			across, ok := planar(p, q, d2)
			if !ok {
				return Reading{}, false, ctx.Err()
			}
			dz := sq(between(p.z0, p.z1, q.z0, q.z1))
			low, high := new(big.Rat).Add(sq(across.Lo), dz), new(big.Rat).Add(sq(across.Hi), dz)
			if least == nil || low.Cmp(least) < 0 {
				least = low
			}
			if most == nil || high.Cmp(most) < 0 {
				most = high
			}
		}
	}
	if least == nil || least.Sign() == 0 {
		return Reading{}, false, ctx.Err()
	}
	lo := proofbound.RatSqrtDown(new(big.Rat).Mul(least, new(big.Rat).Sub(one, stretch)))
	hi := proofbound.RatSqrtUp(new(big.Rat).Mul(most, new(big.Rat).Add(one, stretch)))
	return Reading{Lo: lo, Hi: hi}, lo > 0 && !math.IsInf(hi, 0), ctx.Err()
}

// anyShare reports that some rectangle pair shares volume.
func anyShare(budget *proofbound.WorkBudget, x, y []rect, d2 *big.Rat) (bool, error) {
	for _, p := range x {
		for _, q := range y {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if min(p.z1, q.z1) > max(p.z0, q.z0) && shares(p, q, d2) {
				return true, nil
			}
		}
	}
	return false, nil
}

// cellVolume is the volume two parts on one line share: π times the sum of (r1² − r0²)·(z1 − z0) over the cells both
// fill.
func cellVolume(budget *proofbound.WorkBudget, x, y part) (proofbound.RatInterval, error) {
	none := proofbound.PointInterval(new(big.Rat))
	g := gridOf(x, y)
	inX, err := g.fill(budget, x.rects)
	if err != nil {
		return none, err
	}
	inY, err := g.fill(budget, y.rects)
	if err != nil {
		return none, err
	}
	sum, term := new(big.Rat), new(big.Rat)
	for j := range inX.nz {
		for i := range inX.nr {
			if !inX.at(i, j) || !inY.at(i, j) {
				continue
			}
			if err := budget.Step(); err != nil {
				return none, err
			}
			r0, r1 := proof.FloatRat(g.r[i]), proof.FloatRat(g.r[i+1])
			term.Mul(new(big.Rat).Sub(r1, r0), new(big.Rat).Add(r1, r0))
			sum.Add(sum, term.Mul(term, new(big.Rat).Sub(proof.FloatRat(g.z[j+1]), proof.FloatRat(g.z[j]))))
		}
	}
	return proofbound.IntervalScale(proofbound.Interval(proofbound.PiLower, proofbound.PiUpper), sum), nil
}

// between is the distance from the span a0..a1 to the span b0..b1, zero where they meet.
func between(a0, a1, b0, b1 float64) *big.Rat {
	switch {
	case b0 > a1:
		return new(big.Rat).Sub(proof.FloatRat(b0), proof.FloatRat(a1))
	case a0 > b1:
		return new(big.Rat).Sub(proof.FloatRat(a0), proof.FloatRat(b1))
	}
	return new(big.Rat)
}
