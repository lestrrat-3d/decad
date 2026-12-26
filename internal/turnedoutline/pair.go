package turnedoutline

import (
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

// Reading is what two round parts about one line prove of each other. Where Overlap is set they share volume, within
// Bound of Volume (cubic millimetres). Otherwise they lie apart by a distance from Lo to Hi (millimetres).
type Reading struct {
	Overlap       bool
	Volume, Bound float64
	Lo, Hi        float64
}

// Between reads two round parts about one line (agent-docs/prism-boolean-design.md Part M) by their outlines. It
// answers false where either is no such part, where they stand on different lines, and where they touch: the closures
// meet and the interiors do not. Both solids turn about one line, so in the records' coordinates their distance is that
// of the outlines, and their common volume is that of the common cells turned. The shared placement carries both to the
// world: it scales a volume by the determinant of its held matrix, and a length by a factor whose square lies within
// that matrix's distance from a rotation.
func Between(ctx context.Context, a, b *topo.Body) (Reading, bool, error) {
	x, ok := read(a)
	if !ok {
		return Reading{}, false, ctx.Err()
	}
	y, ok := read(b)
	if !ok || x.axis != y.axis {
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
	budget := proofbound.NewWorkBudget(ctx)
	g := gridOf(x, y)
	inX, err := g.fill(budget, x.rects)
	if err != nil {
		return Reading{}, false, err
	}
	inY, err := g.fill(budget, y.rects)
	if err != nil {
		return Reading{}, false, err
	}
	// common sums (r1² − r0²)·(z1 − z0) over the cells both fill: the common volume over π.
	common, term := new(big.Rat), new(big.Rat)
	for j := range inX.nz {
		for i := range inX.nr {
			if !inX.at(i, j) || !inY.at(i, j) {
				continue
			}
			if err := budget.Step(); err != nil {
				return Reading{}, false, err
			}
			r0, r1 := proof.FloatRat(g.r[i]), proof.FloatRat(g.r[i+1])
			term.Mul(new(big.Rat).Sub(r1, r0), new(big.Rat).Add(r1, r0))
			common.Add(common, term.Mul(term, new(big.Rat).Sub(proof.FloatRat(g.z[j+1]), proof.FloatRat(g.z[j]))))
		}
	}
	if common.Sign() > 0 {
		common.Mul(common, det)
		// v is the float nearest the volume's lower end, and the bound is its exact distance to the farther end.
		lo := new(big.Rat).Mul(common, proofbound.PiLower)
		v, _ := lo.Float64()
		if math.IsInf(v, 0) {
			return Reading{}, false, ctx.Err()
		}
		far := new(big.Rat).Sub(new(big.Rat).Mul(common, proofbound.PiUpper), proof.FloatRat(v))
		if near := new(big.Rat).Sub(proof.FloatRat(v), lo); near.Cmp(far) > 0 {
			far = near
		}
		return Reading{Overlap: true, Volume: v, Bound: proofbound.RatFloatUp(far)}, true, ctx.Err()
	}
	if len(x.rects)*len(y.rects) > maxRectPairs {
		return Reading{}, false, ctx.Err()
	}
	var least *big.Rat
	for _, p := range x.rects {
		for _, q := range y.rects {
			if err := budget.Step(); err != nil {
				return Reading{}, false, err
			}
			dr, dz := between(p.r0, p.r1, q.r0, q.r1), between(p.z0, p.z1, q.z0, q.z1)
			d := dr.Add(dr.Mul(dr, dr), dz.Mul(dz, dz))
			if least == nil || d.Cmp(least) < 0 {
				least = d
			}
		}
	}
	if least == nil || least.Sign() == 0 {
		return Reading{}, false, ctx.Err()
	}
	lo := proofbound.RatSqrtDown(new(big.Rat).Mul(least, new(big.Rat).Sub(one, stretch)))
	hi := proofbound.RatSqrtUp(new(big.Rat).Mul(least, new(big.Rat).Add(one, stretch)))
	return Reading{Lo: lo, Hi: hi}, lo > 0 && !math.IsInf(hi, 0), ctx.Err()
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
