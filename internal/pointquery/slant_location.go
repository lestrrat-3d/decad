package pointquery

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/slantprism"
)

// slantReading is a straight extrude that ends on a slanted plane, read exactly
// (agent-docs/point-containment-design.md §7.6). Its section and frame are a prism's, its flat cap is the level base,
// and its other cap lies within delta, along the sweep, of the level a·u + b·v + c.
type slantReading struct {
	into           partMap
	profile        regionReading
	a, b, c, delta *big.Rat
	base           *big.Rat
	nearBase       intervaljet.Interval
	below          bool // the slanted cap lies below the flat one
	nearA, nearB   intervaljet.Interval
	nearC, spread  intervaljet.Interval
}

// readSlant reads p, or returns unread for a record the route does not read exactly.
func readSlant(budget *proofbound.WorkBudget, p slantprism.Payload) (reading, error) {
	pp, end := p.Prism, p.End
	delta := proofarith.FloatRat(end.Delta)
	if pp.SectionDelta != 0 || pp.SurfaceResult || delta == nil || delta.Sign() < 0 || math.IsInf(end.Delta, 0) {
		return unread{}, nil
	}
	into, ok := prismMap(pp.Frame, pp.Xform)
	if !ok {
		return unread{}, nil
	}
	profile, err := readRegion(budget, pp.Profile)
	if err != nil {
		return nil, err
	}
	return &slantReading{
		into: into, profile: profile, a: end.A, b: end.B, c: end.C, delta: delta, below: p.Below,
		base: p.Base(), nearBase: nearRat(p.Base()),
		nearA: nearRat(end.A), nearB: nearRat(end.B), nearC: nearRat(end.C),
		spread: intervaljet.Point(end.Delta),
	}, nil
}

func (r *slantReading) locate(budget *proofbound.WorkBudget, p *queryPoint) (Location, bool, error) {
	near := r.into.rounded(p)
	q := &roundedPoint{u: near[0], v: near[1]}
	over := near[2].Sub(r.nearA.Mul(q.u).Add(r.nearB.Mul(q.v)).Add(r.nearC))
	flat := q.sign(near[2].Sub(r.nearBase))
	var slant int
	if s := over.Sub(r.spread); s.Lo > 0 {
		slant = 1
	} else {
		slant = min(q.sign(over.Add(r.spread)), 0)
		q.uncertain = q.uncertain || slant == 0
	}
	if !q.uncertain {
		at, decided, err := r.classify(budget, flat, slant, true, q)
		if err != nil || !q.uncertain {
			return at, decided, err
		}
	}
	local := r.into.exact(p)
	height := new(big.Rat).Mul(r.a, local[0])
	height.Add(height, new(big.Rat).Mul(r.b, local[1])).Add(height, r.c)
	gap := height.Sub(local[2], height)
	known := true
	switch {
	case gap.Cmp(r.delta) > 0:
		slant = 1
	case gap.Cmp(new(big.Rat).Neg(r.delta)) < 0:
		slant = -1
	default:
		slant, known = 0, r.delta.Sign() == 0
	}
	return r.classify(budget, local[2].Cmp(r.base), slant, known, planePoint{u: local[0], v: local[1]})
}

// classify reads a point by its sides of the two caps and its place q in the plane. flat is the sign of its height over
// the flat cap and slant the sign of its height over the slanted cap. known is false for a point within delta of that
// cap, whose slant says nothing.
func (r *slantReading) classify(budget *proofbound.WorkBudget, flat, slant int, known bool, q regionQuery) (Location, bool, error) {
	lower, upper := flat, slant
	if r.below {
		lower, upper = slant, flat
	}
	// An unknown slant is zero, so it puts no point outside.
	if lower < 0 || upper > 0 {
		return Outside, true, nil
	}
	class, err := r.profile.locate(budget, q)
	if err != nil {
		return Undecided, false, err
	}
	at := regionLocation(class)
	switch {
	case at == Outside:
		return Outside, true, nil
	case !known:
		return Undecided, false, nil
	case at == Inside && (lower == 0 || upper == 0):
		at = OnBoundary
	}
	return at, at != Undecided, nil
}
