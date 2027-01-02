// Package chamferarea states the area of two kinds of Boolean results in closed
// form from the two source records: a flat-sided prism whose corners a revolved
// cone ring was cut from (agent-docs/evaluator-design.md §9 "Area of a chamfered
// prism"), and the Union of coaxial rounded prisms (§9 "Area of coaxial rounded
// prisms"). Every admission test is exact on the recorded floats.
package chamferarea

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

// loopLimit caps the sides and the holes a reading takes on, which keeps its
// cost far below that of the mesh Boolean beside it.
const loopLimit = 64

// Apply reads the area of the Cut of a by b that built body, a mesh Boolean
// that shifted no operand, and gives body that area where it is tighter than
// the one the mesh states. A pair outside the input class, or a reading the
// mesh's interval does not meet, leaves body as it was. The error is ctx's.
func Apply(ctx context.Context, a, b, body *topo.Body) error {
	cone, ok := coneOf(b)
	if !ok {
		return nil
	}
	rec, ok := targetOf(a)
	if !ok {
		return nil
	}
	if err := ctx.Err(); err != nil {
		return err
	}
	next, ok := cut(rec, cone)
	if !ok {
		return nil
	}
	fp, ok := body.Payload.(facetedrecord.Payload)
	if !ok || !tighten(body, next.Area) {
		return nil
	}
	next.Owner = body
	fp.ChamferArea = next
	body.Payload = fp
	return ctx.Err()
}

// Next is the record of a straight extrusion less tool and all that was cut from it before: was states the earlier cuts, and is
// nil where there are none and prism is the extrusion itself. ok is false where the pair is outside the input class.
func Next(was *facetedrecord.ChamferAreaRecord, prism *topo.Body, tool revolveplan.Payload) (*facetedrecord.ChamferAreaRecord, bool) {
	c, ok := coneIn(tool)
	if !ok {
		return nil, false
	}
	if was == nil {
		if was, ok = targetOf(prism); !ok {
			return nil, false
		}
	}
	return cut(was, c)
}

// Stated is the area of rec as a value and its bound. ok is false where it has no finite reading.
func Stated(rec *facetedrecord.ChamferAreaRecord) (measurement.Measurement, bool) {
	return stated(rec.Area)
}

// stated is area as a value and its bound. ok is false where it has no finite reading or is not proven positive.
func stated(area proofbound.RatInterval) (measurement.Measurement, bool) {
	mid := new(big.Rat).Add(area.Lo, area.Hi)
	value, _ := mid.Quo(mid, big.NewRat(2, 1)).Float64()
	bound := proofbound.IntervalFloatError(area, value)
	return measurement.Measurement{Value: units.SquareMillimeters(value), Exactness: measurement.ExactnessOf(bound),
		Bound: units.SquareMillimeters(bound)}, !proofbound.IsNonFinite(value) && !proofbound.IsNonFinite(bound) && value-bound > 0
}

// tighten gives body area where it is tighter than body's own. It is false, and leaves body as it was, where area has no
// finite reading or does not meet body's own: a closed form may only tighten.
func tighten(body *topo.Body, area proofbound.RatInterval) bool {
	reading, ok := stated(area)
	return ok && heldmass.TighterArea(body, reading) == nil
}

// targetOf is the record of a: a new one for an uncut prism, or the one an
// earlier cut left on a.
func targetOf(a *topo.Body) (*facetedrecord.ChamferAreaRecord, bool) {
	if !a.Solid || a.Kind != topo.BodySolid {
		return nil, false
	}
	switch p := a.Payload.(type) {
	case facetedrecord.Payload:
		if p.ChamferArea == nil || p.ChamferArea.Owner != a {
			return nil, false
		}
		return p.ChamferArea, true
	case prismrecord.Payload:
		// The area the prism states, as the interval of its value and bound.
		value, bound := proof.FloatRat(a.Area.Value.Base()), proof.FloatRat(a.Area.Bound.Base())
		if value == nil || bound == nil {
			return nil, false
		}
		area := proofbound.Interval(new(big.Rat).Sub(value, bound), new(big.Rat).Add(value, bound))
		return &facetedrecord.ChamferAreaRecord{Prism: p, Area: area}, true
	}
	return nil, false
}

// cut is rec less the cone ring c takes off one of its faces.
func cut(rec *facetedrecord.ChamferAreaRecord, c cone) (*facetedrecord.ChamferAreaRecord, bool) {
	sec, ok := sectionOf(rec.Prism)
	if !ok {
		return nil, false
	}
	at, ok := c.seat(rec.Prism.Frame, sec)
	if !ok || rec.Depth[at.face] != nil {
		return nil, false
	}
	other := rec.Depth[1-at.face]
	height := new(big.Rat).Sub(sec.z1, sec.z0)
	if other != nil {
		height.Sub(height, other)
	}
	// h = t·(R − b) < H, so R < b + H/t.
	reach := new(big.Rat).Add(at.b, new(big.Rat).Quo(height, at.t))
	if height.Sign() <= 0 || at.farthest.Cmp(reach.Mul(reach, reach)) >= 0 {
		return nil, false
	}
	walls, ok := sec.walls(at)
	if !ok {
		return nil, false
	}
	root, _ := proofbound.SqrtFixed(at.farthest)
	depth := new(big.Rat).Mul(at.t, new(big.Rat).Sub(root.Hi, at.b))

	// (P − πb²)·(√(1+t²) − 1) − t·Σ∫
	ring := proofbound.IntervalSub(proofbound.PointInterval(sec.area), proofbound.IntervalScale(pi(), square(at.b)))
	slant, _ := proofbound.SqrtFixed(new(big.Rat).Add(big.NewRat(1, 1), square(at.t)))
	rise := proofbound.IntervalSub(slant, proofbound.PointInterval(big.NewRat(1, 1)))
	change := proofbound.IntervalSub(proofbound.IntervalMul(ring, rise), proofbound.IntervalScale(walls, at.t))

	next := &facetedrecord.ChamferAreaRecord{Prism: rec.Prism, Area: proofbound.IntervalAdd(rec.Area, change), Depth: rec.Depth}
	next.Depth[at.face] = depth
	return next, true
}

func pi() proofbound.RatInterval { return proofbound.Interval(proofbound.PiLower, proofbound.PiUpper) }

func square(x *big.Rat) *big.Rat { return new(big.Rat).Mul(x, x) }
