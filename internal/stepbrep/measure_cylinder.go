package stepbrep

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stepread"
)

// ladderSweepSlack is how far, in radians, a ladder's second arc's sweep may lie outside its first's enclosure before
// the face is refused (D4).
var ladderSweepSlack = big.NewRat(1, 1_000_000_000)

// wallArea encloses a cylinder or cone face's area in square file units (D4): the frustum sector between its two arcs'
// circles, A = |Δ₀|·(r₀ + r₁)/2·√((r₁ − r₀)² + (z₁ − z₀)²), with Δ₀ the first arc's sweep in walk order (2π for a
// band), the radii from the CIRCLE entities and z the circle centres along the surface axis. The surface's own radius
// and semi-angle are not read. A ladder whose second arc's sweep lies more than ladderSweepSlack outside the first's,
// and a band bound whose circles differ, are decaderr.ErrUnsupported. A fan's second circle is its tip, of radius zero.
func (g *measureGeometry) wallArea(f stepread.Entity, class FaceClass) (proofbound.RatInterval, error) {
	surface, err := g.c.r.entity(f.Params[2], "surface")
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	axis, err := g.c.exactPlacementAxis(surface.Params[1])
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	var first, second circleExact
	var sweep proofbound.RatInterval
	switch class.Shape {
	case ShapeBand:
		if first, err = g.boundCircle(class.Loops[0]); err != nil {
			return proofbound.RatInterval{}, err
		}
		if second, err = g.boundCircle(class.Loops[1]); err != nil {
			return proofbound.RatInterval{}, err
		}
		sweep = proofbound.TwoPiInterval()
	case ShapeConeFan:
		arc, err := g.arc(g.t.Edges[class.Arcs[0].Edge].Entity)
		if err != nil {
			return proofbound.RatInterval{}, err
		}
		tip, err := g.c.exactVertex(g.t.Edges[class.Arcs[1].Edge].Entity, !class.Arcs[1].Reversed)
		if err != nil {
			return proofbound.RatInterval{}, err
		}
		first, second, sweep = arc.circle, circleExact{o: tip, r: new(big.Rat)}, intervalAbs(arc.sweep)
	default:
		a0, err := g.arc(g.t.Edges[class.Arcs[0].Edge].Entity)
		if err != nil {
			return proofbound.RatInterval{}, err
		}
		a1, err := g.arc(g.t.Edges[class.Arcs[1].Edge].Entity)
		if err != nil {
			return proofbound.RatInterval{}, err
		}
		d0, d1 := intervalAbs(a0.sweep), intervalAbs(a1.sweep)
		if new(big.Rat).Sub(d1.Lo, d0.Hi).Cmp(ladderSweepSlack) > 0 || new(big.Rat).Sub(d0.Lo, d1.Hi).Cmp(ladderSweepSlack) > 0 {
			return proofbound.RatInterval{}, fmt.Errorf("%w: the arcs of face #%d sweep different angles", decaderr.ErrUnsupported, f.ID)
		}
		first, second, sweep = a0.circle, a1.circle, d0
	}
	dr := new(big.Rat).Sub(second.r, first.r)
	along := dotRat(subRat(second.o, first.o), axis)
	slant2 := new(big.Rat).Quo(new(big.Rat).Mul(along, along), dotRat(axis, axis))
	slant2.Add(slant2, new(big.Rat).Mul(dr, dr))
	slant, err := sqrtInterval(slant2)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	mean := new(big.Rat).Quo(new(big.Rat).Add(first.r, second.r), big.NewRat(2, 1))
	return proofbound.IntervalScale(proofbound.IntervalMul(sweep, slant), mean), nil
}

// boundCircle is the one circle a band bound's CIRCLE edges run along: their centres and radii agree to within
// 1e-7·max(1, r) in the file's millimetres, reject-only, and the first edge's circle stands for the bound.
func (g *measureGeometry) boundCircle(loop Loop) (circleExact, error) {
	var out circleExact
	var radius float64
	var centre [3]float64
	for i, oe := range loop.Edges {
		if err := g.budget.Step(); err != nil {
			return circleExact{}, err
		}
		entity := g.t.Edges[oe.Edge].Entity
		c, err := g.circle(entity)
		if err != nil {
			return circleExact{}, err
		}
		r, _ := c.r.Float64()
		var o [3]float64
		for k := range o {
			o[k], _ = c.o[k].Float64()
		}
		if i == 0 {
			out, radius, centre = c, r, o
			continue
		}
		eps := 1e-7 * math.Max(1, radius*g.c.r.scale)
		gap := math.Hypot(math.Hypot(o[0]-centre[0], o[1]-centre[1]), o[2]-centre[2]) * g.c.r.scale
		if gap > eps || math.Abs(r-radius)*g.c.r.scale > eps {
			return circleExact{}, fmt.Errorf("%w: the edges of band bound #%d do not lie on one circle", decaderr.ErrUnsupported, loop.Bound)
		}
	}
	return out, nil
}
