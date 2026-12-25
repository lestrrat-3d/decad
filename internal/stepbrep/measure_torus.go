package stepbrep

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stepread"
)

// torusArea encloses a torus face's area in square file units (D8): 4π²Rr for a ring, and r·|Δu|·|R·Δv + (h₁ − h₀)|
// for a band, patch, horn patch or pipe bend, with Δu run a's summed walk sweep about the torus axis, Δv meridian m₁'s walk sweep
// re-expressed about the tube direction t̂ = ρ̂ × ẑ, and h₀, h₁ the heights of m₁'s walk-start and walk-end vertices
// along ẑ. A patch, horn or bend whose other meridian's |Δv| lies more than ladderSweepSlack outside m₁'s is
// decaderr.ErrUnsupported.
func (g *measureGeometry) torusArea(f stepread.Entity, class FaceClass) (proofbound.RatInterval, error) {
	surface, err := g.c.r.entity(f.Params[2], "surface")
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	if len(surface.Params) < 4 {
		return proofbound.RatInterval{}, fmt.Errorf("%w: #%d is not a TOROIDAL_SURFACE", ErrMalformed, surface.ID)
	}
	major, ok1 := surface.Params[2].(stepread.Number)
	minor, ok2 := surface.Params[3].(stepread.Number)
	if !ok1 || !ok2 || !(float64(major) > 0) || !(float64(minor) > 0) {
		return proofbound.RatInterval{}, fmt.Errorf("%w: #%d has no positive radii", ErrMalformed, surface.ID)
	}
	bigR, r := ratOfFloat(float64(major)), ratOfFloat(float64(minor))
	if class.Shape == ShapeTorusRing {
		pi := proofbound.Interval(proofbound.PiLower, proofbound.PiUpper)
		return proofbound.IntervalScale(proofbound.IntervalMul(pi, pi), new(big.Rat).Mul(big.NewRat(4, 1), new(big.Rat).Mul(bigR, r))), nil
	}
	centre, err := g.placementOrigin(surface.Params[1])
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	axis, err := g.c.exactPlacementAxis(surface.Params[1])
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	du := proofbound.PointInterval(new(big.Rat))
	for _, oe := range class.RunA {
		sweep, err := g.walkSweep(oe, axis)
		if err != nil {
			return proofbound.RatInterval{}, err
		}
		du = proofbound.IntervalAdd(du, sweep)
	}
	dv, err := g.meridianSweep(class.M1, centre, axis)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	if class.Shape != ShapeTorusBand {
		other, err := g.meridianSweep(class.M2, centre, axis)
		if err != nil {
			return proofbound.RatInterval{}, err
		}
		d1, d2 := intervalAbs(dv), intervalAbs(other)
		if new(big.Rat).Sub(d2.Lo, d1.Hi).Cmp(ladderSweepSlack) > 0 || new(big.Rat).Sub(d1.Lo, d2.Hi).Cmp(ladderSweepSlack) > 0 {
			return proofbound.RatInterval{}, fmt.Errorf("%w: the meridians of face #%d sweep different angles", decaderr.ErrUnsupported, f.ID)
		}
	}
	entity := g.t.Edges[class.M1.Edge].Entity
	p0, err := g.c.exactVertex(entity, class.M1.Reversed)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	p1, err := g.c.exactVertex(entity, !class.M1.Reversed)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	norm, err := sqrtInterval(dotRat(axis, axis))
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	rise, ok := proofbound.IntervalQuo(proofbound.PointInterval(dotRat(subRat(p1, p0), axis)), norm)
	if !ok {
		return proofbound.RatInterval{}, fmt.Errorf("%w: the torus axis has no length", decaderr.ErrUnsupported)
	}
	height := intervalAbs(proofbound.IntervalAdd(proofbound.IntervalScale(dv, bigR), rise))
	return proofbound.IntervalScale(proofbound.IntervalMul(intervalAbs(du), height), r), nil
}

// walkSweep encloses an oriented CIRCLE edge's walk sweep about axis, as Classify's turn sums read it.
func (g *measureGeometry) walkSweep(oe OrientedEdge, axis ratVec3) (proofbound.RatInterval, error) {
	if err := g.budget.Step(); err != nil {
		return proofbound.RatInterval{}, err
	}
	entity := g.t.Edges[oe.Edge].Entity
	ends, err := g.c.r.edgeEnds(g.c.r.m.Entities[entity])
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	if oe.Reversed {
		ends = ends.reversed()
	}
	return g.c.walkSweep(classifyEdge{oe, entity, ends}, axis)
}

// meridianSweep is D8's Δv for a meridian: its walk sweep counted about t̂ = ρ̂ × ẑ, ρ̂ the radial direction of its
// circle's centre from the torus axis, so that a positive Δv turns ρ̂ toward ẑ.
func (g *measureGeometry) meridianSweep(oe OrientedEdge, centre, axis ratVec3) (proofbound.RatInterval, error) {
	c, err := g.circle(g.t.Edges[oe.Edge].Entity)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	radial := project(subRat(c.o, centre), axis)
	return g.walkSweep(oe, crossRat(radial, axis))
}
