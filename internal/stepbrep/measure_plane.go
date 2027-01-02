package stepbrep

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stepread"
)

// planeArea encloses a planar face's area in square file units (D3): a_L = n̂·V_L per loop with n̂ the unit PLANE
// axis and V_L = ½ Σ w(e) over its oriented edges, and A = |a_outer| − Σ |a_hole|.
func (g *measureGeometry) planeArea(f stepread.Entity, class FaceClass) (proofbound.RatInterval, error) {
	normal, err := g.planeNormal(f)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	area := proofbound.PointInterval(new(big.Rat))
	for _, loop := range class.Loops {
		a, err := g.loopArea(normal, loop)
		if err != nil {
			return proofbound.RatInterval{}, err
		}
		if loop.Outer {
			area = proofbound.IntervalAdd(area, a)
		} else {
			area = proofbound.IntervalSub(area, a)
		}
	}
	switch {
	case area.Hi.Sign() <= 0:
		return proofbound.RatInterval{}, fmt.Errorf("%w: face #%d encloses no area", ErrMalformed, f.ID)
	case area.Lo.Sign() <= 0:
		return proofbound.RatInterval{}, fmt.Errorf("%w: the area of face #%d is not resolved from zero", decaderr.ErrUnsupported, f.ID)
	}
	return area, nil
}

// planeNormal encloses the unit axis of the PLANE that the face f lies on.
func (g *measureGeometry) planeNormal(f stepread.Entity) (proofbound.IvVec3, error) {
	surface, err := g.c.r.entity(f.Params[2], "surface")
	if err != nil {
		return proofbound.IvVec3{}, err
	}
	if len(surface.Params) < 2 {
		return proofbound.IvVec3{}, fmt.Errorf("%w: #%d has no placement", ErrMalformed, surface.ID)
	}
	axis, err := g.c.exactPlacementAxis(surface.Params[1])
	if err != nil {
		return proofbound.IvVec3{}, err
	}
	return unitAxis(axis)
}

// loopArea encloses |a_L| = |n̂·V_L|, the area one loop of a plane face encloses, in square file units (D3).
func (g *measureGeometry) loopArea(normal proofbound.IvVec3, loop Loop) (proofbound.RatInterval, error) {
	vector, err := g.loopVectorArea(loop)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	return intervalAbs(proofbound.IvVec3Dot(normal, vector)), nil
}

// loopVectorArea encloses V_L = ½ Σ w(e): w(line p→q) = p×q and w(arc p→q) = p×c(p) + o×(e − c(p)) + r²Δâ + e×q,
// negated for an edge the loop walks reversed, with a POLY_LOOP's sides as lines.
func (g *measureGeometry) loopVectorArea(loop Loop) (proofbound.IvVec3, error) {
	sum := pointVec(ratVec3{new(big.Rat), new(big.Rat), new(big.Rat)})
	switch loop.Kind {
	case LoopPoly:
		points, err := g.polyPoints(loop.Bound)
		if err != nil {
			return proofbound.IvVec3{}, err
		}
		for i := range points {
			if err := g.budget.Step(); err != nil {
				return proofbound.IvVec3{}, err
			}
			sum = proofbound.IvVec3Add(sum, pointVec(crossRat(points[i], points[(i+1)%len(points)])))
		}
	case LoopEdges:
		for _, oe := range loop.Edges {
			entity := g.t.Edges[oe.Edge].Entity
			w, err := g.edgeVectorArea(entity)
			if err != nil {
				return proofbound.IvVec3{}, err
			}
			if oe.Reversed {
				w = proofbound.IvVec3Sub(pointVec(ratVec3{new(big.Rat), new(big.Rat), new(big.Rat)}), w)
			}
			sum = proofbound.IvVec3Add(sum, w)
		}
	default:
		return proofbound.IvVec3{}, fmt.Errorf("%w: a VERTEX_LOOP bounds no planar area", decaderr.ErrUnsupported)
	}
	return proofbound.IvVec3Mul(sum, proofbound.PointInterval(big.NewRat(1, 2))), nil
}

// edgeVectorArea encloses w(e) for an EDGE_CURVE in its own direction.
func (g *measureGeometry) edgeVectorArea(edge int) (proofbound.IvVec3, error) {
	if g.isHyperbola(edge) {
		h, err := g.hyperbola(edge)
		if err != nil {
			return proofbound.IvVec3{}, err
		}
		return h.vectorArea(g.along), nil
	}
	if !g.isCircle(edge) {
		p, q, err := g.lineEnds(edge)
		if err != nil {
			return proofbound.IvVec3{}, err
		}
		return pointVec(crossRat(p, q)), nil
	}
	a, err := g.arc(edge)
	if err != nil {
		return proofbound.IvVec3{}, err
	}
	unit, err := unitAxis(a.circle.axis)
	if err != nil {
		return proofbound.IvVec3{}, err
	}
	r2 := new(big.Rat).Mul(a.circle.r, a.circle.r)
	turn := proofbound.IvVec3Mul(unit, proofbound.IntervalScale(a.sweep, r2))
	w := proofbound.IvVec3Cross(pointVec(a.p), a.start)
	w = proofbound.IvVec3Add(w, proofbound.IvVec3Cross(pointVec(a.circle.o), proofbound.IvVec3Sub(a.end, a.start)))
	w = proofbound.IvVec3Add(w, turn)
	return proofbound.IvVec3Add(w, proofbound.IvVec3Cross(a.end, pointVec(a.q))), nil
}

// polyPoints reads the points of the POLY_LOOP a bound names, exactly, in file units.
func (g *measureGeometry) polyPoints(bound int) ([]ratVec3, error) {
	b := g.c.r.m.Entities[bound]
	loop, err := g.c.r.entity(b.Params[1], "loop")
	if err != nil {
		return nil, err
	}
	if len(loop.Params) < 2 {
		return nil, fmt.Errorf("%w: POLY_LOOP #%d lists nothing", ErrMalformed, loop.ID)
	}
	refs, _ := loop.Params[1].(stepread.List)
	out := make([]ratVec3, 0, len(refs))
	for _, ref := range refs {
		p, err := g.c.exactPoint(ref)
		if err != nil {
			return nil, err
		}
		out = append(out, p)
	}
	if len(out) < 3 {
		return nil, fmt.Errorf("%w: POLY_LOOP #%d has %d points", ErrMalformed, loop.ID, len(out))
	}
	return out, nil
}
