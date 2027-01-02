package stepbrep

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stepread"
)

// FaceArea encloses the area of t.Faces[face] as agent-docs/format-io-design.md "Received faces and edges" defines it,
// in square millimetres: a closed form of the received geometry, bounded only by arithmetic rounding. A face Classify
// refuses, a relative angle on its cut, and a ladder, torus patch or horn patch whose two arcs or meridians sweep
// different angles are decaderr.ErrUnsupported. A planar enclosure entirely at or below zero, and a cap circle proven
// to miss its sphere, are ErrMalformed; a planar enclosure straddling zero, and a cap circle that cannot be told from
// its sphere's pole, are decaderr.ErrUnsupported. A canceled context returns its error.
func FaceArea(ctx context.Context, m *stepread.Model, t Topology, face int) (proofbound.RatInterval, error) {
	if ctx == nil {
		return proofbound.RatInterval{}, fmt.Errorf("%w: nil context", decaderr.ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return proofbound.RatInterval{}, err
	}
	read := map[int]edgeSampling{}
	class, err := classify(ctx, m, t, face, read)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	g, err := newMeasureGeometry(ctx, m, t)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	var area proofbound.RatInterval
	switch class.Shape {
	case ShapePlane:
		area, err = g.planeArea(m.Entities[t.Faces[face].Entity], class)
	case ShapeBand, ShapeLadder, ShapeConeFan:
		area, err = g.wallArea(m.Entities[t.Faces[face].Entity], class)
	case ShapeConeCut:
		area, err = g.coneCutArea(m.Entities[t.Faces[face].Entity], class)
	case ShapeWholeSphere, ShapeSphereCap, ShapeSpherePatch:
		area, err = g.sphereArea(m.Entities[t.Faces[face].Entity], class)
	case ShapeTorusRing, ShapeTorusBand, ShapeTorusPatch, ShapeTorusHorn, ShapeTorusBend:
		area, err = g.torusArea(m.Entities[t.Faces[face].Entity], class)
	default:
		return proofbound.RatInterval{}, fmt.Errorf("%w: face shape %d is not measured", decaderr.ErrUnsupported, class.Shape)
	}
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	// A round face's area goes by its boundary's vertex points and circles, so they are held to its surface. This comes
	// last, so a face refused for another reason keeps that reason. classify has asked it of a cone fan and a cut cone.
	if class.Shape != ShapePlane && class.Shape != ShapeConeFan && class.Shape != ShapeConeCut {
		f := m.Entities[t.Faces[face].Entity]
		surface, err := g.c.r.entity(f.Params[2], "surface")
		if err != nil {
			return proofbound.RatInterval{}, err
		}
		g.c.r.samples = read
		if err := g.c.r.boundsOnSurface(f, surface); err != nil {
			return proofbound.RatInterval{}, fmt.Errorf("face #%d: %w", f.ID, err)
		}
	}
	if err := g.budget.Err(); err != nil {
		return proofbound.RatInterval{}, err
	}
	return proofbound.IntervalScale(area, new(big.Rat).Mul(g.scale, g.scale)), nil
}

// EdgeLength encloses the length of t.Edges[edge] in millimetres, as D1 and D2 define it: the segment between the
// vertex points of a line, and the part of a circle or hyperbola plus its two straight connectors to the vertex points. A vertex on
// its circle's axis and a relative angle on its cut are decaderr.ErrUnsupported. A canceled context returns its
// error.
func EdgeLength(ctx context.Context, m *stepread.Model, t Topology, edge int) (proofbound.RatInterval, error) {
	if ctx == nil || m == nil || edge < 0 || edge >= len(t.Edges) {
		return proofbound.RatInterval{}, fmt.Errorf("%w: no such edge", decaderr.ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return proofbound.RatInterval{}, err
	}
	g, err := newMeasureGeometry(ctx, m, t)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	length, err := g.edgeLength(t.Edges[edge].Entity)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	if err := g.budget.Err(); err != nil {
		return proofbound.RatInterval{}, err
	}
	return proofbound.IntervalScale(length, g.scale), nil
}

// measureGeometry reads a model's entities as exact rationals in file units. scale is the file's length unit in
// millimetres, exactly.
type measureGeometry struct {
	t      Topology
	c      *classifier
	scale  *big.Rat
	budget *proofbound.WorkBudget
	// along, unless nil, is the unit axis of a cone along which alone the vector areas are read.
	along *proofbound.IvVec3
}

func newMeasureGeometry(ctx context.Context, m *stepread.Model, t Topology) (*measureGeometry, error) {
	scale, positions, err := t.geometry(m)
	if err != nil {
		return nil, err
	}
	exact, err := t.exactLengthScale(m)
	if err != nil {
		return nil, err
	}
	return &measureGeometry{
		t:      t,
		c:      &classifier{r: &reader{m: m, scale: scale}, positions: positions},
		scale:  exact,
		budget: proofbound.NewWorkBudget(ctx),
	}, nil
}

// pointVec is an exact vector as point intervals.
func pointVec(v ratVec3) proofbound.IvVec3 {
	return proofbound.IvVec3{proofbound.PointInterval(v[0]), proofbound.PointInterval(v[1]), proofbound.PointInterval(v[2])}
}

// sqrtInterval is the enclosure of the square root of an exact non-negative rational.
func sqrtInterval(x *big.Rat) (proofbound.RatInterval, error) {
	root, ok := proofbound.IntervalSqrt(proofbound.PointInterval(x))
	if !ok {
		return proofbound.RatInterval{}, fmt.Errorf("%w: a square root has no finite enclosure", decaderr.ErrUnsupported)
	}
	return root, nil
}

// unitAxis encloses a/|a| for a nonzero exact direction.
func unitAxis(a ratVec3) (proofbound.IvVec3, error) {
	norm, err := sqrtInterval(dotRat(a, a))
	if err != nil {
		return proofbound.IvVec3{}, err
	}
	var out proofbound.IvVec3
	for i := range out {
		q, ok := proofbound.IntervalQuo(proofbound.PointInterval(a[i]), norm)
		if !ok {
			return proofbound.IvVec3{}, fmt.Errorf("%w: a direction has no length", decaderr.ErrUnsupported)
		}
		out[i] = q
	}
	return out, nil
}

// circleExact is a CIRCLE entity's centre, unnormalised axis and radius, exactly, in file units.
type circleExact struct {
	o, axis ratVec3
	r       *big.Rat
}

func (g *measureGeometry) circle(edge int) (circleExact, error) {
	circle, err := g.c.circleOf(edge)
	if err != nil {
		return circleExact{}, err
	}
	o, err := g.c.exactCircleCentre(edge)
	if err != nil {
		return circleExact{}, err
	}
	axis, err := g.c.exactPlacementAxis(circle.Params[1])
	if err != nil {
		return circleExact{}, err
	}
	radius, ok := circle.Params[2].(stepread.Number)
	if !ok || !(float64(radius) > 0) {
		return circleExact{}, fmt.Errorf("%w: a circle has no positive radius", ErrMalformed)
	}
	return circleExact{o: o, axis: axis, r: ratOfFloat(float64(radius))}, nil
}

// arcPoint encloses c(p) = o + r·unit(proj(p − o)), the point of the circle nearest p, and returns the exact
// projection. A vertex on the circle's axis is decaderr.ErrUnsupported.
func (c circleExact) arcPoint(p ratVec3) (proofbound.IvVec3, ratVec3, error) {
	w := project(subRat(p, c.o), c.axis)
	squared := dotRat(w, w)
	if squared.Sign() == 0 {
		return proofbound.IvVec3{}, ratVec3{}, fmt.Errorf("%w: a vertex lies on its circle's axis", decaderr.ErrUnsupported)
	}
	rho, err := sqrtInterval(squared)
	if err != nil {
		return proofbound.IvVec3{}, ratVec3{}, err
	}
	k, ok := proofbound.IntervalQuo(proofbound.PointInterval(c.r), rho)
	if !ok {
		return proofbound.IvVec3{}, ratVec3{}, fmt.Errorf("%w: a vertex lies on its circle's axis", decaderr.ErrUnsupported)
	}
	return proofbound.IvVec3Add(pointVec(c.o), proofbound.IvVec3Mul(pointVec(w), k)), w, nil
}

// arcEdge is a CIRCLE EDGE_CURVE in its own direction, from its start vertex p to its end vertex q (D2): the arc's
// first point c(p), its last point e (c(q), or c(p) for a full turn) and its signed sweep about the circle's own
// axis.
type arcEdge struct {
	circle circleExact
	p, q   ratVec3
	start  proofbound.IvVec3
	end    proofbound.IvVec3
	sweep  proofbound.RatInterval
}

// arc reads a CIRCLE edge as D2 defines it. A full turn follows the reader's coincidence rule.
func (g *measureGeometry) arc(edge int) (arcEdge, error) {
	if err := g.budget.Step(); err != nil {
		return arcEdge{}, err
	}
	c, err := g.circle(edge)
	if err != nil {
		return arcEdge{}, err
	}
	p, err := g.c.exactVertex(edge, false)
	if err != nil {
		return arcEdge{}, err
	}
	q, err := g.c.exactVertex(edge, true)
	if err != nil {
		return arcEdge{}, err
	}
	ends, err := g.c.r.edgeEnds(g.c.r.m.Entities[edge])
	if err != nil {
		return arcEdge{}, err
	}
	sameSense, _ := g.c.r.m.Entities[edge].Params[4].(stepread.Enum)
	start, u, err := c.arcPoint(p)
	if err != nil {
		return arcEdge{}, err
	}
	a := arcEdge{circle: c, p: p, q: q, start: start}
	if fullTurn(*ends.circle, ends.points[0], ends.points[1]) {
		a.end, a.sweep = start, proofbound.TwoPiInterval()
		if sameSense == "F" {
			a.sweep = proofbound.IntervalNeg(a.sweep)
		}
		return a, nil
	}
	end, v, err := c.arcPoint(q)
	if err != nil {
		return arcEdge{}, err
	}
	a.end = end
	if sameSense == "F" {
		delta, err := relativeSweep(v, u, c.axis)
		if err != nil {
			return arcEdge{}, err
		}
		a.sweep = proofbound.IntervalNeg(delta)
		return a, nil
	}
	if a.sweep, err = relativeSweep(u, v, c.axis); err != nil {
		return arcEdge{}, err
	}
	return a, nil
}

// lineEnds reads a LINE edge's vertex points.
func (g *measureGeometry) lineEnds(edge int) (ratVec3, ratVec3, error) {
	if err := g.budget.Step(); err != nil {
		return ratVec3{}, ratVec3{}, err
	}
	p, err := g.c.exactVertex(edge, false)
	if err != nil {
		return ratVec3{}, ratVec3{}, err
	}
	q, err := g.c.exactVertex(edge, true)
	if err != nil {
		return ratVec3{}, ratVec3{}, err
	}
	return p, q, nil
}

// isCircle reports whether an EDGE_CURVE runs along a CIRCLE.
func (g *measureGeometry) isCircle(edge int) bool {
	curve, err := edgeCurve(g.c.r.m, g.c.r.m.Entities[edge].Params[3])
	return err == nil && curve.Name == entityCircle
}

// intervalAbs is |a|.
func intervalAbs(a proofbound.RatInterval) proofbound.RatInterval {
	switch {
	case a.Lo.Sign() >= 0:
		return a
	case a.Hi.Sign() <= 0:
		return proofbound.IntervalNeg(a)
	}
	return proofbound.Interval(new(big.Rat), proofbound.IntervalAbsUpper(a))
}

// ratOfFloat is the exact value of a finite float.
func ratOfFloat(x float64) *big.Rat { return new(big.Rat).SetFloat64(x) }
