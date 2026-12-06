package saddlecanal

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// ExteriorCapsuleDeparture bounds the separation of paired source and nominal
// points and their outward unit normals in an arm section.
type ExteriorCapsuleDeparture struct {
	Position, Normal float64
	joins            [4]exteriorJoinAttachment
}

// PairExteriorCapsule pairs a recorded XZ section with the nominal capsule.
// The source loop starts at the first line on the right of the spine. The
// caller authenticates the whole walks and the coordinate basis.
func (s ExteriorCollar) PairExteriorCapsule(loop sectionrecord.LoopRecord, origin sectionrecord.Point2) (
	ExteriorCapsuleDeparture, error,
) {
	if !s.admitted() || len(loop.Segments) != 4 {
		return ExteriorCapsuleDeparture{}, capsuleRefusal(0)
	}
	a := exteriorXZ(s.SpineStart.X, s.SpineStart.Z)
	b := exteriorXZ(s.SpineEnd.X, s.SpineEnd.Z)
	d, _, ok := b.sub(a).unit()
	if !ok {
		return ExteriorCapsuleDeparture{}, capsuleRefusal(0)
	}
	right, left := d.right(), d.right().scale(intervaljet.Point(-1))
	centres := [4]exteriorPoint{a, b, b, a}
	normals := [4]exteriorPoint{right, right, left, left}
	radius := intervaljet.Point(s.CapsuleRadius)
	offset := exteriorXZ(origin.U, origin.V)
	var result ExteriorCapsuleDeparture
	for i, walk := range loop.Segments {
		j := (i + 1) % len(loop.Segments)
		start := centres[i].add(normals[i].scale(radius))
		end := centres[j].add(normals[j].scale(radius))
		position, normal := 0.0, 0.0
		switch w := walk.(type) {
		case sectionrecord.LineSeg:
			if i%2 != 0 || w.TStart != 0 || w.TEnd != 1 {
				return ExteriorCapsuleDeparture{}, capsuleRefusal(i)
			}
			p, q := exteriorXZ(w.Start.U, w.Start.V), exteriorXZ(w.End.U, w.End.V)
			tangent, _, unitOK := q.sub(p).unit()
			if !unitOK {
				return ExteriorCapsuleDeparture{}, capsuleRefusal(i)
			}
			position = max(p.add(offset).sub(start).upperNorm(), q.add(offset).sub(end).upperNorm())
			normal = tangent.right().sub(normals[i]).upperNorm()
		case sectionrecord.ArcSeg:
			if i%2 != 1 || w.TStart != 0 || w.TEnd != 1 {
				return ExteriorCapsuleDeparture{}, capsuleRefusal(i)
			}
			c := exteriorXZ(w.Center.U, w.Center.V)
			p, errRadius, startOK := exteriorXZ(w.Start.U, w.Start.V).sub(c).unit()
			q, _, endOK := exteriorXZ(w.End.U, w.End.V).sub(c).unit()
			direction := max(p.sub(normals[i]).upperNorm(), q.sub(normals[j]).upperNorm())
			if !startOK || !endOK || !(direction < .25) {
				return ExteriorCapsuleDeparture{}, capsuleRefusal(i)
			}
			// The endpoint angles unwrap around opposite nominal directions.
			// On the directed CCW sweep, affine interpolation of angle
			// bounds the angular error by the larger endpoint error.
			normal = proofbound.ProductUpper(2, direction)
			centreError := c.add(offset).sub(centres[i]).upperNorm()
			position = proofbound.AbsSumUpper(centreError, errRadius.Sub(radius).Abs(),
				proofbound.ProductUpper(s.CapsuleRadius, normal))
			// The pinned end can differ from the circle's limiting point. Its
			// closure segment pairs with the fixed nominal endpoint.
			position = max(position, exteriorXZ(w.End.U, w.End.V).add(offset).sub(end).upperNorm())
		default:
			return ExteriorCapsuleDeparture{}, capsuleRefusal(i)
		}
		if proofbound.IsNonFinite(position) || !(normal < .5) {
			return ExteriorCapsuleDeparture{}, capsuleRefusal(i)
		}
		result.Position, result.Normal = max(result.Position, position), max(result.Normal, normal)
	}
	trim, err := s.exteriorJoinTrims(loop, origin)
	if err != nil {
		return ExteriorCapsuleDeparture{}, err
	}
	return ExteriorCapsuleDeparture{
		Position: proofbound.AbsSumUpper(result.Position, trim.Position),
		Normal:   proofbound.AbsSumUpper(result.Normal, trim.Normal),
		joins:    trim.joins,
	}, nil
}

// BoundExteriorPipeMotion encloses the motion of a nominal pipe point to the
// point paired to it by source position and unit normal, before plane trims.
// The wall graphs have exact source circles. radiusError bounds the difference
// between the radius used by the grid and the denoted fillet radius.
func (s ExteriorCollar) BoundExteriorPipeMotion(source ExteriorCapsuleDeparture, radiusError float64) (float64, error) {
	envelope, err := s.exteriorSourceEnvelope(source, radiusError)
	if err != nil {
		return 0, err
	}
	motion := proofbound.AbsSumUpper(envelope.centreMotion,
		proofbound.ProductUpper(envelope.radius, envelope.normalMotion), radiusError)
	if proofbound.IsNonFinite(motion) {
		return 0, exteriorMotionRefusal()
	}
	return motion, nil
}

type exteriorSourceEnvelope struct {
	radius, centreMotion, normalMotion float64
	stretch, normalSlope, bearing      float64
}

func (s ExteriorCollar) exteriorSourceEnvelope(source ExteriorCapsuleDeparture, radiusError float64) (
	exteriorSourceEnvelope, error,
) {
	var none exteriorSourceEnvelope
	if !s.admitted() || !(source.Position >= 0 && source.Normal >= 0 && source.Normal < .5) ||
		!(radiusError >= 0 && radiusError < s.FilletRadius) || proofbound.IsNonFinite(source.Position) {
		return none, exteriorMotionRefusal()
	}
	p := intervaljet.Point
	r := p(s.FilletRadius).Add(intervaljet.Interval{Lo: -radiusError, Hi: radiusError})
	d := p(source.Position).Add(r.Mul(p(source.Normal))).Add(p(radiusError)).Hi
	extent := p(s.CapsuleRadius).Add(p(s.FilletRadius)).Add(p(d)).Hi
	x := p(s.SpineStart.X).Hull(p(s.SpineEnd.X)).Add(intervaljet.Interval{Lo: -extent, Hi: extent})
	join := s.WallOrigins[0].X
	ranges := [2]intervaljet.Interval{{Lo: x.Lo, Hi: min(x.Hi, join)}, {Lo: max(x.Lo, join), Hi: x.Hi}}
	maxNX, maxStretch, maxNormalSlope := 0.0, 1.0, 0.0
	for i, span := range ranges {
		if span.Lo > span.Hi {
			continue
		}
		offset := p(s.WallRadii[i]).Add(r)
		nx, ok := span.Sub(p(join)).Div(offset)
		if !ok || !nx.FiniteOrdered() || nx.Abs() >= 1 {
			return none, exteriorMotionRefusal()
		}
		ny, ok := p(1).Sub(nx.Sq()).Sqrt()
		if !ok || ny.Lo <= 0 {
			return none, exteriorMotionRefusal()
		}
		maxNX = max(maxNX, nx.Abs())
		maxStretch = max(maxStretch, proofbound.DivUpper(1, ny.Lo))
		maxNormalSlope = max(maxNormalSlope, proofbound.DivUpper(1, p(offset.Lo).Mul(p(ny.Lo)).Lo))
	}
	// In X, the graph's lift and its normal are continuous through the
	// tangent join. The radius change adds the derivatives at fixed X.
	centre := proofbound.ProductUpper(maxStretch, proofbound.AbsSumUpper(d, radiusError))
	normalXMotion := proofbound.AbsSumUpper(d,
		proofbound.ProductUpper(maxNX, radiusError))
	wallNormal := proofbound.ProductUpper(maxNormalSlope, normalXMotion)
	bearing, ok := p(1).Sub(p(maxNX)).Mul(p(.5)).Sqrt()
	if !ok || bearing.Lo <= 0 {
		return none, exteriorMotionRefusal()
	}
	// In the normal blend, nA·nB is at least -maxNX, since nB.Y is zero.
	// Dividing by the smaller blend length bounds the normalization's motion.
	blendedNormal := proofbound.DivUpper(max(wallNormal, source.Normal), bearing.Lo)
	return exteriorSourceEnvelope{radius: r.Hi, centreMotion: centre, normalMotion: blendedNormal,
		stretch: maxStretch, normalSlope: maxNormalSlope, bearing: bearing.Lo}, nil
}

// BoundExteriorSourceArea encloses the area of the untrimmed source pipe.
// perimeter bounds the source walks and their closing segments, and turn
// bounds the variation of their unit outward normals including the joins.
func (s ExteriorCollar) BoundExteriorSourceArea(source ExteriorCapsuleDeparture, radiusError, perimeter, turn float64) (float64, error) {
	e, err := s.exteriorSourceEnvelope(source, radiusError)
	if err != nil {
		return 0, err
	}
	if !(perimeter > 0 && turn > 0) || proofbound.IsNonFinite(perimeter) || proofbound.IsNonFinite(turn) {
		return 0, exteriorMotionRefusal()
	}
	// Integrate an upper bound on |F_u| using the footprint's total variation.
	// The centre lift and wall normal are Lipschitz across their tangent join.
	foot := proofbound.AbsSumUpper(perimeter, proofbound.ProductUpper(e.radius, turn))
	centre := proofbound.ProductUpper(e.stretch, foot)
	normals := proofbound.AbsSumUpper(proofbound.ProductUpper(e.normalSlope, foot), turn)
	along := proofbound.AbsSumUpper(centre, proofbound.ProductUpper(e.radius, proofbound.DivUpper(normals, e.bearing)))
	// The transverse derivative of the blended normal is at most 2/bearing.
	across := proofbound.ProductUpper(e.radius, proofbound.DivUpper(2, e.bearing))
	area := proofbound.ProductUpper(along, across)
	if proofbound.IsNonFinite(area) {
		return 0, exteriorMotionRefusal()
	}
	return area, nil
}

type exteriorPoint [2]intervaljet.Interval

func exteriorXZ(x, z float64) exteriorPoint {
	return exteriorPoint{intervaljet.Point(x), intervaljet.Point(z)}
}

func (p exteriorPoint) add(q exteriorPoint) exteriorPoint {
	return exteriorPoint{p[0].Add(q[0]), p[1].Add(q[1])}
}

func (p exteriorPoint) sub(q exteriorPoint) exteriorPoint {
	return exteriorPoint{p[0].Sub(q[0]), p[1].Sub(q[1])}
}

func (p exteriorPoint) scale(t intervaljet.Interval) exteriorPoint {
	return exteriorPoint{p[0].Mul(t), p[1].Mul(t)}
}

func (p exteriorPoint) right() exteriorPoint { return exteriorPoint{p[1], p[0].Neg()} }

func (p exteriorPoint) norm() (intervaljet.Interval, bool) {
	r, ok := p[0].Sq().Add(p[1].Sq()).Sqrt()
	return r, ok && r.FiniteOrdered()
}

func (p exteriorPoint) upperNorm() float64 {
	r, ok := p.norm()
	if !ok {
		return math.Inf(1)
	}
	return r.Hi
}

func (p exteriorPoint) unit() (exteriorPoint, intervaljet.Interval, bool) {
	r, ok := p.norm()
	if !ok {
		return exteriorPoint{}, r, false
	}
	inv, ok := intervaljet.Point(1).Div(r)
	return p.scale(inv), r, ok && inv.FiniteOrdered()
}

func capsuleRefusal(walk int) error {
	return fmt.Errorf("%w: exterior collar cannot pair arm section walk %d", decaderr.ErrUnsupported, walk)
}

func exteriorMotionRefusal() error {
	return fmt.Errorf("%w: exterior collar source motion has no finite pipe enclosure", decaderr.ErrUnsupported)
}
