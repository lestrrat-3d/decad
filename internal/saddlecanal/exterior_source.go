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
type ExteriorCapsuleDeparture struct{ Position, Normal float64 }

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
	return result, nil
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
