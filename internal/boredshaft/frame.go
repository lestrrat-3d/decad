package boredshaft

import (
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file lends the shaft's coordinates and the quadrature's arithmetic to internal/flatshaft, which reads flats in them
// as this package reads bores.

// Series is an enclosed Taylor expansion, and Order its highest coefficient.
type Series = intervaljet.Series

type series = intervaljet.Series

// Order is the highest coefficient of a Series.
const Order = intervaljet.Order

const order = intervaljet.Order

// SeriesConst is the constant x.
func SeriesConst(x intervaljet.Interval) Series { return intervaljet.SeriesConst(x) }

// SeriesVar is the variable itself at x.
func SeriesVar(x intervaljet.Interval) Series { return intervaljet.SeriesVar(x) }

// Frame is a round prism's coordinates: its axis is Z, and its circle's centre at Z0 the origin.
type Frame struct {
	seat seat
	// Pad is what a point read through the frame is charged.
	Pad float64
}

// FrameOf is the frame of pp. ok is false for a prism that is no plain round one.
func FrameOf(pp prismrecord.Payload) (Frame, bool) {
	s, ok := seatOf(pp)
	if !ok || !plain(pp) {
		return Frame{}, false
	}
	return Frame{seat: s, Pad: charge(pp, s.frame, s.radius)}, true
}

// Wide encloses a length x of the frame's own solid.
func (f Frame) Wide(x float64) iv { return wide(x, 4*f.seat.defect) }

// Dir encloses the unit world vector v in the frame's coordinates, where v is a direction of the prism tool.
func (f Frame) Dir(v r3.Vec, tool prismrecord.Payload) [3]iv {
	defect := intervaljet.Up(tool.LiftFactor() - 1)
	return f.seat.frame.local(v, intervaljet.Up(frameSlack+4*(f.seat.defect+defect)))
}

// Axis is the world direction of the frame's axis i, as held.
func (f Frame) Axis(i int) r3.Vec {
	return [3]r3.Vec{f.seat.frame.X, f.seat.frame.Y, f.seat.frame.Z}[i]
}

// Point encloses the place in the frame's coordinates of the point that tool denotes at p and z. ok is false where the two
// prisms are placed against each other less exactly than rounding.
func (f Frame) Point(tool prismrecord.Payload, p sectionrecord.Point2, z float64) ([3]iv, bool) {
	s := f.seat
	factor := tool.LiftFactor()
	defect := intervaljet.Up(factor - 1)
	origin := tool.PointBoundWith(factor, proofbound.ExactScalar(p.U), proofbound.ExactScalar(p.V), proofbound.ExactScalar(z))
	if !(defect >= 0 && defect <= 0x1p-20 && origin >= 0) || math.IsInf(origin, 0) {
		return [3]iv{}, false
	}
	pad, ok := s.pad(defect, origin, tool.Point(p.U, p.V, z), 0)
	return s.frame.local(tool.Point(p.U, p.V, z).Sub(s.frame.Origin), pad), ok
}

// pad charges a point read at world for the two prisms' defects and the distances of their held points from the denoted
// ones, as hold charges a bore's place.
func (s seat) pad(toolDefect, toolOrigin float64, world r3.Vec, length float64) (float64, bool) {
	radius := radiusOf(s.prism)
	defect := 4 * (s.defect + toolDefect)
	lengths := radius + (s.prism.Z1 - s.prism.Z0) + length
	for _, reach := range [2]float64{lengths + s.frame.Origin.Len() + world.Len(), lengths + 2*world.Sub(s.frame.Origin).Len()} {
		pad := intervaljet.Up((s.origin+toolOrigin)*(1+defect) + (frameSlack+defect)*reach)
		if s.origin+pad <= level*radius {
			return pad, true
		}
	}
	return 0, false
}

// World is a held point and a bound on its distance from every true point that at encloses.
func (f Frame) World(at [3]iv) (r3.Vec, float64) { return f.seat.frame.world(at, f.Pad) }

// Place encloses the world point p, read to within bound of a true one, in the frame's coordinates.
func (f Frame) Place(p r3.Vec, bound float64) [3]iv {
	d := p.Sub(f.seat.frame.Origin)
	return f.seat.frame.local(d, intervaljet.Up(bound+f.Pad+(frameSlack+4*f.seat.defect)*d.Len()))
}

// Held is the world point p in the frame's coordinates, to rounding.
func (f Frame) Held(p r3.Vec) r3.Vec { return Model{frame: f.seat.frame}.Local(p) }

// Publish states body's volume, area and centroid. moment is its first moment about the frame's origin.
func (f Frame) Publish(body *topo.Body, volume, area iv, moment [3]iv) bool {
	scale := intervaljet.Up(f.Pad + (frameSlack+4*f.seat.defect)*body.Centroid.Value.Sub(f.seat.frame.Origin).Len())
	return publish(body, f.seat.frame, scale, volume, area, moment)
}

// ChargeMap widens body's measures for how far the prisms' maps are from an exact isometry.
func ChargeMap(body *topo.Body, prisms []prismrecord.Payload) error { return chargeMap(body, prisms) }

// State is x as a stored value and its bound.
func State(x iv) (float64, float64) { return state(x) }

// Read encloses what m states.
func Read(m measurement.Measurement) iv { return read(m) }

// Origin is the world point of the frame's origin, as held.
func (f Frame) Origin() r3.Vec { return f.seat.frame.Origin }

// Slip bounds how far a point within far of the frame's origin is from where a frame that is the same to rounding has it.
func (f Frame) Slip(far float64) float64 {
	return intervaljet.Up(f.Pad + (frameSlack+4*f.seat.defect)*far)
}

// Centre is the frame's origin in the prism's own section.
func (f Frame) Centre() (u, v float64, ok bool) {
	u, v, _, ok = circle(f.seat.prism)
	return u, v, ok
}
