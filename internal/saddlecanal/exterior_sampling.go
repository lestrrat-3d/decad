package saddlecanal

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// ExteriorSamples is a held grid ordered according to ExteriorCollarGrid.
// A station contains Rows+1 consecutive vertices. Contact identifies the
// sampled longitudinal station at the lower meridian contact.
type ExteriorSamples struct {
	Spans   [4][]float64
	Rows    int
	Points  []r3.Vec
	Contact int
}

// Grid supplies these samples to the positional and plane trim proofs.
func (s ExteriorSamples) Grid() ExteriorCollarGrid {
	return ExteriorCollarGrid{Spans: s.Spans, Rows: s.Rows,
		Held: func(i, j int) r3.Vec { return s.Points[i*(s.Rows+1)+j] }}
}

// SampleExteriorCollar constructs the nominal grid at a near circle on the
// common meridian. It includes the downwards normal as a station so adjacent
// surfaces can share the tangent vertex when a cap meets the pipe exactly.
// ProveExteriorCollarCaps checks the samples against the charts.
func (s ExteriorCollar) SampleExteriorCollar(ctx context.Context, caps ExteriorCollarCaps,
	stations, rows int,
) (ExteriorSamples, error) {
	const maxSamples = 100_000
	if !s.admitted() || s.SpineStart.X != s.WallOrigins[0].X || !(s.SpineStart.Z < s.SpineEnd.Z) ||
		stations < 2 || stations > maxExteriorDivisions || rows < 1 || rows > maxExteriorDivisions ||
		stations > maxSamples/4/(rows+1) || !s.clearsCaps(caps) {
		return ExteriorSamples{}, exteriorSamplingRefusal()
	}
	axis := s.SpineEnd.Sub(s.SpineStart)
	dir, ok := axis.Normalize()
	if !ok {
		return ExteriorSamples{}, exteriorSamplingRefusal()
	}
	side := dir.Cross(r3.Vec{Y: 1})
	tangent := math.Atan2(dir.Z, -dir.X)
	before := min(stations-1, max(1, int(math.Round(float64(stations)*tangent/math.Pi))))
	result := ExteriorSamples{Rows: rows, Contact: 3*stations + before,
		Points: make([]r3.Vec, 0, 4*stations*(rows+1))}
	for part := range result.Spans {
		parameters := make([]float64, stations+1)
		for i := range stations {
			if err := ctx.Err(); err != nil {
				return ExteriorSamples{}, err
			}
			u := float64(i) / float64(stations)
			a := math.Pi * u
			p, n := s.SpineStart, side.Scale(-1)
			touch := part == 3 && i == before
			switch part {
			case 0:
				p = p.Add(axis.Scale(u))
			case 1:
				p = s.SpineEnd
				n = side.Scale(-math.Cos(a)).Add(dir.Scale(math.Sin(a)))
			case 2:
				p, n = s.SpineEnd.Sub(axis.Scale(u)), side
			case 3:
				a = exteriorNearAngle(i, before, stations, tangent)
				u = a / math.Pi
				n = side.Scale(math.Cos(a)).Sub(dir.Scale(math.Sin(a)))
				if touch {
					n = r3.Vec{Z: -1}
				}
			}
			parameters[i] = u
			points, err := s.appendExteriorStation(result.Points, p, n, rows)
			if err != nil {
				return ExteriorSamples{}, err
			}
			result.Points = points
		}
		parameters[stations] = 1
		result.Spans[part] = parameters
	}
	// Denote an exact shared cap coordinate only at a proven equality.
	// The station proof includes its departure from the stored parameter.
	low, front := s.exteriorCapExtrema()
	contact := result.Contact * (rows + 1)
	if low.Cmp(proofarith.FloatRat(caps.Bottom)) == 0 {
		result.Points[contact].Z = caps.Bottom
	}
	if front.Cmp(proofarith.FloatRat(caps.Front)) == 0 {
		result.Points[contact+rows].Y = caps.Front
	}
	return result, nil
}

func exteriorNearAngle(i, before, count int, tangent float64) float64 {
	if i < before {
		return tangent * float64(i) / float64(before)
	}
	return tangent + (math.Pi-tangent)*float64(i-before)/float64(count-before)
}

func (s ExteriorCollar) appendExteriorStation(points []r3.Vec, spine, armNormal r3.Vec, rows int) ([]r3.Vec, error) {
	p := spine.Add(armNormal.Scale(s.CapsuleRadius + s.FilletRadius))
	wall := 1
	if p.X < s.WallOrigins[0].X {
		wall = 0
	}
	o := s.WallOrigins[wall]
	radius := s.WallRadii[wall] + s.FilletRadius
	nx := (p.X - o.X) / radius
	ny := math.Sqrt(1 - nx*nx)
	wallNormal := r3.Vec{X: nx, Y: ny}
	p.Y = o.Y + radius*ny
	for j := 0; j <= rows; j++ {
		t := float64(j) / float64(rows)
		q := wallNormal.Scale(1 - t).Add(armNormal.Scale(t))
		v := p.Sub(q.Scale(s.FilletRadius / q.Len()))
		if !proofbound.FiniteVec(v) {
			return nil, exteriorSamplingRefusal()
		}
		points = append(points, v)
	}
	return points, nil
}

func exteriorSamplingRefusal() error {
	return fmt.Errorf("%w: invalid exterior collar samples", decaderr.ErrUnsupported)
}
