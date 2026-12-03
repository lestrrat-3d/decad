package spherecylcut

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

type graphIntervals struct {
	radius, sphereRadius intervaljet.Interval
	x, y, z, floor       intervaljet.Interval
	radical              intervaljet.Interval
	radicalMax           intervaljet.Interval
}

func encloseRat(q *big.Rat) intervaljet.Interval {
	return intervaljet.Interval{Lo: proofbound.RatFloatDown(q), Hi: proofbound.RatFloatUp(q)}
}

func (s source) intervals() graphIntervals {
	return graphIntervals{
		radius: encloseRat(s.radius),
		sphereRadius: intervaljet.Interval{
			Lo: proofbound.RatSqrtDown(s.radicalMax), Hi: proofbound.RatSqrtUp(s.radicalMax),
		},
		x: encloseRat(s.center[0]), y: encloseRat(s.center[1]),
		z: encloseRat(s.center[2]), floor: encloseRat(s.bottom),
		radical: intervaljet.Interval{
			Lo: proofbound.RatFloatDown(s.radicalMin), Hi: proofbound.RatFloatUp(s.radicalMax),
		},
		radicalMax: encloseRat(s.radicalMax),
	}
}

// radicalRoot intersects the cell's enclosure with the proved whole-disk
// range. The common lower bound resolves signs even on a broad first cell.
func (g graphIntervals) radicalRoot(x, y, radial intervaljet.Interval) (intervaljet.Interval, bool) {
	projection := g.x.Mul(x).Add(g.y.Mul(y)).Mul(radial).Mul(intervaljet.Point(2))
	base := g.radicalMax.Sub(g.x.Sq()).Sub(g.y.Sq()).Sub(g.radius.Mul(radial).Sq())
	iv := base.Add(projection)
	iv.Lo, iv.Hi = max(iv.Lo, g.radical.Lo), min(iv.Hi, g.radical.Hi)
	if iv.Lo <= 0 || !iv.FiniteOrdered() {
		return intervaljet.Interval{}, false
	}
	return iv.Sqrt()
}

type quarterCell struct {
	x, y, dx, dy intervaljet.Interval
	speed        intervaljet.Interval
}

func (g graphIntervals) at(t intervaljet.Interval, quarter int) quarterCell {
	one := intervaljet.Point(1)
	denominator := one.Add(t.Sq())
	inv, _ := one.Div(denominator)
	twoR := g.radius.Mul(intervaljet.Point(2))
	x := g.radius.Mul(one.Sub(t.Sq())).Mul(inv)
	y := twoR.Mul(t).Mul(inv)
	invSquare := inv.Sq()
	dx := twoR.Mul(intervaljet.Point(-2)).Mul(t).Mul(invSquare)
	dy := twoR.Mul(one.Sub(t.Sq())).Mul(invSquare)
	for range quarter {
		x, y, dx, dy = y.Neg(), x, dy.Neg(), dx
	}
	return quarterCell{x: x, y: y, dx: dx, dy: dy, speed: twoR.Mul(inv)}
}

func (g graphIntervals) exactRimLengths(ctx context.Context, work *freeform.FreeformWork) ([4]intervaljet.Interval, error) {
	const cells = 256
	var out [4]intervaljet.Interval
	one := intervaljet.Point(1)
	for quarter := range out {
		for i := range cells {
			if err := fitCharge(ctx, work, 52, 1); err != nil {
				return out, err
			}
			cell := g.at(dyadicCell(i, cells), quarter)
			root, ok := g.radicalRoot(cell.x, cell.y, one)
			if !ok {
				return out, errGraphMeasurement
			}
			vertical, ok := g.x.Mul(cell.dx).Add(g.y.Mul(cell.dy)).Div(root)
			if !ok {
				return out, errGraphMeasurement
			}
			speed, ok := cell.speed.Sq().Add(vertical.Sq()).Sqrt()
			if !ok || !speed.FiniteOrdered() {
				return out, errGraphMeasurement
			}
			out[quarter] = out[quarter].Add(speed.Mul(intervaljet.Point(1.0 / cells)))
		}
	}
	return out, nil
}

func dyadicCell(i, count int) intervaljet.Interval {
	return intervaljet.Interval{Lo: float64(i) / float64(count), Hi: float64(i+1) / float64(count)}
}

var errGraphMeasurement = fmt.Errorf("%w: could not enclose the spherical graph measurement", decaderr.ErrUnsupported)

// Reading encloses a denoted measurement within Bound of Value.
type Reading struct{ Value, Bound float64 }

type faceAreas struct{ cap, wall, floor Reading }

// faceAreas certifies the denoted geometry before the compact result can be
// published. Each independent face uses a third of the comparison allowance.
func (g graphIntervals) faceAreas(ctx context.Context, work *freeform.FreeformWork, allowance float64) (faceAreas, error) {
	limit := intervaljet.Down(allowance / 3)
	if !(limit > 0) || proofbound.IsNonFinite(allowance) {
		return faceAreas{}, errGraphMeasurement
	}
	pi := intervaljet.Interval{
		Lo: proofbound.RatFloatDown(proofbound.PiLower),
		Hi: proofbound.RatFloatUp(proofbound.PiUpper),
	}
	floor := readInterval(pi.Mul(g.radius.Sq()))
	if !floor.within(limit) {
		return faceAreas{}, errGraphMeasurement
	}

	var capArea, wallArea Reading
	for cells := 4; cells <= 512 && (!capArea.within(limit) || !wallArea.within(limit)); cells *= 2 {
		if !capArea.within(limit) {
			iv, err := g.integrateCap(ctx, work, cells)
			if err != nil {
				return faceAreas{}, err
			}
			capArea = readInterval(iv)
		}
		if !wallArea.within(limit) {
			iv, err := g.integrateWall(ctx, work, cells)
			if err != nil {
				return faceAreas{}, err
			}
			wallArea = readInterval(iv)
		}
	}
	if !capArea.within(limit) || !wallArea.within(limit) {
		return faceAreas{}, errGraphMeasurement
	}
	return faceAreas{cap: capArea, wall: wallArea, floor: floor}, nil
}

func (g graphIntervals) integrateCap(ctx context.Context, work *freeform.FreeformWork, cells int) (intervaljet.Interval, error) {
	var sum intervaljet.Interval
	measure := intervaljet.Point(1 / float64(cells*cells))
	for quarter := range 4 {
		for i := range cells {
			if err := fitCharge(ctx, work, uint64(32+40*cells), 1); err != nil {
				return intervaljet.Interval{}, err
			}
			cell := g.at(dyadicCell(i, cells), quarter)
			for j := range cells {
				rho := dyadicCell(j, cells)
				root, ok := g.radicalRoot(cell.x, cell.y, rho)
				if !ok {
					return intervaljet.Interval{}, errGraphMeasurement
				}
				// The graph density sqrt(1+fx²+fy²) is R/sqrt(g)
				// because g + (x-cx)² + (y-cy)² = R².
				gradient, ok := g.sphereRadius.Div(root)
				if !ok {
					return intervaljet.Interval{}, errGraphMeasurement
				}
				jacobian := g.radius.Mul(cell.speed).Mul(rho)
				sum = sum.Add(gradient.Mul(jacobian).Mul(measure))
			}
		}
	}
	return sum, nil
}

func (g graphIntervals) integrateWall(ctx context.Context, work *freeform.FreeformWork, cells int) (intervaljet.Interval, error) {
	var sum intervaljet.Interval
	one := intervaljet.Point(1)
	measure := intervaljet.Point(1 / float64(cells))
	for quarter := range 4 {
		for i := range cells {
			if err := fitCharge(ctx, work, 56, 1); err != nil {
				return intervaljet.Interval{}, err
			}
			cell := g.at(dyadicCell(i, cells), quarter)
			root, ok := g.radicalRoot(cell.x, cell.y, one)
			if !ok {
				return intervaljet.Interval{}, errGraphMeasurement
			}
			height := g.z.Sub(g.floor).Sub(root)
			sum = sum.Add(height.Mul(cell.speed).Mul(measure))
		}
	}
	return sum, nil
}

func readInterval(iv intervaljet.Interval) Reading {
	mid := iv.Lo/2 + iv.Hi/2
	width := max(intervaljet.Up(mid-iv.Lo), intervaljet.Up(iv.Hi-mid))
	return Reading{Value: mid, Bound: width}
}

func (r Reading) within(limit float64) bool {
	return r.Value > 0 && r.Bound > 0 && r.Bound <= limit && !proofbound.IsNonFinite(r.Value)
}
