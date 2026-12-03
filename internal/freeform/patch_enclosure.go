package freeform

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/r3"
)

type patchIntervalNet struct {
	values        []intervaljet.Interval
	rows, columns int
}

// polarIntervalPatch encloses a checked polar chart. The projected
// homogeneous coordinates are affine in v and its weights are constant in v.
type polarIntervalPatch [4]patchIntervalNet

func (n patchIntervalNet) at(i, j int) intervaljet.Interval { return n.values[i*n.columns+j] }

func enclosePolarPatch(ctx context.Context, work *FreeformWork, patch RationalPatch) (polarIntervalPatch, error) {
	var out polarIntervalPatch
	if err := patch.charge(ctx, work, uint64(8*patch.rows*(patch.columns+5)), patch.bits); err != nil {
		return out, err
	}
	scale := new(big.Int).Lsh(big.NewInt(1), uint(patch.bits))
	degree := patch.columns - 1
	var exact big.Rat
	for axis, columns := range [4]int{2, 2, patch.columns, 1} {
		net := patchIntervalNet{
			values: make([]intervaljet.Interval, patch.rows*columns), rows: patch.rows, columns: columns,
		}
		stride := degree / max(1, columns-1)
		for i := range net.rows {
			for j := range net.columns {
				rounded, same := exact.SetFrac(&patch.control(i, j*stride)[axis], scale).Float64()
				box := intervaljet.Point(rounded)
				if !same {
					box = intervaljet.Interval{Lo: intervaljet.Down(rounded), Hi: intervaljet.Up(rounded)}
				}
				net.values[i*net.columns+j] = box
			}
		}
		out[axis] = net
	}
	return out, nil
}

func (p polarIntervalPatch) split(ctx context.Context, work *FreeformWork, alongU bool) (polarIntervalPatch, polarIntervalPatch, error) {
	var left, right polarIntervalPatch
	for axis, net := range p {
		a, b, err := net.split(ctx, work, alongU)
		if err != nil {
			return polarIntervalPatch{}, polarIntervalPatch{}, err
		}
		left[axis], right[axis] = a, b
	}
	return left, right, nil
}

func (n patchIntervalNet) split(ctx context.Context, work *FreeformWork, alongU bool) (patchIntervalNet, patchIntervalNet, error) {
	length, lines, stride := n.columns, n.rows, 1
	if alongU {
		length, lines, stride = n.rows, n.columns, n.columns
	}
	if length == 1 {
		return n, n, nil
	}
	if err := ctx.Err(); err != nil {
		return patchIntervalNet{}, patchIntervalNet{}, err
	}
	// Each average adds and halves both bounds. The remaining charge
	// covers the copies into and out of the de Casteljau net.
	if err := work.Step(uint64(lines * (2*length*(length-1) + 6*length))); err != nil {
		return patchIntervalNet{}, patchIntervalNet{}, err
	}
	left, right := n, n
	left.values = make([]intervaljet.Interval, len(n.values))
	right.values = make([]intervaljet.Interval, len(n.values))
	level := make([]intervaljet.Interval, length)
	half := intervaljet.Point(0.5)
	for line := range lines {
		start := line * n.columns
		if alongU {
			start = line
		}
		for i := range level {
			level[i] = n.values[start+i*stride]
		}
		for last := length - 1; last >= 0; last-- {
			left.values[start+(length-1-last)*stride] = level[0]
			right.values[start+last*stride] = level[last]
			for i := range last {
				level[i] = level[i].Add(level[i+1]).Mul(half)
			}
		}
	}
	return left, right, nil
}

func (p polarIntervalPatch) roundedCorner(u, v int) (r3.Vec, error) {
	var xyz [3]float64
	weight := p[3].at(u*(p[3].rows-1), 0)
	for axis := range xyz {
		net := p[axis]
		coordinate, ok := net.at(u*(net.rows-1), v*(net.columns-1)).Div(weight)
		if !ok || !coordinate.FiniteOrdered() {
			return r3.Vec{}, fmt.Errorf("%w: could not round a polar cell corner", decaderr.ErrUnsupported)
		}
		xyz[axis] = coordinate.Lo/2 + coordinate.Hi/2
	}
	return r3.NewVec(xyz[0], xyz[1], xyz[2]), nil
}

// angularElevation relates an elevated coefficient to two source columns.
// Its omitted common divisor cancels from the homogeneous quotient.
type angularElevation struct {
	first, last             int
	firstFactor, lastFactor intervaljet.Interval
}

func elevationAt(i, rows int) angularElevation {
	return angularElevation{
		first: min(i, rows-1), last: max(i-1, 0),
		firstFactor: intervaljet.Point(float64(rows - i)), lastFactor: intervaljet.Point(float64(i)),
	}
}

func (e angularElevation) parts(n patchIntervalNet, j int) (intervaljet.Interval, intervaljet.Interval) {
	return e.firstFactor.Mul(n.at(e.first, j)), e.lastFactor.Mul(n.at(e.last, j))
}

// chordBound compares the chart with its two triangles at corresponding
// parameters. The corners are in the order u + 2*v.
func (p polarIntervalPatch) chordBound(ctx context.Context, work *FreeformWork, corners [4]r3.Vec) (float64, error) {
	if err := ctx.Err(); err != nil {
		return 0, err
	}
	rows := p[3].rows
	// Per elevated row, charge the two projected lines and the full axial
	// numerator row, with one quotient comparison per control.
	if err := work.Step(uint64((rows + 1) * (160 + 24*p[2].columns))); err != nil {
		return 0, err
	}
	var fractions [MaxRationalSpanDegree + 1]intervaljet.Interval
	degree := p[2].columns - 1
	for j := range degree + 1 {
		fractions[j], _ = intervaljet.Point(float64(j)).Div(intervaljet.Point(float64(degree)))
	}
	var positions [4][3]float64
	for i, point := range corners {
		positions[i] = [3]float64{point.X, point.Y, point.Z}
	}
	var limits [3]float64
	for i := 0; i <= rows; i++ {
		e := elevationAt(i, rows)
		left, right := e.parts(p[3], 0)
		weight := left.Add(right)
		if weight.Lo <= 0 {
			return 0, fmt.Errorf("%w: polar chord denominator is not proved positive", decaderr.ErrUnsupported)
		}
		for axis := range limits {
			net := p[axis]
			lo := left.Mul(intervaljet.Point(positions[0][axis])).Add(right.Mul(intervaljet.Point(positions[1][axis])))
			hi := left.Mul(intervaljet.Point(positions[2][axis])).Add(right.Mul(intervaljet.Point(positions[3][axis])))
			delta := hi.Sub(lo)
			for j := range net.columns {
				// W depends only on u, so W*L's v-degree is one.
				// Elevation to the numerator degree interpolates its endpoints.
				parameter := intervaljet.Point(float64(j))
				if axis == 2 {
					parameter = fractions[j]
				}
				q := lo.Add(delta.Mul(parameter))
				a, b := e.parts(net, j)
				ratio, _ := a.Add(b).Sub(q).Div(weight)
				if !ratio.FiniteOrdered() {
					return 0, fmt.Errorf("%w: nonfinite polar chord residual", decaderr.ErrUnsupported)
				}
				limits[axis] = max(limits[axis], math.Abs(ratio.Lo), math.Abs(ratio.Hi))
			}
		}
	}
	return triangleChordBound(positions, limits), nil
}

func triangleChordBound(corners [4][3]float64, limits [3]float64) float64 {
	sum := intervaljet.Point(0)
	for axis, bound := range limits {
		mixed := intervaljet.Point(corners[0][axis]).
			Sub(intervaljet.Point(corners[1][axis])).
			Sub(intervaljet.Point(corners[2][axis])).
			Add(intervaljet.Point(corners[3][axis]))
		// Each triangle's residual from the bilinear map is the mixed
		// difference times a product bounded by a quarter.
		extra := intervaljet.Point(max(math.Abs(mixed.Lo), math.Abs(mixed.Hi))).Mul(intervaljet.Point(0.25))
		sum = sum.Add(intervaljet.Point(bound).Add(extra).Sq())
	}
	return intervaljet.Up(math.Sqrt(sum.Hi))
}
