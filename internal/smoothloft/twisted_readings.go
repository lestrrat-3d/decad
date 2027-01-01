package smoothloft

import (
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file reads the volume, centroid and area of the denoted twisted solid
// from its bicubic patches (agent-docs/loft-sections-design.md §13.7). It runs
// in float64. Every quantity carries an absolute error bound built from the
// largest coordinate and control difference of its patch.

// Readings are the measures of a loft's denoted solid, each with its bound.
type Readings struct {
	volume, volumeBound float64
	area, areaBound     float64
	centroid            r3.Vec
	centroidBound       float64
}

// Narrow replaces each held reading that r states more narrowly. A reading
// whose interval misses the held one is not taken.
func (r *Readings) Narrow(volume, area *measurement.Measurement, centroid *measurement.VecMeasurement) {
	if r == nil {
		return
	}
	scalar := func(held *measurement.Measurement, value, bound float64, wrap func(float64) units.Value) {
		old := held.Bound.Base()
		if bound < old && math.Abs(value-held.Value.Base()) <= proofbound.AbsSumUpper(old, bound) {
			*held = measurement.Measurement{Value: wrap(value), Exactness: measurement.ExactnessOf(bound), Bound: wrap(bound)}
		}
	}
	scalar(volume, r.volume, r.volumeBound, units.CubicMillimeters)
	scalar(area, r.area, r.areaBound, units.SquareMillimeters)
	old := centroid.Bound.Base()
	miss := r.centroid.Sub(centroid.Value).Len()
	if r.centroidBound < old && miss <= proofbound.AbsSumUpper(old, r.centroidBound) {
		*centroid = measurement.VecMeasurement{Value: r.centroid,
			Exactness: measurement.ExactnessOf(r.centroidBound), Bound: units.Millimeters(r.centroidBound)}
	}
}

const (
	// readingRound is above the relative rounding of any one expression
	// below: none chains more than 64 operations, each within 2^-53.
	readingRound = 0x1p-46
	// momentRound is the same for a first moment's nested sums.
	momentRound = 0x1p-42
	// readingAreaWidth is the relative half-width at which an area cell stops
	// splitting. It is below Verify's default tolerance of 1/1000, so a wall that
	// stops there is within it.
	readingAreaWidth = 1.0 / 1200
	readingAreaDepth = 3
)

// floatPatch is a patch rounded to float64, [u][t][x,y].
type floatPatch [4][4][2]float64

// patchReading holds one patch's integrals. Each err bounds the distance of
// its value from the exact integral.
type patchReading struct {
	volume, mx, my, mz             float64
	volumeErr, mxErr, myErr, mzErr float64
	areaLo, areaHi                 float64
	startCap, endCap, capErr       float64
}

var bernstein = func() (c [16][16]float64) {
	for n := range c {
		c[n][0] = 1
		for k := 1; k <= n; k++ {
			c[n][k] = c[n-1][k-1] + c[n-1][k]
		}
	}
	return c
}()

// productWeight is the weight of B_i^m·B_k^n in B_{i+k}^{m+n}. Binomials of
// these degrees are exact in float64, so each weight rounds twice.
func productWeight(m, i, n, k int) float64 {
	return bernstein[m][i] * bernstein[n][k] / bernstein[m+n][i+k]
}

// crossNet is cross(P, Q_u) in Bernstein form, degree (5,6), for the patch P
// and its u differences d (already scaled by three).
var crossWeights = func() (w [4][4][3][4]float64) {
	for i := range 4 {
		for j := range 4 {
			for k := range 3 {
				for l := range 4 {
					w[i][j][k][l] = productWeight(3, i, 2, k) * productWeight(3, j, 3, l)
				}
			}
		}
	}
	return w
}()

// momentU and momentT are the u and t factors of the integral of a
// degree-(5,6) basis times a degree-(3,3) basis.
var momentU, momentT = func() (u [6][4]float64, t [7][4]float64) {
	for i := range 4 {
		for a := range 6 {
			u[a][i] = productWeight(5, a, 3, i) / 9
		}
		for b := range 7 {
			t[b][i] = productWeight(6, b, 3, i) / 10
		}
	}
	return u, t
}()

// areaU and areaT are the weights of a product of degree (2,3) by (3,2),
// which also raise a degree-(2,3) net to (5,5).
var areaU, areaT = func() (u [3][4]float64, t [4][3]float64) {
	for i := range 3 {
		for a := range 4 {
			u[i][a] = productWeight(2, i, 3, a)
		}
	}
	for j := range 4 {
		for b := range 3 {
			t[j][b] = productWeight(3, j, 2, b)
		}
	}
	return u, t
}()

var areaWeights = func() (w [3][4][4][3]float64) {
	for i := range 3 {
		for j := range 4 {
			for a := range 4 {
				for b := range 3 {
					w[i][j][a][b] = areaU[i][a] * areaT[j][b]
				}
			}
		}
	}
	return w
}()

// readPatch integrates one patch of height h whose lower level is z.
func readPatch(p *floatPatch, z, h float64) patchReading {
	var r, m float64
	for i := range 4 {
		for j := range 4 {
			r = max(r, math.Abs(p[i][j][0]), math.Abs(p[i][j][1]))
		}
	}
	var du [3][4][2]float64
	for i := range 3 {
		for j := range 4 {
			for c := range 2 {
				du[i][j][c] = 3 * (p[i+1][j][c] - p[i][j][c])
				m = max(m, math.Abs(du[i][j][c]))
			}
		}
	}
	// A control point is within r·readingRound of its rational, and a
	// difference within six times that.
	ep, ed := r*readingRound, 6*r*readingRound
	var cross [6][7]float64
	for i := range 4 {
		for j := range 4 {
			for k := range 3 {
				for l := range 4 {
					cross[i+k][j+l] += crossWeights[i][j][k][l] * (p[i][j][0]*du[k][l][1] - p[i][j][1]*du[k][l][0])
				}
			}
		}
	}
	size := 2 * r * m
	ec := 2*(r*ed+m*ep+ep*ed) + size*readingRound
	// at[a][b] integrates the patch's point against basis (a,b) of cross,
	// raised in t first and then in u.
	var raised [4][7][2]float64
	for i := range 4 {
		for b := range 7 {
			for j := range 4 {
				raised[i][b][0] += momentT[b][j] * p[i][j][0]
				raised[i][b][1] += momentT[b][j] * p[i][j][1]
			}
		}
	}
	var sum, sumT, mx, my, start, end float64
	for a := range 6 {
		for b := range 7 {
			c := cross[a][b]
			sum += c
			sumT += c * float64(b+1)
			var x, y float64
			for i := range 4 {
				x += momentU[a][i] * raised[i][b][0]
				y += momentU[a][i] * raised[i][b][1]
			}
			mx += c * x
			my += c * y
		}
		start += cross[a][0]
		end += cross[a][6]
	}
	// ∫∫c = sum/42 and ∫∫t·c = Σ c·(b+1)/(6·7·8).
	area, areaT := sum/42, sumT/336
	ea := ec + size*readingRound
	em := r*ec + size*ep + r*size*momentRound
	out := patchReading{
		volume: h / 2 * area, volumeErr: h/2*ea + h*size*readingRound,
		mx: h / 3 * mx, mxErr: h/3*em + h*r*size*readingRound,
		my: h / 3 * my, myErr: h/3*em + h*r*size*readingRound,
		mz: h / 2 * (z*area + h*areaT),
		// z, h and the two products round once more each.
		mzErr:    h/2*(math.Abs(z)+h)*ea + h*(math.Abs(z)+h)*size*readingRound,
		startCap: start / 12, endCap: end / 12, capErr: ec + size*readingRound,
	}
	out.areaLo, out.areaHi = wallArea(p, h, r, 0)
	return out
}

// split halves the patch at the middle of u (axis 0) or t (axis 1).
func (p *floatPatch) split(axis int) (floatPatch, floatPatch) {
	var left, right floatPatch
	for i := range 4 {
		for c := range 2 {
			var w [4]float64
			for k := range 4 {
				if axis == 0 {
					w[k] = p[k][i][c]
				} else {
					w[k] = p[i][k][c]
				}
			}
			a, b, d := (w[0]+w[1])/2, (w[1]+w[2])/2, (w[2]+w[3])/2
			e, f := (a+b)/2, (b+d)/2
			g := (e + f) / 2
			l, r := [4]float64{w[0], a, e, g}, [4]float64{g, f, d, w[3]}
			for k := range 4 {
				if axis == 0 {
					left[k][i][c], right[k][i][c] = l[k], r[k]
				} else {
					left[i][k][c], right[i][k][c] = l[k], r[k]
				}
			}
		}
	}
	return left, right
}

// wallArea brackets ∫∫|S_u × S_t| over one cell. S = (C, z + h·t), so the
// normal is (C_u.y·h, −C_u.x·h, cross(C_u, C_t)), with h the cell's own
// height. A Bernstein field N = Σ b·B has ∫|N| at most mean|b| and at least
// |mean b|. root is the largest coordinate of the whole patch, which bounds
// the rounding of every split.
func wallArea(p *floatPatch, h, root float64, depth int) (float64, float64) {
	var du [3][4][2]float64
	var dt [4][3][2]float64
	var m float64
	for i := range 4 {
		for j := range 4 {
			for c := range 2 {
				if i < 3 {
					du[i][j][c] = 3 * (p[i+1][j][c] - p[i][j][c])
					m = max(m, math.Abs(du[i][j][c]))
				}
				if j < 3 {
					dt[i][j][c] = 3 * (p[i][j+1][c] - p[i][j][c])
					m = max(m, math.Abs(dt[i][j][c]))
				}
			}
		}
	}
	// N has degree (5,5) and C_u degree (2,3), raised in u and then in t.
	var n [6][6][3]float64
	var raised [6][4][2]float64
	for i := range 3 {
		for a := range 4 {
			for j := range 4 {
				raised[i+a][j][0] += areaU[i][a] * du[i][j][1]
				raised[i+a][j][1] -= areaU[i][a] * du[i][j][0]
			}
		}
	}
	for i := range 6 {
		for j := range 4 {
			for b := range 3 {
				n[i][j+b][0] += areaT[j][b] * raised[i][j][0] * h
				n[i][j+b][1] += areaT[j][b] * raised[i][j][1] * h
			}
		}
	}
	for i := range 3 {
		for j := range 4 {
			for a := range 4 {
				for b := range 3 {
					n[i+a][j+b][2] += areaWeights[i][j][a][b] * (du[i][j][0]*dt[a][b][1] - du[i][j][1]*dt[a][b][0])
				}
			}
		}
	}
	var lo, hi float64
	var mean [3]float64
	for i := range 6 {
		for j := range 6 {
			v := n[i][j]
			hi += math.Sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2])
			for c := range 3 {
				mean[c] += v[c]
			}
		}
	}
	hi /= 36
	lo = math.Sqrt(mean[0]*mean[0]+mean[1]*mean[1]+mean[2]*mean[2]) / 36
	// Each split adds at most three rounded halvings to a control point, so a
	// difference is within ed of the exact one.
	ed := float64(6+36*depth) * root * readingRound
	slack := 2*(2*(2*m*ed+ed*ed)+h*ed) + (2*m*m+h*m)*readingRound*8
	if hi-lo <= 2*readingAreaWidth*hi || depth == readingAreaDepth {
		return max(0, lo-slack), hi + slack
	}
	var sumLo, sumHi float64
	low, high := p.split(0)
	for _, half := range [2]*floatPatch{&low, &high} {
		a, b := half.split(1)
		for _, cell := range [2]*floatPatch{&a, &b} {
			// A quarter cell has parameters of its own over half the height,
			// so its integral is the area of its part of the wall.
			l, u := wallArea(cell, h/2, root, depth+1)
			sumLo, sumHi = sumLo+l, sumHi+u
		}
	}
	return sumLo * (1 - readingRound), sumHi * (1 + readingRound)
}

// twistReadings integrates the denoted solid's patches, one row per edge span.
// It returns nil where a proof term is not finite or the volume is not proven
// positive.
func twistReadings(ctx context.Context, patches [][]twistPatch, zs []*big.Rat, origin r3.Vec) *Readings {
	rows := make([][]patchReading, len(patches))
	levels := make([]float64, len(zs))
	for i, z := range zs {
		levels[i] = ratFloat(z)
	}
	if err := twistParallel(ctx, len(patches), func(k int) error {
		row := make([]patchReading, len(patches[k]))
		var p floatPatch
		for i := range patches[k] {
			for a := range 4 {
				// A height span starts on the ring the last one ended on.
				first := 0
				if i > 0 {
					p[a][0], first = p[a][3], 1
				}
				for b := first; b < 4; b++ {
					p[a][b] = [2]float64{ratFloat(patches[k][i][a][b].U), ratFloat(patches[k][i][a][b].V)}
				}
			}
			row[i] = readPatch(&p, levels[i], ratFloat(sub(zs[i+1], zs[i])))
		}
		rows[k] = row
		return nil
	}); err != nil {
		return nil
	}
	var volume, mx, my, mz, areaLo, areaHi float64
	var volumeErr, mxErr, myErr, mzErr, capErr float64
	var volumeAbs, mxAbs, myAbs, mzAbs, capAbs, start, end float64
	count := 0
	for _, row := range rows {
		for i, r := range row {
			count++
			volume, mx, my, mz = volume+r.volume, mx+r.mx, my+r.my, mz+r.mz
			volumeAbs, mxAbs = volumeAbs+math.Abs(r.volume), mxAbs+math.Abs(r.mx)
			myAbs, mzAbs = myAbs+math.Abs(r.my), mzAbs+math.Abs(r.mz)
			volumeErr, mxErr = proofbound.AbsSumUpper(volumeErr, r.volumeErr), proofbound.AbsSumUpper(mxErr, r.mxErr)
			myErr, mzErr = proofbound.AbsSumUpper(myErr, r.myErr), proofbound.AbsSumUpper(mzErr, r.mzErr)
			areaLo, areaHi = areaLo+r.areaLo, areaHi+r.areaHi
			if i == 0 {
				start, capAbs = start+r.startCap, capAbs+math.Abs(r.startCap)
				capErr = proofbound.AbsSumUpper(capErr, r.capErr)
			}
			if i == len(row)-1 {
				end, capAbs = end+r.endCap, capAbs+math.Abs(r.endCap)
				capErr = proofbound.AbsSumUpper(capErr, r.capErr)
			}
		}
	}
	// A naive sum of count terms is within count·2^-53 of its terms' sum.
	slop := float64(count+8) * 0x1p-52
	volumeErr = proofbound.AbsSumUpper(volumeErr, slop*volumeAbs)
	floor := volume - volumeErr
	if !(floor > 0) {
		return nil
	}
	local := [3]float64{mx / volume, my / volume, mz / volume}
	errs := [3]float64{mxErr + slop*mxAbs, myErr + slop*myAbs, mzErr + slop*mzAbs}
	world := [3]float64{origin.X + local[0], origin.Y + local[1], local[2]}
	worst := 0.0
	for c := range 3 {
		// (M ± e)/(V ± ev) is within (e + |M/V|·ev)/(V − ev) of M/V, and the
		// quotient and the origin's addition round once each.
		e := (errs[c]+math.Abs(local[c])*volumeErr)/floor + (math.Abs(local[c])+math.Abs(world[c]))*0x1p-51
		worst = max(worst, e)
	}
	// Each cap is the ring's own section, ½∮cross(C, dC): the start ring is
	// read at t=0 and the end ring at t=1, and both walks are counterclockwise.
	caps := start + end
	area := (areaLo+areaHi)/2 + caps
	areaBound := proofbound.AbsSumUpper((areaHi-areaLo)/2, capErr, slop*(areaHi+capAbs))
	out := &Readings{volume: volume, volumeBound: proofbound.AbsSumUpper(volumeErr),
		area: area, areaBound: areaBound,
		centroid: r3.Vec{X: world[0], Y: world[1], Z: world[2]}, centroidBound: proofbound.Radius3D(worst)}
	for _, v := range [...]float64{out.volume, out.volumeBound, out.area, out.areaBound,
		out.centroidBound, world[0], world[1], world[2]} {
		if math.IsNaN(v) || math.IsInf(v, 0) {
			return nil
		}
	}
	return out
}
