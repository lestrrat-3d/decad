package revolvemesh

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/survey2d"

	"github.com/lestrrat-3d/decad/internal/proofbound"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
)

// RevArcCell is the meridian model of ONE circular chord: the axis-coordinate
// circle the payload's own walk states, restricted to that chord's own angular
// sub-range and matched to the chord by the shared parameter t ∈ [0, 1].
//
//	z(t)   = cU + r·cos(θ0 + t·Δθ)
//	ρ(t)   = cV + r·sin(θ0 + t·Δθ)
//
// Every field is an exact rational read from a float the payload holds, so the
// model itself commits no rounding. It is the payload's own AXIS-coordinate
// circle rather than the exact axis image of the recorded curve, which is the
// same reading a straight cell takes when it measures its meridian length from
// the held samples (RevolveCellAreaSlack). The gap between the two is a
// coordinate-construction displacement bounded by deltaC, and it enters twice:
// the ρ enclosure below is WIDENED by it, and §10.2's per-triangle
// coordinate-stage allowance charges it again over the whole mesh.
type RevArcCell struct {
	CV, Radius, Th0, Dth *big.Rat
}

// RevolveArcChordCell builds the model of chord k of a circular axis walk
// divided into n chords. th0/th1 on an axis walk are the plane walk's own
// angles shifted by the axis rotation, so their difference is the recorded
// sweep and chord k spans [θ0 + k·Δθ, θ0 + (k+1)·Δθ] exactly.
func RevolveArcChordCell(w survey2d.SegmentWalk, k, n int) (*RevArcCell, bool) {
	cV, radius := proofarith.FloatRat(w.CV), proofarith.FloatRat(w.Radius)
	th0, th1 := proofarith.FloatRat(w.Th0), proofarith.FloatRat(w.Th1)
	if cV == nil || radius == nil || th0 == nil || th1 == nil || n <= 0 || radius.Sign() < 0 {
		return nil, false
	}
	dth := new(big.Rat).Quo(new(big.Rat).Sub(th1, th0), new(big.Rat).SetInt64(int64(n)))
	start := new(big.Rat).Add(th0, new(big.Rat).Mul(dth, new(big.Rat).SetInt64(int64(k))))
	return &RevArcCell{CV: cV, Radius: radius, Th0: start, Dth: dth}, true
}

// RevolveArcIntegralSteps is the fixed certified-subdivision budget one
// circular cell's Ecell spends: the common parameter domain's meridian
// direction is cut into this many equal pieces, and every piece is enclosed and
// charged. It is fixed rather than adaptive because tess §10.2 asks for a
// bound under a SHARED FIXED budget, and because the bound each piece
// contributes is already valid at any depth — depth buys tightness, never
// soundness. Thirty-two pieces leave the reading within a few percent of the
// integral it bounds on an ordinary cell, and the second-order allowance
// newArcDensity charges beside them falls as 1/N², so the budget is spent where it
// buys the most.
const RevolveArcIntegralSteps = 32

// RevolveArcCellSlack is agent-docs/tessellation-design.md §10.2's Ecell for one wall
// cell of a CIRCULAR generator, by certified interval subdivision — tess §15's
// second admissible path, and the one T3 takes because the first does not
// exist here.
//
// Over the common domain (t, u) ∈ [0,1]², with t along the meridian chord and u
// across one angular interval, the true patch is
//
//	Ftrue(t, u) = a3 + z(t)·w + ρ(t)·e(φ0 + u·dφ)
//
// and the arc matched to its chord by t has CONSTANT speed r·|Δθ|, so
//
//	Jtrue(t, u) = r·|Δθ|·dφ·ρ(t)
//
// which does not depend on u — the one thing the straight case and this one
// share. The held facet is flat, so Jheld is the constant twice-area on each
// half of the domain the fixed diagonal cuts, exactly as in the straight case.
// What is NOT shared is the difference's shape: ρ(t) is a sinusoid in t, so
// Jtrue − Jheld has no rational root and no closed-form sign decomposition.
//
// So each of the two half-domains is cut into RevolveArcIntegralSteps pieces.
// Each NODE of that subdivision encloses ρ through a certified radian sine
// enclosure, which never compares against π, and one piece's |Jtrue − Jheld| is
// at most the larger of its two nodes' magnitudes plus the proven second-order
// chord allowance (newArcDensity). Multiplying by the exact ∫_a^b w(t) dt of the
// half's own weight and summing gives an upper bound on ∫|Jtrue − Jheld| that
// never cancels: the absolute value is taken inside every piece, so a cell
// whose Jacobian error changes sign — the inner wall of a torus does — is
// charged the sum of both lobes rather than their difference, which is what a
// later boolean retaining one lobe needs.
//
// step encloses |dφ|, twoArea encloses twice each ideal half-triangle's area in
// the order (diagonal-low half, diagonal-high half), and slack is the proven
// departure of this model's ρ from the meridian the record denotes.
func RevolveArcCellSlack(cell RevArcCell, step RevIv, twoArea [2]RevIv, slack float64) (float64, error) {
	density, ok := newArcDensity(cell, step, slack)
	if !ok {
		return 0, ErrRevolveArcCellSlack
	}
	low := density.absIntegral(twoArea[0], RevIv{}, RevolveWeightT)
	high := density.absIntegral(twoArea[1], RevIv{}, RevolveWeightOneMinusT)
	return finiteUpper(RevUp(low + high)), nil
}

// RevolveArcFanSlack is RevolveArcCellSlack for a circular cell with ONE ring
// on the axis — a sphere's polar cell. The held facets are a fan of single
// triangles over the whole unit square with the pole edge collapsed, so
// Jheld = 2A·t for a pole at t = 0 and 2A·(1 − t) for a pole at t = 1, while
// Jtrue keeps the same sinusoidal ρ(t) the quad case has. The subdivision is
// therefore identical with a LINEAR held density in place of a constant one.
func RevolveArcFanSlack(cell RevArcCell, poleFirst bool, step, twoArea RevIv, slack float64) (float64, error) {
	density, ok := newArcDensity(cell, step, slack)
	if !ok {
		return 0, ErrRevolveArcCellSlack
	}
	held, slope := RevIv{}, twoArea
	if !poleFirst {
		held, slope = twoArea, RevIv{-twoArea.Hi, -twoArea.Lo}
	}
	return finiteUpper(density.absIntegral(held, slope, RevolveWeightOne)), nil
}

// The three weights arcDensity.absIntegral integrates against: the whole unit interval, and the two halves the fixed
// cell diagonal cuts the unit square into.
const (
	RevolveWeightOne = iota
	RevolveWeightT
	RevolveWeightOneMinusT
)

// arcDensity encloses one circular cell's true density scale·ρ at every node of the fixed subdivision. extra is the
// allowance each piece is charged beside its nodes.
type arcDensity struct {
	nodes [RevolveArcIntegralSteps + 1]RevIv
	extra float64
}

// newArcDensity encloses r·|Δθ|·|dφ|·ρ at the nodes. The factor is a MAGNITUDE, whichever way the arc or the sweep runs.
//
// Nothing here compares against π. Two proofbound.RadSinCosInterval calls enclose the starting angle and one step, and
// the addition identities carry float intervals rounded outward from one node to the next.
//
// The allowance composes two independent terms, both scaled by the density's own factor. The first is elementary and
// needs no monotonicity argument: over one piece of width h = 1/N in t, ρ's second derivative is at most r·Δθ², and a
// twice-differentiable function departs from the chord through its own two endpoints by at most max|f”|·h²/8. Reading the
// NODES and charging that term is what makes the fixed budget worth spending: a whole-span enclosure would widen by the
// first-order h instead. The second is slack, how far the true meridian may sit from the model at all. It is kept out of
// the curvature argument because a displacement of the true meridian is not required to be smooth.
func newArcDensity(cell RevArcCell, step RevIv, slack float64) (arcDensity, bool) {
	var out arcDensity
	const n = RevolveArcIntegralSteps
	if proofbound.IsNonFinite(slack) || slack < 0 || cell.Radius.Sign() < 0 {
		return out, false
	}
	sinIv, cosIv, ok := proofbound.RadSinCosInterval(cell.Th0)
	if !ok {
		return out, false
	}
	stepSinIv, stepCosIv, ok := proofbound.RadSinCosInterval(new(big.Rat).Quo(cell.Dth, big.NewRat(n, 1)))
	if !ok {
		return out, false
	}
	sin, cos, stepSin, stepCos := RevIvOf(sinIv), RevIvOf(cosIv), RevIvOf(stepSinIv), RevIvOf(stepCosIv)
	center, radius := RevIvOf(proofbound.PointInterval(cell.CV)), RevIvOf(proofbound.PointInterval(cell.Radius))
	turn := RevIvAbs(RevIvOf(proofbound.PointInterval(cell.Dth)))
	speed := RevIvMul(radius, turn)
	scale := RevIvMul(RevIvAbs(step), speed)
	bulge := RevUp(mulUp(speed.Hi, turn.Hi) / (8 * n * n))
	out.extra = mulUp(scale.Hi, RevUp(bulge+slack))
	for i := range out.nodes {
		out.nodes[i] = RevIvMul(scale, RevIvAdd(center, RevIvMul(radius, sin)))
		sin, cos = RevIvAdd(RevIvMul(sin, stepCos), RevIvMul(cos, stepSin)),
			RevIvSub(RevIvMul(cos, stepCos), RevIvMul(sin, stepSin))
	}
	return out, true
}

var ErrRevolveArcCellSlack = fmt.Errorf(`%w: a circular revolve cell states no enclosure of the area its held facets and the patch they stand for differ by`, decaderr.ErrUnsupported)

// absIntegral bounds ∫₀¹ |scale·ρ(t) − (held + slope·t)|·w(t) dt
// upward over the fixed subdivision. One piece is charged the larger of its
// two nodes' magnitudes plus the density's own allowance, times the exact
// integral of the weight over that piece, so the answer is an upper bound at
// any depth and nothing cancels between pieces.
func (d *arcDensity) absIntegral(held, slope RevIv, weight int) float64 {
	const n = RevolveArcIntegralSteps
	magnitude := func(i int) float64 {
		at := held
		if slope != (RevIv{}) {
			t := float64(i) / n
			at = RevIvAdd(held, RevIvMul(slope, RevIv{t, t}))
		}
		return RevIvAbs(RevIvSub(d.nodes[i], at)).Hi
	}
	total, prev := 0.0, magnitude(0)
	for i := range n {
		next := magnitude(i + 1)
		// Each weight integrates over the piece to an integer over 2N².
		share := 2 * n
		switch weight {
		case RevolveWeightT:
			share = 2*i + 1
		case RevolveWeightOneMinusT:
			share = 2*n - 2*i - 1
		}
		total = RevUp(total + mulUp(RevUp(max(prev, next)+d.extra), float64(share)))
		prev = next
	}
	return RevUp(total / (2 * n * n))
}

// IntervalAbsSpan is the enclosure of |x| for x in the given enclosure.
func IntervalAbsSpan(a proofbound.RatInterval) proofbound.RatInterval {
	if a.Lo.Sign() >= 0 {
		return a
	}
	if a.Hi.Sign() <= 0 {
		return proofbound.IntervalNeg(a)
	}
	return proofbound.Interval(new(big.Rat), proofbound.IntervalAbsUpper(a))
}

var ErrRevolveStationEnclosure = fmt.Errorf(`%w: a revolve meridian chord station states no enclosure of the axis coordinates its record denotes`, decaderr.ErrUnsupported)

// ChordSegmentArea is a PROVEN upper bound on the total area of the n circular
// segments between one circular walk's arc and its chords — the area a partial
// cap's curved trim omits (agent-docs/tessellation-design.md §10.2), and the circular
// twin of tessellation.ChordSagitta.
//
// One subarc of angle φ = θ/n cuts off (r²/2)(φ − sin φ), and sin φ ≥ φ − φ³/6
// on the whole non-negative axis — the elementary alternating-series bound, not
// a derived one — so that segment is at most r²φ³/12 and the n of them sum to
// r²θ³/(12 n²). Like tessellation.ChordSagitta it therefore needs no trig call, carries none
// of Sin's missing ulp contract, and does not move with FMA contraction between
// architectures. Every product is outward-rounded and the single division is
// rounded outward once; the denominator 12 n² is left exact, since every
// admitted n keeps it far inside float64's exact-integer range and rounding a
// DIVISOR outward would tighten the quotient, the wrong direction.
func ChordSegmentArea(radius, sweep float64, n int) float64 {
	if n <= 0 || sweep < 0 || proofbound.IsNonFinite(radius) || proofbound.IsNonFinite(sweep) {
		return math.Inf(1)
	}
	if radius <= 0 || sweep == 0 {
		return 0
	}
	denom := 12 * float64(n) * float64(n)
	if denom <= 0 || proofbound.IsNonFinite(denom) {
		return 0
	}
	cube := proofbound.ProductUpper(sweep, proofbound.ProductUpper(sweep, sweep))
	return proofbound.UpRound(proofbound.ProductUpper(proofbound.ProductUpper(radius, radius), cube) / denom)
}
