package tessellation

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/freeform"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// ChordWalkMin is agent-docs/tessellation-design.md §3's default walk minimum: a
// whole closed curve needs at least three chords to bound a polygon, and every
// other walk needs one. A revolve meridian has a third case of its own
// (revolvesampling.MeridianMin), which is why the minimum is ChordCount's parameter
// rather than a property it reads off the walk.
func ChordWalkMin(w survey2d.SegmentWalk) int {
	if w.Closed {
		return 3
	}
	return 1
}

// ChordCount picks the number of chords for a circular walk so ChordSagitta's
// PROVEN bound on each chord's sagitta stays within tol, and returns that
// bound. Every accept/reject below reads ChordSagitta, never the true
// sagitta r·(1 − cos(Δθ/2)) it encloses. The per-chord angle never exceeds π,
// so consecutive samples are always distinct.
//
// nMin is the walk's own minimum count (ChordWalkMin, or revolvesampling.MeridianMin for
// a revolve meridian). agent-docs/tessellation-design.md §3 asks for it to be tried
// FIRST: when its own sagitta already fits the budget it is the answer, and the
// inverse below — which is undefined for a budget at or above 2r — is never
// evaluated at all.
func ChordCount(w survey2d.SegmentWalk, tol float64, nMin int) (int, float64, error) {
	return chordCount(w, tol, nMin, nil)
}

// ChordCountWithBudget charges each sagitta check to the caller's work budget.
func ChordCountWithBudget(w survey2d.SegmentWalk, tol float64, nMin int, budget *proofbound.WorkBudget) (int, float64, error) {
	return chordCount(w, tol, nMin, budget)
}

func chordCount(w survey2d.SegmentWalk, tol float64, nMin int, budget *proofbound.WorkBudget) (int, float64, error) {
	sweep := math.Abs(w.Th1 - w.Th0)
	if nMin < 1 {
		nMin = 1
	}
	if nMin > freeform.MaxChordsPerWalk {
		return 0, 0, freeform.ErrTooManyChords
	}
	if budget != nil {
		if err := budget.Step(); err != nil {
			return 0, 0, err
		}
	}
	if s := ChordSagitta(w.Radius, sweep, nMin); s <= tol {
		return nMin, s, nil
	}
	maxD := math.Pi
	if tol < w.Radius {
		// The TRUE sagitta 2r·sin²(Δθ/4) inverts to Δθ_max = 4·asin(√(tol/2r))
		// — the stable inverse: acos(1 − tol/r) rounds to zero for tiny tol
		// and would seed an unbounded walk-up. It seeds the search only; the
		// walk-up below decides on ChordSagitta's larger proven figure, so
		// this seed can land one chord short and is corrected there.
		maxD = 4 * math.Asin(math.Sqrt(tol/(2*w.Radius)))
	}
	// A tolerance this fine asks for more chords than any mesh can hold;
	// the intent cannot be built, so it is refused outright (evaluator §2).
	// The cap is enforced again after ceil and inside the walk-up: rounding
	// can push n past a precheck that barely admitted it.
	if maxD == 0 || sweep/maxD > freeform.MaxChordsPerWalk {
		return 0, 0, freeform.ErrTooManyChords
	}
	n := max(int(math.Ceil(sweep/maxD)), nMin)
	if n > freeform.MaxChordsPerWalk {
		return 0, 0, freeform.ErrTooManyChords
	}
	// The returned sagitta is a PROVEN bound, so it may never exceed the
	// asked tolerance: float rounding in the asin/ceil path can land one
	// chord short at a threshold value. Each increment strictly shrinks the
	// sagitta toward zero, so the walk-up terminates.
	if budget != nil {
		if err := budget.Step(); err != nil {
			return 0, 0, err
		}
	}
	s := ChordSagitta(w.Radius, sweep, n)
	for s > tol && sweep > 0 {
		if n == freeform.MaxChordsPerWalk {
			return 0, 0, freeform.ErrTooManyChords
		}
		n++
		if budget != nil {
			if err := budget.Step(); err != nil {
				return 0, 0, err
			}
		}
		s = ChordSagitta(w.Radius, sweep, n)
	}
	return n, s, nil
}

// ChordSagitta is a PROVEN upper bound on the sagitta 2r·sin²(Δθ/4) a chord
// subtends when a circular walk of the given sweep is split into n equal
// chords — agent-docs/tessellation-design.md §3's published sagitta, and the
// single owner of ChordCount's walk-up step, so a later caller measuring the
// SAME quantity for a hand-chorded fixture reads the identical closed form
// rather than a second copy of it.
//
// It never calls math.Sin. sin(x) <= x for every x >= 0 — the tangent line
// to sin at the origin lies above the curve on the whole nonnegative axis,
// an elementary inequality, not a derived one — so with x = sweep/(4n),
// 2r·sin²(x) <= 2r·x² = r·sweep²/(8n²). That bound needs no trig call at
// all, so it carries none of Sin's own missing ulp contract (Go publishes
// none) and none of the FMA-contraction difference between amd64 and arm64
// a Sin-based formula would expose: every operation below is an ordinary
// multiply or divide, each individually outward-rounded, the same
// single-operation proof every other bound in this package rests on.
//
// The denominator 8n² is computed with PLAIN arithmetic, never
// outward-rounded: for every n this package ever calls with (n <=
// freeform.MaxChordsPerWalk = 1<<14, so 8n² <= 2^31, far under float64's 2^53
// exact-integer range) the computation commits no rounding at all, and
// outward-rounding a DENOMINATOR would move the bound the WRONG way — a
// larger denominator gives a SMALLER, tighter, and here unproven quotient.
// The numerator r·sweep² is outward-rounded through proofbound.ProductUpper, and the
// one division is outward-rounded by a final proofbound.UpRound, exactly the
// single-operation margin proofbound.ProductUpper already applies to a multiply.
//
// That float chain is a proven upper bound wherever it lands on a positive
// value, and it is the only thing this helper publishes there. What it may
// NOT do is answer ZERO for a positive r·sweep²/(8n²): rounding outward
// cannot rescue an UNDERFLOW, since proofbound.UpRound leaves 0 alone, and both the
// sweep·sweep product and the final quotient can reach 0 from operands that
// are each positive. ChordCount hands this figure on as the walk's proven
// sagitta and [Mesh.Bound] publishes it, so a zero there would claim an
// exact chording for a nonzero deviation and would end ChordCount's walk-up
// loop on a false reading. A non-positive answer from the float chain
// therefore falls through to exactChordSagitta, which states the same bound
// over the rationals.
//
// The bound sits above the true sagitta by the factor (x/sin x)² — about
// 1.0000126 at a typical fine chording (90 degrees over 64 stations) and
// π²/9 in the coarsest case a closed walk can reach (n=3 on a full circle). Two
// consequences reach a caller, and [Body.Tessellate]'s doc comment owns
// both in the caller's own terms: [Mesh.Bound] reads by that factor above
// the deviation the chords take, and ChordCount's walk-up settles on a
// slightly larger n than the true sagitta alone would need — up to and
// including hitting freeform.MaxChordsPerWalk and returning freeform.ErrTooManyChords for a
// tol within (x/sin x)²−1 of the finest chording the cap admits. Both are
// the safe direction: a finer mesh, or a typed refusal, never a coarser
// mesh under a claim this package cannot prove.
func ChordSagitta(radius, sweep float64, n int) float64 {
	if n <= 0 || sweep < 0 {
		// A non-positive n or a negative sweep would otherwise read as
		// sagitta 0 — proofbound.ProductUpper(sweep, sweep) already zeroes a negative
		// sweep — which UNDERSTATES the true, positive sagitta rather than
		// falsifying the claim (proofbound.CutDisplacementAllow's own rule: an absent
		// bound must never read as a small one).
		return math.Inf(1)
	}
	if radius < 0 {
		// The true sagitta r·(1−cos) is itself non-positive for a negative
		// radius, so 0 is a valid (if unattained) upper bound here — no
		// refusal needed.
		return 0
	}
	if proofbound.IsNonFinite(radius) || proofbound.IsNonFinite(sweep) {
		// A non-finite claim states no bound at all. It refuses with +Inf for
		// the same reason the two arms above do, rather than carrying the NaN
		// the arithmetic below would otherwise publish as a bound.
		return math.Inf(1)
	}
	denom := 8 * float64(n) * float64(n)
	if denom <= 0 || proofbound.IsNonFinite(denom) {
		// 8n² saturated, so the true bound r·sweep²/(8n²) is itself driven to
		// zero and 0 remains an upper bound.
		return 0
	}
	if radius == 0 || sweep == 0 {
		// The true sagitta is exactly zero, and so is its bound.
		return 0
	}
	if s := proofbound.UpRound(proofbound.ProductUpper(radius, proofbound.ProductUpper(sweep, sweep)) / denom); s > 0 {
		return s
	}
	return exactChordSagitta(radius, sweep, n)
}

// exactChordSagitta states ChordSagitta's own r·sweep²/(8n²) over the
// RATIONALS, for the one case its float chain cannot: a POSITIVE bound whose
// float evaluation underflows to zero. Two independent sites in that chain can
// underflow — sweep·sweep can fall below the smallest denormal on its own, and
// the final quotient can land on zero from a numerator that survived — and this
// helper covers both, because it is reached from the PUBLISHED value rather
// than from either site.
//
// radius and sweep are float64 and therefore exact rationals, and 8n² is an
// exact integer for every positive n, so the quotient here is the EXACT bound
// with no rounding anywhere in it. proofbound.RatFloatUp then rounds that one value
// outward, which answers the smallest positive float64 — never zero — for a
// bound too small for float64 to represent.
func exactChordSagitta(radius, sweep float64, n int) float64 {
	num := new(big.Rat).Mul(proofarith.FloatRat(radius), new(big.Rat).Mul(proofarith.FloatRat(sweep), proofarith.FloatRat(sweep)))
	nRat := new(big.Rat).SetInt64(int64(n))
	denom := new(big.Rat).Mul(new(big.Rat).SetInt64(8), new(big.Rat).Mul(nRat, nRat))
	return proofbound.RatFloatUp(num.Quo(num, denom))
}

// WalkWallSlack is the WALL half of WalkAreaSlack: a PROVEN upper bound on the
// area one circular walk's side face loses by standing on n chords instead of
// its arc, (arc − chords) × h = 2rn·(y − sin y)·h with y = θ/(2n).
func WalkWallSlack(w survey2d.SegmentWalk, n int, h float64) float64 {
	radius, sweep, ok := walkUppers(w, n)
	if !ok {
		return math.Inf(1)
	}
	count := float64(n)
	gap := sineGapUpper(proofbound.DivUpper(sweep, 2*count))
	return proofbound.ProductUpper(proofbound.ProductUpper(proofbound.ProductUpper(2*count, radius), gap), h)
}

// WalkSegmentArea is the PLANAR half of WalkAreaSlack, stated on its own
// because two proofs read it: the caps' own area slack reads it twice (one per
// cap), and agent-docs/tessellation-reach-design.md §3's occupied-volume term reads it
// once per walk against the sweep height.
//
// It is a PROVEN upper bound on the sum Σ a_c of the n circular segments between
// one circular walk's arc and its chords, (r²/2)·n·(x − sin x) with x = θ/n for a
// walk of radius r sweeping θ. The chorded section differs from the section it
// denotes by exactly those segments, so the prism between two levels differs from
// the prism it denotes by their sum times the sweep height — an area a hole gains
// and an outline loses, summed in ABSOLUTE value here because occupied volume
// admits no cancellation (agent-docs/tessellation-design.md §2).
func WalkSegmentArea(w survey2d.SegmentWalk, n int) float64 {
	radius, sweep, ok := walkUppers(w, n)
	if !ok {
		return math.Inf(1)
	}
	gap := sineGapUpper(proofbound.DivUpper(sweep, float64(n)))
	// Halving the count is exact. Halving the square would round a subnormal to zero.
	return proofbound.ProductUpper(proofbound.ProductUpper(proofbound.ProductUpper(radius, radius), float64(n)/2), gap)
}

// walkUppers bounds the radius and the sweep a circular walk denotes from above.
// The held radius carries RadiusBound. Length, where the walk states it, is
// within LengthBound of the denoted radius times the denoted sweep. That bounds
// the sweep alone, also where both held angles round to one value; without it,
// the held angles carry an allowance for the few rounded operations on a turn
// that gave them. ok is false for a walk or a count that states no bound.
func walkUppers(w survey2d.SegmentWalk, n int) (float64, float64, bool) {
	if n <= 0 || proofbound.IsNonFinite(w.Radius) || proofbound.IsNonFinite(w.Th0) || proofbound.IsNonFinite(w.Th1) {
		return 0, 0, false
	}
	if w.Radius <= 0 {
		return 0, 0, true
	}
	radius := proofbound.AbsSumUpper(w.Radius, w.RadiusBound)
	sweep := proofbound.AbsSumUpper(w.Th1-w.Th0, proofbound.ProductUpper(0x1p-48, proofbound.AbsSumUpper(w.Th0, w.Th1)))
	if lower := math.Nextafter(w.Radius-w.RadiusBound, 0); (w.Length > 0 || w.LengthBound > 0) && lower > 0 {
		sweep = max(sweep, proofbound.DivUpper(proofbound.AbsSumUpper(w.Length, w.LengthBound), lower))
	} else {
		sweep = proofbound.AbsSumUpper(sweep, 0x1p-45)
	}
	return radius, sweep, !proofbound.IsNonFinite(radius) && !proofbound.IsNonFinite(sweep)
}

// sineGapUpper is a PROVEN upper bound on x − sin x for x ≥ 0. Subtracting the
// two floats would lose the whole value to rounding for a small x, and could
// land below it.
//
// x − sin x = (x³/6)·S with S = 1 − t/20·(1 − t/42·(1 − t/72·(…))) and t = x².
// Term k+1 of S is term k times t/((2k+4)(2k+5)), so for t < 20 the terms
// alternate and shrink, and a sum that ends on a positive term is at least S.
// This one ends on the ninth. Each level's value lies in [0, 1], and its three
// rounded operations and the level inside it, scaled by at most 1, leave under
// 2⁻⁴⁸ in all; 2⁻⁴⁶ covers that. The conversions keep a fused multiply-add out,
// so every architecture gives the same bits. S ≤ 1 for every x, because
// sin x ≥ x − x³/6.
func sineGapUpper(x float64) float64 {
	cube := proofbound.DivUpper(proofbound.ProductUpper(proofbound.ProductUpper(x, x), x), 6)
	t := float64(x * x)
	if !(t < 20) {
		return cube
	}
	s := 1.0
	for _, d := range [...]float64{342, 272, 210, 156, 110, 72, 42, 20} {
		s = 1 - float64(float64(t/d)*s)
	}
	return proofbound.ProductUpper(cube, min(1, s+0x1p-46))
}
