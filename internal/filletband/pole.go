package filletband

import (
	"math"
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/units"
)

// This file is agent-docs/modify-design.md Part L §5.10, the LF9′ pole corner:
// an inward arc whose record lies within a stated distance of an exact LF9
// corner, built as the LF9 sphere and charged for the distance. PoleRead
// decides the class (Table PL's gates A1–A9) in exact rational arithmetic
// over the record's floats and states the corner's charges. No gate admits on
// a residual: each is a statement of the class, and §5.10's bounds hold for
// every record inside it.

// PoleTerms are one LF9′ arc's charges (§5.10). Every number is rounded
// upward once.
type PoleTerms struct {
	// Walk is the arc's walk index in its loop.
	Walk int
	// Centre is the arc's recorded centre C, the pole.
	Centre Point
	// Eta is η, the record's distance from the exact LF9 corner, and Kappa
	// the kernel's apex factor κ.
	Eta, Kappa float64
	// Window is ρ_w, the radius about C inside which the loop holds only the
	// arc and its two neighbours.
	Window float64
	// Reach is σ_pole, the per-patch reach of every patch beside the corner.
	Reach float64
	// Level is L_pole, the level-length term per corner.
	Level float64
	// Strip is ΔA_pole, the strip-area allowance at every offset; the
	// volume allowance is r·Strip.
	Strip float64
	// Normal is N_pole, the normal turn beside the corner.
	Normal *big.Rat
	// Meridian is X_pole, the meridian excess at each of the two corners.
	Meridian float64
}

// Pole refusal reasons (Table SF, SF1).
const (
	poleNeighbourWhy = `an LF9′ corner beside a circular wall, which this evaluator's pole bounds do not cover yet`
	poleKinkWhy      = `an LF9′ arc whose neighbour meets it with a kink above the LF5′ threshold`
	polePositionWhy  = `an LF9′ neighbour that does not touch the sphere`
	poleAngleWhy     = `an LF9′ arc that sweeps more than 120° or less than 30°`
	poleWindowWhy    = `another wall within the LF9′ window`
	poleRecordWhy    = `an LF9′ arc or neighbour whose recorded ends are not exact`
)

// poleKinkSin2 is A5's threshold on the squared sine of a kink, the LF5′ one.
var poleKinkSin2 = new(big.Rat).SetFrac(big.NewInt(1), new(big.Int).Lsh(big.NewInt(1), 64))

// PoleCandidate reports whether walk i is an LF9′ candidate (gates A1 and
// A3): an open, inward (counter-clockwise), single-segment circular walk that
// is not an exact LF9 sphere and whose recorded ends both lie within
// Δ = r·2⁻⁴⁰ of the fillet radius about the recorded centre. A walk that is
// not a candidate keeps today's reading and its refusals.
func PoleCandidate(w survey2d.SideWalk, r float64) bool {
	if !w.IsCircular() || w.Closed || w.Th1 <= w.Th0 || len(w.Segs) != 1 || !(r > 0) || math.IsInf(r, 1) {
		return false
	}
	if SphereWalk(w, r) {
		return false
	}
	c, s, e, ok := arcPoints(w)
	if !ok {
		return false
	}
	rr, delta := proofarith.FloatRat(r), poleDelta(r)
	return nearRadius(s.sub(c), rr, delta) && nearRadius(e.sub(c), rr, delta)
}

// PoleRead reads walk i of the loop as an LF9′ arc (§5.10). ok is false when
// the walk is not a candidate (PoleCandidate); why names the SF1 reason when
// it is a candidate that a gate refuses. A2 (a complete cap loop at rDelta =
// 0) belongs to the caller, and so does A9's test against the face's other
// loops (PoleWindowClear).
func PoleRead(walks []survey2d.SideWalk, i int, r float64) (terms PoleTerms, ok bool, why string) {
	n := len(walks)
	if i < 0 || i >= n || !PoleCandidate(walks[i], r) {
		return PoleTerms{}, false, ""
	}
	if n < 3 {
		return PoleTerms{}, true, poleWindowWhy
	}
	prev, next := walks[(i+n-1)%n], walks[(i+1)%n]
	if !prev.IsLine() || !next.IsLine() {
		return PoleTerms{}, true, poleNeighbourWhy
	}
	c, s, e, okA := arcPoints(walks[i])
	pS, pE, okP := linePoints(prev)
	nS, nE, okN := linePoints(next)
	if !okA || !okP || !okN {
		return PoleTerms{}, true, poleRecordWhy
	}
	rr, delta := proofarith.FloatRat(r), poleDelta(r)

	// A5: the arc's tangents at S and E against the straight walks'.
	dP, dN := pE.sub(pS), nE.sub(nS)
	tS, tE := s.sub(c).perp(), e.sub(c).perp()
	if !smallKink(dP, tS) || !smallKink(tE, dN) {
		return PoleTerms{}, true, poleKinkWhy
	}

	// A6: each straight carrier within Δ of radius r about C, on C's side,
	// with its shared end within r·2⁻³² of C's foot.
	gP, sP, okGP := straightGap(c, pE, dP, rr, delta)
	gN, sN, okGN := straightGap(c, nS, dN, rr, delta)
	if !okGP || !okGN {
		return PoleTerms{}, true, polePositionWhy
	}

	// A8: the arc's sweep at most 2π/3; the normal cone between 30° and 120°.
	u, v := s.sub(c), e.sub(c)
	x, d := u.cross(v), u.dot(v)
	if x.Sign() <= 0 || (d.Sign() < 0 && !atMostQuarter(d, u.dot(u), v.dot(v), 4, 1)) {
		return PoleTerms{}, true, poleAngleWhy
	}
	cn := dP.dot(dN) // cos α_n·|dP||dN|
	pp, nn := dP.dot(dP), dN.dot(dN)
	if cn.Sign() > 0 && !atMostQuarter(cn, pp, nn, 4, 3) {
		return PoleTerms{}, true, poleAngleWhy
	}
	if cn.Sign() < 0 && !atMostQuarter(cn, pp, nn, 4, 1) {
		return PoleTerms{}, true, poleAngleWhy
	}

	// The gap terms and η (§5.10 2.2).
	eS, eE := radiusGapUp(u, rr), radiusGapUp(v, rr)
	eM := proofbound.ProductUpper(3*r, math.Max(meridianSin2Up(prev, dP), meridianSin2Up(next, dN)))
	eta0 := proofbound.AbsSumUpper(math.Max(math.Max(eS, eE), math.Max(gP, gN)), eM)
	sBar := math.Max(sP, sN)
	eta := proofbound.AbsSumUpper(eta0, proofbound.DivUpper(proofbound.ProductUpper(2, proofbound.ProductUpper(sBar, sBar)), r))
	if !(eta <= r*0x1p-37) {
		return PoleTerms{}, true, polePositionWhy
	}

	// κ = 1/c, c² = (1 + cos α_n)/2 read downward.
	kappa, okK := straightKappa(cn, pp, nn)
	if !okK {
		return PoleTerms{}, true, poleAngleWhy
	}
	rhoP := proofbound.ProductUpper(proofbound.AbsSumUpper(kappa, 16), eta)
	if !(proofbound.ProductUpper(8, sBar) <= rhoP) && sBar > 0 {
		return PoleTerms{}, true, polePositionWhy
	}

	// A9 inside the loop: every other walk keeps ρ_w from C, and the
	// neighbours' far ends lie outside B(C, ρ_w).
	window := proofbound.AbsSumUpper(4*r, proofbound.ProductUpper(4, eta))
	w2 := new(big.Rat).Mul(proofarith.FloatRat(window), proofarith.FloatRat(window))
	if outside := pS.sub(c); outside.dot(outside).Cmp(w2) <= 0 {
		return PoleTerms{}, true, poleWindowWhy
	}
	if outside := nE.sub(c); outside.dot(outside).Cmp(w2) <= 0 {
		return PoleTerms{}, true, poleWindowWhy
	}
	for j := range n {
		if j == i || j == (i+n-1)%n || j == (i+1)%n {
			continue
		}
		if !walkClear(walks[j], c, w2) {
			return PoleTerms{}, true, poleWindowWhy
		}
	}

	delta2 := radiusStepUp(u, v)
	terms = PoleTerms{
		Walk:     i,
		Centre:   Point{U: walks[i].CU, V: walks[i].CV},
		Eta:      eta,
		Kappa:    kappa,
		Window:   window,
		Reach:    proofbound.ProductUpper(100, eta),
		Level:    poleLevel(r, eta, rhoP, sBar, delta2, math.Sqrt(math.Max(meridianSin2Up(prev, dP), meridianSin2Up(next, dN)))),
		Strip:    poleStrip(r, eta, gP, gN, sP, sN),
		Normal:   poleNormal(r, eta, kappa, sBar, delta2),
		Meridian: proofbound.AbsSumUpper(proofbound.ProductUpper(3, rhoP), proofbound.ProductUpper(2, eta)),
	}
	return terms, true, ""
}

// poleDelta is Δ = r·2⁻⁴⁰, exact.
func poleDelta(r float64) *big.Rat {
	q := proofarith.FloatRat(r)
	return q.Quo(q, new(big.Rat).SetInt(new(big.Int).Lsh(big.NewInt(1), 40)))
}

// arcPoints are a circular walk's recorded centre and ends, each read
// verbatim (zero endpoint bounds).
func arcPoints(w survey2d.SideWalk) (c, s, e ratVec, ok bool) {
	if w.StartBound != (proofbound.WalkEndBound{}) || w.EndBound != (proofbound.WalkEndBound{}) || w.CVBound != 0 {
		return ratVec{}, ratVec{}, ratVec{}, false
	}
	var err error
	if c, err = ratPoint(Point{U: w.CU, V: w.CV}); err != nil {
		return ratVec{}, ratVec{}, ratVec{}, false
	}
	if s, err = ratPoint(Point{U: w.StartU, V: w.StartV}); err != nil {
		return ratVec{}, ratVec{}, ratVec{}, false
	}
	if e, err = ratPoint(Point{U: w.EndU, V: w.EndV}); err != nil {
		return ratVec{}, ratVec{}, ratVec{}, false
	}
	return c, s, e, true
}

// linePoints are a straight walk's recorded ends.
func linePoints(w survey2d.SideWalk) (s, e ratVec, ok bool) {
	if w.StartBound != (proofbound.WalkEndBound{}) || w.EndBound != (proofbound.WalkEndBound{}) {
		return ratVec{}, ratVec{}, false
	}
	var err error
	if s, err = ratPoint(Point{U: w.StartU, V: w.StartV}); err != nil {
		return ratVec{}, ratVec{}, false
	}
	if e, err = ratPoint(Point{U: w.EndU, V: w.EndV}); err != nil {
		return ratVec{}, ratVec{}, false
	}
	return s, e, s.sub(e).dot(s.sub(e)).Sign() > 0
}

// nearRadius reports (r − Δ)² ≤ |a|² ≤ (r + Δ)².
func nearRadius(a ratVec, r, delta *big.Rat) bool {
	return withinRadius(a.dot(a), r, delta)
}

func withinRadius(q2, r, delta *big.Rat) bool {
	lo := new(big.Rat).Sub(r, delta)
	hi := new(big.Rat).Add(r, delta)
	return q2.Cmp(lo.Mul(lo, lo)) >= 0 && q2.Cmp(hi.Mul(hi, hi)) <= 0
}

// smallKink reports that a and b point the same way with sin² of the angle
// between them at most 2⁻⁶⁴ (A5).
func smallKink(a, b ratVec) bool {
	if a.dot(b).Sign() <= 0 {
		return false
	}
	cr := a.cross(b)
	lhs := new(big.Rat).Mul(cr, cr)
	rhs := new(big.Rat).Mul(a.dot(a), b.dot(b))
	return lhs.Cmp(rhs.Mul(rhs, poleKinkSin2)) <= 0
}

// atMostQuarter reports num·q² ≤ den·|a|²|b|² for q = d, with d·num/den the
// squared-cosine test of A8: 4d² ≤ |u|²|v|² is (4, 1), 4d² ≤ 3|u|²|v|² is (4, 3).
func atMostQuarter(d, aa, bb *big.Rat, num, den int64) bool {
	lhs := new(big.Rat).Mul(d, d)
	lhs.Mul(lhs, big.NewRat(num, 1))
	rhs := new(big.Rat).Mul(aa, bb)
	rhs.Mul(rhs, big.NewRat(den, 1))
	return lhs.Cmp(rhs) <= 0
}

// straightGap is a straight neighbour's |g| and s (§5.10 2.2) as upper
// floats: X is its end shared with the arc and d its walking direction. ok is
// false when the carrier is not within Δ of radius r about C, C is not on its
// material side, or s exceeds r·2⁻³² (A6).
func straightGap(c, x, d ratVec, r, delta *big.Rat) (g, s float64, ok bool) {
	dd := d.dot(d)
	xc := x.sub(c)
	cr := xc.cross(d)
	// C on the material side: the walk keeps its material on the left, so
	// d × (C − X) > 0.
	if d.cross(c.sub(x)).Sign() <= 0 {
		return 0, 0, false
	}
	dist2 := new(big.Rat).Quo(new(big.Rat).Mul(cr, cr), dd)
	if !withinRadius(dist2, r, delta) {
		return 0, 0, false
	}
	along := xc.dot(d)
	s2 := new(big.Rat).Quo(new(big.Rat).Mul(along, along), dd)
	sMax := new(big.Rat).Quo(r, new(big.Rat).SetInt(new(big.Int).Lsh(big.NewInt(1), 32)))
	if s2.Cmp(new(big.Rat).Mul(sMax, sMax)) > 0 {
		return 0, 0, false
	}
	g = rootGapUp(dist2, r)
	s = proofbound.RatSqrtUp(s2)
	return g, s, !proofbound.IsNonFinite(g) && !proofbound.IsNonFinite(s)
}

// rootGapUp bounds |√q2 − r| from above as |q2 − r²|/(√q2↓ + r).
func rootGapUp(q2, r *big.Rat) float64 {
	diff := new(big.Rat).Sub(q2, new(big.Rat).Mul(r, r))
	diff.Abs(diff)
	if diff.Sign() == 0 {
		return 0
	}
	den := new(big.Rat).Add(proofarith.FloatRat(proofbound.RatSqrtDown(q2)), r)
	return proofbound.RatFloatUp(diff.Quo(diff, den))
}

// radiusGapUp is e = ||a| − r| rounded upward.
func radiusGapUp(a ratVec, r *big.Rat) float64 { return rootGapUp(a.dot(a), r) }

// radiusStepUp is δ̄ = ||v| − |u|| rounded upward, the arc's radial step at E.
func radiusStepUp(u, v ratVec) float64 {
	uu, vv := u.dot(u), v.dot(v)
	diff := new(big.Rat).Sub(vv, uu)
	diff.Abs(diff)
	if diff.Sign() == 0 {
		return 0
	}
	den := new(big.Rat).Add(proofarith.FloatRat(proofbound.RatSqrtDown(uu)), proofarith.FloatRat(proofbound.RatSqrtDown(vv)))
	return proofbound.RatFloatUp(diff.Quo(diff, den))
}

// meridianSin2Up is sin²ε_m for the meridian beside straight walk w: the
// exact squared sine of the angle between the float unit tangent the build
// gives the meridian's axis (WalkTangent) and the walk's exact direction d,
// rounded upward.
func meridianSin2Up(w survey2d.SideWalk, d ratVec) float64 {
	tu, tv := WalkTangent(w)
	t := ratVec{proofarith.FloatRat(tu), proofarith.FloatRat(tv)}
	if t[0] == nil || t[1] == nil {
		return math.Inf(1)
	}
	cr := t.cross(d)
	num := new(big.Rat).Mul(cr, cr)
	den := new(big.Rat).Mul(t.dot(t), d.dot(d))
	if den.Sign() == 0 {
		return math.Inf(1)
	}
	return proofbound.RatFloatUp(num.Quo(num, den))
}

// WalkTangent is a straight side walk's unit direction in its plane's (u, v),
// the float axis the build gives a meridian beside it. §5.10's e_M reads the
// same value, so the two cannot drift.
func WalkTangent(w survey2d.SideWalk) (float64, float64) {
	tu, tv := w.EndU-w.StartU, w.EndV-w.StartV
	l := math.Hypot(tu, tv)
	return tu / l, tv / l
}

// straightKappa is κ = 1/c, c² = (1 + cos α_n)/2, with cos α_n = cn/√(pp·nn),
// rounded upward. ok is false when c² does not read positive.
func straightKappa(cn, pp, nn *big.Rat) (float64, bool) {
	// cos α_n from below: cn/√(pp·nn) with the root rounded the safe way.
	prod := new(big.Rat).Mul(pp, nn)
	var cosLo *big.Rat
	if cn.Sign() >= 0 {
		cosLo = new(big.Rat).Quo(cn, proofarith.FloatRat(proofbound.RatSqrtUp(prod)))
	} else {
		cosLo = new(big.Rat).Quo(cn, proofarith.FloatRat(proofbound.RatSqrtDown(prod)))
	}
	c2 := new(big.Rat).Add(big.NewRat(1, 1), cosLo)
	c2.Quo(c2, big.NewRat(2, 1))
	if c2.Sign() <= 0 {
		return 0, false
	}
	root := proofbound.RatSqrtDown(c2)
	if !(root > 0) {
		return 0, false
	}
	return proofbound.DivUpper(1, root), true
}

// walkClear reports that walk w keeps squared distance more than w2 from c
// (A9). A straight walk's distance is exact; a circular walk passes only when
// the whole annulus between its two recorded radii does, which covers its
// arc and any radial step at its end.
func walkClear(w survey2d.SideWalk, c ratVec, w2 *big.Rat) bool {
	if w.StartBound != (proofbound.WalkEndBound{}) || w.EndBound != (proofbound.WalkEndBound{}) {
		return false
	}
	s, err := ratPoint(Point{U: w.StartU, V: w.StartV})
	if err != nil {
		return false
	}
	e, err := ratPoint(Point{U: w.EndU, V: w.EndV})
	if err != nil {
		return false
	}
	switch {
	case w.IsLine():
		return segmentDist2(c, s, e).Cmp(w2) > 0
	case w.IsCircular():
		if w.CVBound != 0 {
			return false
		}
		o, err := ratPoint(Point{U: w.CU, V: w.CV})
		if err != nil {
			return false
		}
		rs, re := s.sub(o), e.sub(o)
		lo := math.Min(proofbound.RatSqrtDown(rs.dot(rs)), proofbound.RatSqrtDown(re.dot(re)))
		hi := math.Max(proofbound.RatSqrtUp(rs.dot(rs)), proofbound.RatSqrtUp(re.dot(re)))
		window := proofbound.RatSqrtUp(w2)
		co := c.sub(o)
		dist2 := co.dot(co)
		far := proofarith.FloatRat(proofbound.AbsSumUpper(hi, window))
		if far != nil && dist2.Cmp(new(big.Rat).Mul(far, far)) > 0 {
			return true
		}
		inner := lo - window
		if inner > 0 {
			// lo − window rounded down: a smaller inner radius is the safe side.
			q := proofarith.FloatRat(proofarith.NextDown(inner))
			return dist2.Cmp(new(big.Rat).Mul(q, q)) < 0
		}
	}
	return false
}

// segmentDist2 is the exact squared distance from c to the segment ab.
func segmentDist2(c, a, b ratVec) *big.Rat {
	ab, ac := b.sub(a), c.sub(a)
	den := ab.dot(ab)
	t := ac.dot(ab)
	switch {
	case den.Sign() == 0 || t.Sign() <= 0:
		return ac.dot(ac)
	case t.Cmp(den) >= 0:
		bc := c.sub(b)
		return bc.dot(bc)
	}
	cr := ab.cross(ac)
	return new(big.Rat).Quo(new(big.Rat).Mul(cr, cr), den)
}

// halfPiUp and piUp bound π/2 and π from above.
var (
	halfPiUp = proofbound.RatFloatUp(proofbound.HalfPiInterval().Hi)
	piUp     = proofbound.ProductUpper(2, halfPiUp)
)

// poleTheta is θ̄ = (π/2)·2⁻³², the kink angle A5 allows.
var poleTheta = proofbound.ProductUpper(halfPiUp, 0x1p-32)

// poleLevel is L_pole = 7ρ_p + 7η + 4s̄ + 2δ̄ + 2rθ̄ + π√(2rδ̄) + πε̄ + 4rε̄_m
// (§5.10 3.4). ε̄ is zero with straight neighbours, and ε̄_m ≤ (π/2)·sin ε̄_m.
func poleLevel(r, eta, rhoP, sBar, delta, sinM float64) float64 {
	root := 0.0
	if delta > 0 {
		root = proofbound.RatSqrtUp(proofarith.FloatRat(proofbound.ProductUpper(2*r, delta)))
	}
	epsM := proofbound.ProductUpper(halfPiUp, math.Nextafter(sinM, math.Inf(1)))
	return proofbound.AbsSumUpper(
		proofbound.ProductUpper(7, rhoP),
		proofbound.ProductUpper(7, eta),
		proofbound.ProductUpper(4, sBar),
		proofbound.ProductUpper(2, delta),
		proofbound.ProductUpper(2*r, poleTheta),
		proofbound.ProductUpper(piUp, root),
		proofbound.ProductUpper(4*r, epsM),
	)
}

// poleStrip is ΔA_pole = 8πηρ₂ + 4πρ₂(|g_P| + |g_N|) + 4r(s_P + s_N),
// ρ₂ = 3r + 4η (§5.10 3.5).
func poleStrip(r, eta, gP, gN, sP, sN float64) float64 {
	rho2 := proofbound.AbsSumUpper(3*r, proofbound.ProductUpper(4, eta))
	return proofbound.AbsSumUpper(
		proofbound.ProductUpper(proofbound.ProductUpper(8, piUp), proofbound.ProductUpper(eta, rho2)),
		proofbound.ProductUpper(proofbound.ProductUpper(4, piUp), proofbound.ProductUpper(rho2, proofbound.AbsSumUpper(gP, gN))),
		proofbound.ProductUpper(4*r, proofbound.AbsSumUpper(sP, sN)),
	)
}

// poleNormal is N_pole (§5.10 3.6): N₀ = (4s̄ + 2(κ + 19)η + rθ̄)/r + √(5η/r),
// and at least 3/2 where the arc steps at E.
func poleNormal(r, eta, kappa, sBar, delta float64) *big.Rat {
	num := proofbound.AbsSumUpper(
		proofbound.ProductUpper(4, sBar),
		proofbound.ProductUpper(2, proofbound.ProductUpper(proofbound.AbsSumUpper(kappa, 19), eta)),
		proofbound.ProductUpper(r, poleTheta),
	)
	root := proofbound.RatSqrtUp(proofarith.FloatRat(proofbound.DivUpper(proofbound.ProductUpper(5, eta), r)))
	n0 := proofarith.FloatRat(proofbound.AbsSumUpper(proofbound.DivUpper(num, r), root))
	if delta > 0 && n0.Cmp(stepNormalTurn) < 0 {
		return new(big.Rat).Set(stepNormalTurn)
	}
	return n0
}

// polesApart reports that every two LF9′ centres lie at least the sum of
// their windows apart (A9).
func polesApart(poles []PoleTerms) bool {
	for a := range poles {
		for b := a + 1; b < len(poles); b++ {
			pa, err := ratPoint(poles[a].Centre)
			if err != nil {
				return false
			}
			pb, err := ratPoint(poles[b].Centre)
			if err != nil {
				return false
			}
			d := pa.sub(pb)
			sum := proofarith.FloatRat(proofbound.AbsSumUpper(poles[a].Window, poles[b].Window))
			if sum == nil || d.dot(d).Cmp(new(big.Rat).Mul(sum, sum)) < 0 {
				return false
			}
		}
	}
	return true
}

// PoleMassAllowance bounds the change an LF9′ arc makes to the strip's volume
// and in-plane first moments (§5.10 3.5): ΔV_pole = r_hi·ΔA_pole, and the
// changed region lies within ρ₂ = 3r + 4η of the pole in plan, so each
// in-plane moment moves by at most ΔV_pole·(|C_u| + ρ₂). The sign is unknown,
// so the caller widens both ends; it adds the axial moment itself.
func PoleMassAllowance(p PoleTerms, radius proofbound.RatInterval) (volume, momentU, momentV *big.Rat, ok bool) {
	strip := proofarith.FloatRat(p.Strip)
	cu, cv := proofarith.FloatRat(p.Centre.U), proofarith.FloatRat(p.Centre.V)
	rho2 := proofarith.FloatRat(proofbound.AbsSumUpper(proofbound.ProductUpper(3, proofbound.RatFloatUp(radius.Hi)), proofbound.ProductUpper(4, p.Eta)))
	if strip == nil || cu == nil || cv == nil || rho2 == nil || radius.Hi.Sign() <= 0 {
		return nil, nil, nil, false
	}
	volume = new(big.Rat).Mul(radius.Hi, strip)
	u := new(big.Rat).Add(new(big.Rat).Abs(cu), rho2)
	v := new(big.Rat).Add(new(big.Rat).Abs(cv), rho2)
	return volume, new(big.Rat).Mul(volume, u), new(big.Rat).Mul(volume, v), true
}

// PoleStationCentre reports whether a cap-wall station read at radius offset
// off on seg lies on a collapsed LF9′ arc: seg is a recorded arc both of whose
// ends lie within Δ of radius r = −off about its centre, and the walk is not an
// exact LF9 sphere. The stated cap contour there is the recorded centre, which
// it returns; the true contour's distance from it is the pole reach the band's
// readings already charge (Loop.LocalReach). Only a walk PoleRead admitted
// reaches a mesh, since OffsetJoins refuses every other candidate.
func PoleStationCentre(seg sectionrecord.CurveSegment, off *big.Rat) (Point, bool) {
	a, ok := seg.(sectionrecord.ArcSeg)
	if !ok || off == nil || off.Sign() >= 0 {
		return Point{}, false
	}
	r, exact := new(big.Rat).Neg(off).Float64()
	if !exact || !(r > 0) || math.IsInf(r, 1) {
		return Point{}, false
	}
	c, err1 := ratPoint(Point{U: a.Center.U, V: a.Center.V})
	s, err2 := ratPoint(Point{U: a.Start.U, V: a.Start.V})
	e, err3 := ratPoint(Point{U: a.End.U, V: a.End.V})
	if err1 != nil || err2 != nil || err3 != nil {
		return Point{}, false
	}
	rr, delta := proofarith.FloatRat(r), poleDelta(r)
	sc, ec := s.sub(c), e.sub(c)
	r2 := new(big.Rat).Mul(rr, rr)
	if sc.dot(sc).Cmp(r2) == 0 && ec.dot(ec).Cmp(r2) == 0 {
		return Point{}, false
	}
	if !nearRadius(sc, rr, delta) || !nearRadius(ec, rr, delta) {
		return Point{}, false
	}
	return Point{U: a.Center.U, V: a.Center.V}, true
}

// PoleWindowClear is A9 against the face's other loops: every recorded
// segment of every loop in others keeps distance more than each pole's window
// from its centre. A line segment's distance is exact; an arc or circle
// passes only when its whole circle does; any other segment kind fails.
func PoleWindowClear(poles []*PoleTerms, others []sectionrecord.LoopRecord) bool {
	for _, p := range poles {
		if p == nil {
			continue
		}
		c, err := ratPoint(p.Centre)
		if err != nil {
			return false
		}
		wr := proofarith.FloatRat(p.Window)
		if wr == nil {
			return false
		}
		w2 := new(big.Rat).Mul(wr, wr)
		for _, l := range others {
			for _, seg := range l.Segments {
				if !segmentClear(seg, c, w2) {
					return false
				}
			}
		}
	}
	return true
}

// segmentClear reports that one recorded segment keeps squared distance more
// than w2 from c.
func segmentClear(seg sectionrecord.CurveSegment, c ratVec, w2 *big.Rat) bool {
	circleClear := func(centre sectionrecord.Point2, r2 *big.Rat) bool {
		o, err := ratPoint(Point{U: centre.U, V: centre.V})
		if err != nil {
			return false
		}
		co := c.sub(o)
		window := proofbound.RatSqrtUp(w2)
		far := proofarith.FloatRat(proofbound.AbsSumUpper(proofbound.RatSqrtUp(r2), window))
		if far != nil && co.dot(co).Cmp(new(big.Rat).Mul(far, far)) > 0 {
			return true
		}
		if inner := proofbound.RatSqrtDown(r2) - window; inner > 0 {
			q := proofarith.FloatRat(proofarith.NextDown(inner))
			return co.dot(co).Cmp(new(big.Rat).Mul(q, q)) < 0
		}
		return false
	}
	switch s := seg.(type) {
	case sectionrecord.LineSeg:
		a, err1 := ratPoint(Point{U: s.Start.U, V: s.Start.V})
		b, err2 := ratPoint(Point{U: s.End.U, V: s.End.V})
		return err1 == nil && err2 == nil && segmentDist2(c, a, b).Cmp(w2) > 0
	case sectionrecord.ArcSeg:
		o, err1 := ratPoint(Point{U: s.Center.U, V: s.Center.V})
		a, err2 := ratPoint(Point{U: s.Start.U, V: s.Start.V})
		b, err3 := ratPoint(Point{U: s.End.U, V: s.End.V})
		if err1 != nil || err2 != nil || err3 != nil {
			return false
		}
		ra, rb := a.sub(o), b.sub(o)
		return circleClear(s.Center, ra.dot(ra)) && circleClear(s.Center, rb.dot(rb))
	case sectionrecord.CircleSeg:
		mm, err := s.Radius.In(units.Millimeter)
		if err != nil {
			return false
		}
		r := proofarith.FloatRat(mm)
		if r == nil {
			return false
		}
		return circleClear(s.Center, new(big.Rat).Mul(r, r))
	}
	return false
}
