package retainedblend

import (
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
)

// This file sizes the rows of an arc blend (agent-docs/modify-design.md Part E
// §4.4, §6.3) for the curve the blend cuts in each end plane G. G is parallel
// to the axis at distance h from it, so the row at profile parameter s, the
// circle of radius ρ(s) at height z(s), meets G at in-plane distance
// X(s) = sqrt(ρ² − h²) from the foot of the axis, and the end curve is
// (X(s), z(s)). The end face's boundary takes the chords between neighbouring
// rows' points, and each row vertex states the bound τ + slack, so every chord
// must lie within τ of the arc of the end curve it stands for.

// maxSectionRows is the most rows sectionRows builds before it refuses.
const maxSectionRows = 1024

// maxSectionLeaves is the most pieces one chord's certificate splits its arc
// into before it gives up and the chord is split instead.
const maxSectionLeaves = 4096

// endSection is the curve a blend cuts in one end plane, in coordinates
// u = −κ·X and v = side·z that both grow with s up to turn (the whole profile
// when it does not turn): ρ and z are monotone there, so the curve runs up and
// to the right. Past turn ρ reverses, so u falls while v still rises.
type endSection struct {
	p     arcProfile
	kappa float64
	side  float64
	h     float64
	// slope is |dz/ds| / |dρ/ds|, nondecreasing in s up to turn and nonincreasing
	// past it: tan(s·π/2) for the quarter torus, dB/dA for the cone.
	slope func(s float64) float64
	// margin is certify's allowance in length (§6.3):
	// 32·ulp·S·(1 + 1/q) + 2·ε·Z·(1 + 1/q), with S the profile's largest ρ
	// plus h plus its largest |z|, Z its largest |z|, q the smallest X/ρ and
	// ε = |n_G · axis| the end plane's tilt off the axis. The first term covers
	// the rounding of certify's arithmetic and of the row vertices' azimuths,
	// the second the row vertices' offset from the tilted plane.
	margin float64
	// angle is certify's allowance on a tangent angle: the rounding of
	// atan(slope·q), 4·ulp·(1/q + S/(ρ_lo·q²)) with ρ_lo the smallest ρ.
	angle float64
	// cyl is set for an end curve on a cylinder (arc_end_cyl.go); then h is
	// unused and the curve's coordinates are G's unrolled ones.
	cyl *cylCurve
	// turn is the profile parameter s* at which ρ turns round, for a tube angle past π/2 (tubeProfile). Its zero
	// value means the profile does not turn, and the mirrored cone of certify applies only when 0 < turn < 1.
	turn float64
}

// tubeProfile is an arc blend's profile over s in [0, 1] for a fillet of any tube angle φ (agent-docs/
// modify-design.md Part E §6.3). On a quarter circle (φ = π/2) it is R4's profile.
type tubeProfile struct {
	p arcProfile
	// tube is the fillet's tube angle φ: π/2 on R4, 0 for a chamfer.
	tube float64
	// turn is s*, π/(2φ) when φ > π/2 and 1 otherwise: the parameter at which ρ is extreme.
	turn float64
	// slope is |dz/ds| / |dρ/ds|: |tan(s·φ)|, and +Inf where the tangent is along z, at s = turn when the
	// profile turns and at s ≥ 1 when φ = π/2.
	slope func(s float64) float64
}

// newTubeProfile is the profile p of tube angle tube, with its turn and slope.
func newTubeProfile(p arcProfile, tube float64) tubeProfile {
	turn := 1.0
	if tube > math.Pi/2 {
		turn = math.Pi / (2 * tube)
	}
	slope := func(s float64) float64 {
		if (turn < 1 && s == turn) || (tube == math.Pi/2 && s >= 1) {
			return math.Inf(1)
		}
		return math.Abs(math.Tan(s * tube))
	}
	return tubeProfile{p: p, tube: tube, turn: turn, slope: slope}
}

// section is the end curve the blend of spec cuts in the end plane g. It
// refuses an end plane that some row's circle does not reach.
func (a arcRim) section(spec blendSpec, g plane) (endSection, error) {
	p, fillet := a.profile(spec)
	// ringAzimuths solves ρ·|(ca, cb)|·cos(φ − β) = h: G's in-plane distance
	// from the axis is h / |(ca, cb)|.
	ca, cb := g.n.Dot(a.u), g.n.Dot(a.w)
	h := math.Abs(g.n.Dot(g.o.Sub(a.center))) / math.Hypot(ca, cb)
	for _, s := range []float64{0, 1} {
		if rho, _ := p(s); !(h < rho) {
			return endSection{}, fmt.Errorf("%w: a blend circle does not reach an end face", decaderr.ErrUnsupported)
		}
	}
	e := endSection{p: p, kappa: a.kappa, side: a.side, h: h}
	// ρ and z are monotone over the profile, so their extremes and the
	// smallest X/ρ lie at its ends.
	rho0, z0 := p(0)
	rho1, z1 := p(1)
	_, _, q0 := e.at(0)
	_, _, q1 := e.at(1)
	zHi := max(math.Abs(z0), math.Abs(z1))
	size := max(rho0, rho1) + h + zHi
	q := min(q0, q1)
	// A row that meets a displaced end plane at sine q moves its end by δ/q along the row, so the area
	// and volume terms of a displaced plane (plane_charge.go) read q at least minSine (§6.3).
	if g.delta > 0 && !(down(q) >= minSine) {
		return endSection{}, fmt.Errorf("%w: an arc's rows meet a displaced end plane below minSine",
			decaderr.ErrUnsupported)
	}
	tilt := math.Abs(g.n.Dot(a.n))
	e.margin = 32*ulp*size*(1+1/q) + 2*tilt*zHi*(1+1/q)
	e.angle = 4 * ulp * (1/q + size/(min(rho0, rho1)*q*q))
	if fillet {
		e.slope = profileSlope(spec, true)
		return e, nil
	}
	e.slope = profileSlope(spec, false)
	return e, nil
}

// profileSlope is |dz/ds| / |dρ/ds|: tan(s·π/2) for the torus, dB/dA for the
// cone.
func profileSlope(spec blendSpec, fillet bool) func(s float64) float64 {
	if fillet {
		return func(s float64) float64 {
			if s >= 1 {
				return math.Inf(1)
			}
			return math.Tan(s * math.Pi / 2)
		}
	}
	ratio := spec.dB / spec.dA
	return func(float64) float64 { return ratio }
}

// endSectionAt is the end curve the blend of spec cuts on end i.
func (a arcRim) endSectionAt(spec blendSpec, i int) (endSection, error) {
	if c := a.cyl[i]; c != nil {
		return a.cylEndSection(spec, c)
	}
	return a.section(spec, a.ends[i].g)
}

// at is the end curve's point at s in (u, v), and q = X/ρ there.
func (e endSection) at(s float64) (u, v, q float64) {
	rho, z := e.p(s)
	if e.cyl != nil {
		if e.cyl.tan != nil && s >= 1 {
			return -e.kappa * e.cyl.rG * e.cyl.tan.psiWall(), e.side * z, 0
		}
		return -e.kappa * e.cyl.rG * e.cyl.psi(rho), e.side * z, e.cyl.q(rho)
	}
	x := math.Sqrt(rho*rho - e.h*e.h)
	return -e.kappa * x, e.side * z, x / rho
}

// certify reports whether every point of the end curve between s0 and s1 lies
// within tau of the chord between its points there.
//
// The curve's tangent makes the angle ψ with the u axis, tan ψ = slope(s)·q(s):
// dv/ds = |dz/ds| and du/ds = |dρ/ds|·ρ/X. Over a piece [t0, t1] slope is
// nondecreasing and q monotone, so ψ lies in [atan(slope(t0)·min q),
// atan(slope(t1)·max q)] ⊂ [0, π/2]. A curve from P to Q whose velocity lies
// in the cone of the two directions ψlo and ψhi lies in P + cone and in
// Q − cone: the parallelogram with diagonal PQ and sides along them. The
// piece's points are no farther from the chord's line than the
// parallelogram's corners are. Every parallelogram lies in the box with
// diagonal AB, whose points project onto the chord, so that distance is the
// distance from the chord itself. A piece whose corners reach past tau is
// split in two; certify gives up after maxSectionLeaves pieces. A piece
// certifies when its corners lie within tau less the margin, its angles
// widened by the angle allowance.
//
// A profile that turns (endSection.turn, tube angle past π/2) has ρ falling after s*, so the curve's u falls
// while v rises and the tangent lies in [π/2, π]. A piece past the turn takes the mirrored cone, whose angles
// are π less the angles of the same slopes and q read from the other end; slope is nonincreasing there.
//
// On a cylinder the chord between the placed row vertices is a 3D chord and the
// curve's image on G is an arc: the chord strays from the image of the unrolled
// chord by at most curv, once per gap (agent-docs/modify-design.md Part E
// §6.3), which every piece's test charges.
func (e endSection) certify(s0, s1, tau float64) bool {
	curv := e.curv(s0, s1)
	if !(e.minMargin()+curv < tau) {
		return false
	}
	au, av, _ := e.at(s0)
	bu, bv, _ := e.at(s1)
	du, dv := bu-au, bv-av
	ab := math.Hypot(du, dv)
	if !(ab > 0) {
		return false
	}
	dist := func(u, v float64) float64 { return math.Abs(du*(v-av)-dv*(u-au)) / ab }
	type piece struct{ t0, t1 float64 }
	stack := []piece{{s0, s1}}
	for n := 0; len(stack) > 0; n++ {
		if n >= maxSectionLeaves {
			return false
		}
		pc := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		pu, pv, q0 := e.at(pc.t0)
		qu, qv, q1 := e.at(pc.t1)
		margin := e.margin
		var lo, hi float64
		switch {
		case e.cyl != nil && e.cyl.tan != nil:
			margin = e.pieceMargin(pc.t0, pc.t1)
			lo, hi = e.tangentCone(pc.t0, pc.t1, q0, q1)
		case e.turns() && pc.t1 > e.turn:
			if pc.t0 < e.turn {
				// The grid holds the turn, so no piece straddles it; this guards a caller that built its own.
				return false
			}
			// Past the turn ρ falls while z rises: u falls and v rises, the tangent lies in [π/2, π] and
			// slope is nonincreasing, so its extremes swap ends.
			lo = math.Pi - math.Min(math.Pi/2, math.Atan(e.slope(pc.t0)*e.qHi(pc.t0, pc.t1, q0, q1))+e.angle)
			hi = math.Pi - math.Max(0, math.Atan(e.slope(pc.t1)*math.Min(q0, q1))-e.angle)
		default:
			lo = math.Max(0, math.Atan(e.slope(pc.t0)*math.Min(q0, q1))-e.angle)
			hi = math.Min(math.Pi/2, math.Atan(e.slope(pc.t1)*e.qHi(pc.t0, pc.t1, q0, q1))+e.angle)
		}
		d := math.Max(dist(pu, pv), dist(qu, qv))
		if hi > lo {
			// The corners P + |PQ|·sin(hi − ψ)/sin(hi − lo) along lo and
			// P + |PQ|·sin(ψ − lo)/sin(hi − lo) along hi, ψ the direction of PQ.
			psi := math.Min(hi, math.Max(lo, math.Atan2(qv-pv, qu-pu)))
			l := math.Hypot(qu-pu, qv-pv) / math.Sin(hi-lo)
			k1, k2 := l*math.Sin(hi-psi), l*math.Sin(psi-lo)
			d = math.Max(d, dist(pu+k1*math.Cos(lo), pv+k1*math.Sin(lo)))
			d = math.Max(d, dist(pu+k2*math.Cos(hi), pv+k2*math.Sin(hi)))
		}
		if d+margin+curv <= tau {
			continue
		}
		mid := (pc.t0 + pc.t1) / 2
		if !(mid > pc.t0 && mid < pc.t1) {
			return false
		}
		stack = append(stack, piece{pc.t0, mid}, piece{mid, pc.t1})
	}
	return true
}

// shift is how far the azimuth at which a row's circle meets G moves between
// the rows at s0 and s1: acos(h/ρ) from G's normal.
func (e endSection) shift(s0, s1 float64) float64 {
	rho0, _ := e.p(s0)
	rho1, _ := e.p(s1)
	if e.cyl != nil {
		return math.Abs(e.alphaAt(s1) - e.alphaAt(s0))
	}
	return math.Abs(math.Acos(e.h/rho1) - math.Acos(e.h/rho0))
}

// sectionRows returns the profile parameters of the blend's rows, from 0 at
// the plane's setback to 1 at the wall's: m evenly spaced rows, with each gap
// halved until the chord between its rows' points on every end plane in ends
// certifies within tau and apart, when not nil, accepts the gap. It refuses a
// blend that needs more than maxSectionRows rows.
func sectionRows(m int, tau float64, ends []endSection, apart func(s0, s1 float64) bool) ([]float64, error) {
	grid := make([]float64, m+1)
	for j := range grid {
		grid[j] = float64(j) / float64(m)
	}
	return sectionGrid(grid, tau, ends, apart)
}

// sectionGrid is sectionRows over the gaps between the parameters of grid, in
// increasing order: each gap is halved until it certifies.
func sectionGrid(grid []float64, tau float64, ends []endSection, apart func(s0, s1 float64) bool) ([]float64, error) {
	refuse := fmt.Errorf("%w: the blend's end curve on an end face needs more than %d rows",
		decaderr.ErrUnsupported, maxSectionRows)
	for _, e := range ends {
		// No number of rows certifies a chord when the rounding margin
		// alone reaches tau.
		if !(e.margin < tau) {
			return nil, refuse
		}
	}
	out := []float64{grid[0]}
	var fill func(s0, s1 float64) error
	fill = func(s0, s1 float64) error {
		ok := apart == nil || apart(s0, s1)
		for _, e := range ends {
			ok = ok && e.certify(s0, s1, tau)
		}
		if ok {
			out = append(out, s1)
			return nil
		}
		mid := (s0 + s1) / 2
		if len(out) >= maxSectionRows || !(mid > s0 && mid < s1) {
			return refuse
		}
		if err := fill(s0, mid); err != nil {
			return err
		}
		return fill(mid, s1)
	}
	for j := range len(grid) - 1 {
		if err := fill(grid[j], grid[j+1]); err != nil {
			return nil, err
		}
	}
	return out, nil
}

// turns reports whether the end curve's profile turns inside (0, 1) (endSection.turn).
func (e endSection) turns() bool { return e.turn > 0 && e.turn < 1 }

// arcRows is sectionRows for a blend whose rows end on the planes of ends,
// starting from the rows the profile itself needs: a fillet's arc sagitta
// r·(1 − cos(Δα/2)) within sag, and two for a chamfer, whose profile is
// straight.
//
// The rows also keep the azimuth of their ends on each G within half the
// step azimuthStep allows the gap, tau less its sagitta at the larger of its
// two radii, so that the gap's columns keep the other half (rowSteps, §6.3).
// The band's gap, which ends on the wall's row at s = 1, keeps its shift
// within a quarter of the step its own allowance, (tau − σ)/(1 + 1/cos β),
// gives, so that the band's charge stays near its cut vertices' own bounds.
// These fractions are a choice of spacing, not a bound: rowSteps reads each
// gap's shift from the rows the route builds, and the columns take what is
// left.
func arcRows(spec blendSpec, tau, sag float64, ends []endSection) ([]float64, error) {
	return arcRowsTube(spec, tau, sag, ends, math.Pi/2, 1)
}

// arcRowsTube is arcRows for a fillet of tube angle tube, whose profile turns at turn (tubeProfile): the even
// grid holds turn when 0 < turn < 1, so that no piece of the end curve straddles it (certify).
func arcRowsTube(spec blendSpec, tau, sag float64, ends []endSection, tube, turn float64) ([]float64, error) {
	m := 2
	if spec.fillet {
		m = max(2, int(math.Ceil(tube/rowStep(sag, spec.r, 1))))
	}
	grid := make([]float64, m+1)
	for j := range grid {
		grid[j] = float64(j) / float64(m)
	}
	if turn > 0 && turn < 1 {
		at, found := slices.BinarySearch(grid, turn)
		if !found {
			grid = slices.Insert(grid, at, turn)
		}
	}
	return sectionGrid(grid, tau, ends, arcApartTube(spec, tau, ends, tube))
}

// arcApart is the spacing arcRows asks of a gap between rows: the azimuth of
// its ends on each end plane moves by at most a share of the step its allowance
// gives.
func arcApart(spec blendSpec, tau float64, ends []endSection) func(s0, s1 float64) bool {
	return arcApartTube(spec, tau, ends, math.Pi/2)
}

// arcApartTube is arcApart for a fillet of tube angle tube.
func arcApartTube(spec blendSpec, tau float64, ends []endSection, tube float64) func(s0, s1 float64) bool {
	return func(s0, s1 float64) bool {
		budget, part := tau-filletSag(spec, (s1-s0)*tube), 2.0
		if s1 == 1 {
			near := 2.0
			if spec.fillet {
				near = 1 + 1/math.Cos((s1-s0)*tube/2)
			}
			budget, part = budget/near, 4
		}
		for _, e := range ends {
			rho0, _ := e.p(s0)
			rho1, _ := e.p(s1)
			if !(e.shift(s0, s1) <= azimuthStep(budget, max(rho0, rho1))/part) {
				return false
			}
		}
		return true
	}
}
