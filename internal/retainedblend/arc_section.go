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
	// perp is set for an end curve on a cylinder perpendicular to the rim's axis (D5.2); then h is unused and the
	// curve's coordinates are the chart (z, T) of that cylinder.
	perp *perpCurve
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
	if e.perp != nil {
		_, ok := certifyBound(e, s0, s1, tau)
		return ok
	}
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
	rho0, z0 := e.p(s0)
	rho1, z1 := e.p(s1)
	if e.perp != nil {
		return math.Abs(math.Acos(e.perp.end.hOf(z1)/rho1) - math.Acos(e.perp.end.hOf(z0)/rho0))
	}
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
	return arcRowsTubeSplit(spec, tau, sag, ends, tube, []float64{turn})
}

// arcRowsTubeSplit is arcRowsTube with the grid holding every parameter of splits that lies in (0, 1): the turn of
// the profile and, on a cylinder end perpendicular to the axis, the parameter at which the rows cross the
// cylinder's axis height (perpCurve.splits).
func arcRowsTubeSplit(spec blendSpec, tau, sag float64, ends []endSection, tube float64,
	splits []float64) ([]float64, error) {
	m := 2
	if spec.fillet {
		m = max(2, int(math.Ceil(tube/rowStep(sag, spec.r, 1))))
	}
	grid := make([]float64, m+1)
	for j := range grid {
		grid[j] = float64(j) / float64(m)
	}
	for _, split := range splits {
		if split > 0 && split < 1 {
			at, found := slices.BinarySearch(grid, split)
			if !found {
				grid = slices.Insert(grid, at, split)
			}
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

// perpCurve holds what an end curve on a cylinder G perpendicular to the rim's axis needs besides the profile
// (agent-docs/modify-design.md Part E §4.6, "Ends on a cylinder perpendicular to the axis"). The curve's chart is
// (z, T): the height z above the rim's plane and T = √(ρ² − h(z)²), the distance along G's axis from the foot of
// the row's plane on G.
type perpCurve struct {
	end *perpEnd
	// splits are the profile parameters the certificate's pieces never straddle: the turn of the profile and the
	// parameter at which z reaches the axis height z_G, where h turns.
	splits []float64
	// r and phi are the fillet's radius and tube angle: dz/ds = r·φ·sin(sφ), dρ/ds = −κ·r·φ·cos(sφ).
	r, phi float64
	// size is the scale S of the section's arithmetic, and tSpan an upper bound of the largest distance along G's
	// axis between two points of the end curve.
	size, tSpan float64
}

// perpAt is the end curve's point at s in the chart (z, T).
func (e endSection) perpAt(s float64) (z, t float64) {
	rho, z := e.p(s)
	h := e.perp.end.hOf(z)
	return z, math.Sqrt((rho - math.Abs(h)) * (rho + math.Abs(h)))
}

// outward rounding of a value that is a few ulps off: ivLo and ivHi widen by 8 ulp relative.
func ivLo(x float64) float64 { return x - math.Abs(x)*8*ulp }
func ivHi(x float64) float64 { return x + math.Abs(x)*8*ulp }

// ivl is a closed interval of reals.
type ivl struct{ lo, hi float64 }

// ivOf is the interval between two computed values of a quantity that is monotone between them, widened outward.
func ivOf(x, y float64) ivl { return ivl{ivLo(min(x, y)), ivHi(max(x, y))} }

func ivMul(a, b ivl) ivl {
	p := []float64{a.lo * b.lo, a.lo * b.hi, a.hi * b.lo, a.hi * b.hi}
	return ivl{ivLo(slices.Min(p)), ivHi(slices.Max(p))}
}

func ivSub(a, b ivl) ivl { return ivl{ivLo(a.lo - b.hi), ivHi(a.hi - b.lo)} }

// ivDiv is a/b for b > 0.
func ivDiv(a, b ivl) ivl {
	p := []float64{a.lo / b.lo, a.lo / b.hi, a.hi / b.lo, a.hi / b.hi}
	return ivl{ivLo(slices.Min(p)), ivHi(slices.Max(p))}
}

// distToChordSegment is the distance of (x, y) from the segment from (ax, ay) to (bx, by).
func distToChordSegment(x, y, ax, ay, bx, by float64) float64 {
	dx, dy := bx-ax, by-ay
	l2 := dx*dx + dy*dy
	t := 0.0
	if l2 > 0 {
		t = math.Max(0, math.Min(1, ((x-ax)*dx+(y-ay)*dy)/l2))
	}
	return math.Hypot(x-ax-t*dx, y-ay-t*dy)
}

// certifyBound is certify's perpendicular branch (§6.3, "Ends on a perpendicular cylinder"): it reports whether
// every point of the end curve between s0 and s1 lies within tau of the 3D chord between its points there, and the
// largest bound stretch·d + curv_h + margin over the pieces it accepted, a bound on that departure. The chart is
// (z, T). A point of G at (z, T) is F(z) + T·a with F(z) the foot at z, so the map from the chart to space has
// ∂p/∂T = a and ∂p/∂z = n + h′·e, orthogonal, and its Lipschitz constant is stretch = √(1 + h′²).
//
// The direction of the curve's velocity (dz/ds, dT/ds) lies in a box found by interval arithmetic on the monotone
// factors of a piece (the grid holds every split, so ρ, sin sφ, cos sφ, h and h′ are monotone there). A curve whose
// velocity stays in a cone of angle below π lies in the parallelogram with the piece's chord as diagonal and sides
// along the cone's edges. The distance from the chord's segment, convex in the point, is largest at a corner of the
// parallelogram or at the piece's ends. Per chord, curv_h is the vertical sagitta of the circle h(z) over the gap:
// the 3D chord strays from the image of the chart chord by at most that. A piece that is not accepted is halved.
func certifyBound(e endSection, s0, s1, tau float64) (float64, bool) {
	pc := e.perp
	if pc == nil {
		return 0, false
	}
	p := pc.end
	_, zA := e.p(s0)
	_, zB := e.p(s1)
	zlo, zhi := min(zA, zB), max(zA, zB)
	hpMax := max(math.Abs(p.hPrime(zlo)), math.Abs(p.hPrime(zhi)))
	if !(hpMax >= 0) || math.IsInf(hpMax, 0) {
		return 0, false
	}
	stretch := up(math.Sqrt(1 + hpMax*hpMax))
	asinAt := func(z float64) float64 { return math.Asin(clampUnit((z - p.zG) / p.rG)) }
	dpsi := math.Abs(asinAt(zhi) - asinAt(zlo))
	sag := math.Sin(dpsi / 4)
	curvH := up(2 * p.rG * sag * sag * stretch)
	if !(e.margin+curvH < tau) {
		return 0, false
	}
	az, at := e.perpAt(s0)
	bz, bt := e.perpAt(s1)
	if !(math.Hypot(bz-az, bt-at) > 0) {
		return 0, false
	}
	seg := func(z, t float64) float64 { return distToChordSegment(z, t, az, at, bz, bt) }

	type piece struct{ t0, t1 float64 }
	stack := []piece{{s0, s1}}
	bound := 0.0
	for n := 0; len(stack) > 0; n++ {
		if n >= maxSectionLeaves {
			return 0, false
		}
		pcs := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		for _, sp := range pc.splits {
			if sp > pcs.t0 && sp < pcs.t1 {
				// The grid holds every split, so no piece straddles one; this guards a caller that built its own.
				return 0, false
			}
		}
		lo, hi, qLo, ok := e.pieceCone(pcs.t0, pcs.t1)
		if !ok {
			if mid := (pcs.t0 + pcs.t1) / 2; mid > pcs.t0 && mid < pcs.t1 {
				stack = append(stack, piece{pcs.t0, mid}, piece{mid, pcs.t1})
				continue
			}
			return 0, false
		}
		pz, pt := e.perpAt(pcs.t0)
		qz, qt := e.perpAt(pcs.t1)
		d := math.Max(seg(pz, pt), seg(qz, qt))
		if hi > lo {
			psi := math.Min(hi, math.Max(lo, math.Atan2(qt-pt, qz-pz)))
			l := math.Hypot(qz-pz, qt-pt) / math.Sin(hi-lo)
			k1, k2 := l*math.Sin(hi-psi), l*math.Sin(psi-lo)
			d = math.Max(d, seg(pz+k1*math.Cos(lo), pt+k1*math.Sin(lo)))
			d = math.Max(d, seg(pz+k2*math.Cos(hi), pt+k2*math.Sin(hi)))
		}
		margin := up(32*ulp*pc.size*(1+1/qLo) + p.eps*stretch*(pc.tSpan+p.rG)*(1+1/qLo))
		b := up(stretch*d + curvH + margin)
		if b <= tau {
			bound = max(bound, b)
			continue
		}
		mid := (pcs.t0 + pcs.t1) / 2
		if !(mid > pcs.t0 && mid < pcs.t1) {
			return 0, false
		}
		stack = append(stack, piece{pcs.t0, mid}, piece{mid, pcs.t1})
	}
	return bound, true
}

// pieceCone encloses the direction of the end curve's velocity (dz/ds, dT/ds) over the piece [t0, t1] as the angles
// [lo, hi] of atan2(dT/ds, dz/ds), widened by 4·ulp·(1 + S/(ρ_lo·q²)) and clamped to [−π/2, π/2], and returns the
// piece's lower bound q of T/ρ. It is false when the piece cannot be bounded: a row circle that may miss G, or
// a cone of angle π or more, which the caller splits.
func (e endSection) pieceCone(t0, t1 float64) (lo, hi, q float64, ok bool) {
	pc := e.perp
	p := pc.end
	rho0, z0 := e.p(t0)
	rho1, z1 := e.p(t1)
	rho := ivOf(rho0, rho1)
	h := ivOf(p.hOf(z0), p.hOf(z1))
	hp := ivOf(p.hPrime(z0), p.hPrime(z1))
	h2hi := math.Max(h.lo*h.lo, h.hi*h.hi)
	h2lo := 0.0
	if !(h.lo <= 0 && h.hi >= 0) {
		h2lo = math.Min(h.lo*h.lo, h.hi*h.hi)
	}
	tLo2 := ivLo(rho.lo*rho.lo) - ivHi(h2hi)
	if !(tLo2 > 0) {
		return 0, 0, 0, false
	}
	tv := ivl{math.Sqrt(tLo2), math.Sqrt(ivHi(ivHi(rho.hi*rho.hi) - ivLo(h2lo)))}
	a0, a1 := t0*pc.phi, t1*pc.phi
	rphi := pc.r * pc.phi
	dz := ivOf(rphi*math.Sin(a0), rphi*math.Sin(a1))
	dz.lo = math.Max(0, dz.lo)
	dRho := ivOf(-e.kappa*rphi*math.Cos(a0), -e.kappa*rphi*math.Cos(a1))
	dhds := ivMul(hp, dz)
	num := ivSub(ivMul(rho, dRho), ivMul(h, dhds))
	dT := ivDiv(num, tv)
	angle := func(dt, dzv float64) float64 { return math.Atan2(dt, dzv) }
	if dT.lo >= 0 {
		lo = angle(dT.lo, dz.hi)
	} else {
		lo = angle(dT.lo, dz.lo)
	}
	if dT.hi >= 0 {
		hi = angle(dT.hi, dz.lo)
	} else {
		hi = angle(dT.hi, dz.hi)
	}
	q = tv.lo / rho.hi
	widen := 4 * ulp * (1 + pc.size/(rho.lo*q*q))
	lo, hi = math.Max(-math.Pi/2, lo-widen), math.Min(math.Pi/2, hi+widen)
	if !(hi-lo < math.Pi*(1-0x1p-20)) {
		return 0, 0, 0, false
	}
	return lo, hi, q, true
}
