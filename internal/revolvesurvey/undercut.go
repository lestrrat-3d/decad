package revolvesurvey

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/clearance"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// UndercutRole states whether one revolved face has a normal opposed to the
// pull. The caller resolves each role to the face built from that walk.
type UndercutRole struct {
	Role    string
	Verdict survey2d.PullVerdict
}

// componentRound covers the rounding of one normal component in UndercutRoles: the sum of two products of numbers of
// magnitude at most one, each read by a few dozen float64 operations from the placed axis frame.
const componentRound = 0x1p-46

// verdictOf reads a face's component range, each end within allow of the true one. Only a range proven on one side of
// zero is decided. The one component that clears from below, exactly -1, is no float reading's to state.
func verdictOf(mn, mx, allow float64) survey2d.PullVerdict {
	switch {
	case mn >= allow:
		return survey2d.PullClear
	case mn < -allow && mx > -1+allow:
		return survey2d.PullOpposes
	default:
		return survey2d.PullUndecided
	}
}

// directionAllow bounds how far the held direction of w turns from the one its record denotes.
func directionAllow(w survey2d.SideWalk) float64 {
	if !w.IsCircular() {
		return 4 * w.TanInBound / math.Hypot(w.TanInU, w.TanInV)
	}
	ends := proofbound.WalkEndBoundAllow(w.StartBound) + proofbound.WalkEndBoundAllow(w.EndBound)
	return 4 * (ends + w.StartVBound + w.EndVBound + w.CVBound + w.RadiusBound) / w.Radius
}

// UndercutRoles reads every non-axis meridian wall and each partial-sweep cap
// in the same order as the revolve builder's face roles. allow is how far the
// recorded axis direction and the sweep's ends lie from those they denote.
func UndercutRoles(
	loops [][]survey2d.SideWalk, classify AxisClassifier,
	pw, c0, c1, phi0, phi1, allow float64, full bool, capRoles [2]string,
) []UndercutRole {
	allow += componentRound
	glo, ghi := revolveangle.Extremes(c0, c1, phi0, phi1, full)
	var roles []UndercutRole
	for li, loop := range loops {
		for _, w := range loop {
			if classify.IsAxis(w.SegmentWalk) {
				continue
			}
			mn, mx := math.Inf(1), math.Inf(-1)
			if w.IsCircular() {
				sigma := 1.0
				if w.Th1 < w.Th0 {
					sigma = -1
				}
				lo, hi := math.Min(w.Th0, w.Th1), math.Max(w.Th0, w.Th1)
				for _, g := range []float64{glo, ghi} {
					// n·p = σ(cosθ·pw + sinθ·g) over the meridian.
					a, b := clearance.TrigRange(pw, g, lo, hi)
					mn = math.Min(mn, math.Min(sigma*a, sigma*b))
					mx = math.Max(mx, math.Max(sigma*a, sigma*b))
				}
			} else {
				length := math.Hypot(w.TanInU, w.TanInV)
				nz, nr := w.TanInV/length, -w.TanInU/length
				for _, g := range []float64{glo, ghi} {
					v := nz*pw + nr*g
					mn = math.Min(mn, v)
					mx = math.Max(mx, v)
				}
			}
			roles = append(roles, UndercutRole{
				Role: fmt.Sprintf("side(%d,%d)", li, w.Segs[0]), Verdict: verdictOf(mn, mx, allow+directionAllow(w)),
			})
		}
	}
	if full {
		return roles
	}

	sin0, cos0 := math.Sincos(phi0)
	sin1, cos1 := math.Sincos(phi1)
	// A cap's outward normal opposes the sweep at the start and follows
	// the sweep at the end.
	for _, endCap := range []struct {
		role string
		v    float64
	}{
		{role: capRoles[0], v: -(c1*cos0 - c0*sin0)},
		{role: capRoles[1], v: c1*cos1 - c0*sin1},
	} {
		roles = append(roles, UndercutRole{Role: endCap.role, Verdict: verdictOf(endCap.v, endCap.v, allow)})
	}
	return roles
}

// QuarterSweep is a sweep read against a pull exactly square to the axis and along the azimuth of whole quarter turn
// Pull. The pull's component along the radius at an azimuth keeps its sign inside each quarter turn, so exact quarter
// numbers decide every sign. A whole quarter turn is an end's exact number; any other end lies well inside a quarter.
type QuarterSweep struct {
	From, To           float64
	FromWhole, ToWhole bool
}

// NewQuarterSweep reads the sweep from phi0 to phi1 in quarter turns from the azimuth pull. ok is false where an end that
// states no whole quarter turn lies too near one to tell them apart.
func NewQuarterSweep(den revolveangle.Sweep, phi0, phi1 float64, pull int) (QuarterSweep, bool) {
	read := func(d revolveangle.Angle, held float64) (float64, bool, bool) {
		if d.Valid() && d.Span == nil && d.Rad.Sign() == 0 {
			if q := new(big.Rat).Mul(d.Turn, big.NewRat(4, 1)); q.IsInt() && q.Num().IsInt64() {
				return float64(q.Num().Int64()) - float64(pull), true, true
			}
		}
		at := held/(math.Pi/2) - float64(pull)
		return at, false, math.Abs(at-math.Round(at)) > 1e-9 && d.Delta(held) < 1e-10
	}
	var s QuarterSweep
	var ok0, ok1 bool
	s.From, s.FromWhole, ok0 = read(den.Phi0, phi0)
	s.To, s.ToWhole, ok1 = read(den.Phi1, phi1)
	return s, ok0 && ok1 && s.From < s.To
}

// radialSigns reports whether the radius looks along the pull, and against it, somewhere inside the sweep.
func (s QuarterSweep) radialSigns(full bool) (along, against bool) {
	if full {
		return true, true
	}
	for k := math.Floor(s.From); k < s.To; k++ {
		if quarter(k) == 0 || quarter(k) == 3 {
			along = true
		} else {
			against = true
		}
	}
	return along, against
}

// quarter is the quarter turn, 0 to 3, that starts at k.
func quarter(k float64) int { return int(math.Mod(math.Mod(k, 4)+4, 4)) }

// Wall decides a wall whose normal has a component away from the axis somewhere (outward) or toward it (inward).
func (s QuarterSweep) Wall(outward, inward, full bool) survey2d.PullVerdict {
	along, against := s.radialSigns(full)
	if outward && against || inward && along {
		return survey2d.PullOpposes
	}
	return survey2d.PullClear
}

// Caps decides the two end caps. A cap at a whole quarter turn is square to the pull or looks exactly along or against
// it. Any other cap opposes where its normal, the sweep's own direction at the end and its reverse at the start, leans
// against the pull.
func (s QuarterSweep) Caps() [2]survey2d.PullVerdict {
	out := [2]survey2d.PullVerdict{survey2d.PullClear, survey2d.PullClear}
	// Sweeping onward turns the radius away from the pull over the first two quarters.
	if !s.FromWhole && quarter(math.Floor(s.From)) >= 2 {
		out[0] = survey2d.PullOpposes
	}
	if !s.ToWhole && quarter(math.Floor(s.To)) < 2 {
		out[1] = survey2d.PullOpposes
	}
	return out
}
