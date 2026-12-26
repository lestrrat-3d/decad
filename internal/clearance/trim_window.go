package clearance

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// ClrAngTol is the dimensionless angular tolerance for parallelism and
// window-membership decisions, matching the evaluator's own 1e-9-relative
// classification style (revolve.go's snapTol).
const ClrAngTol = 1e-9

// AngWindow is a closed angular window [lo, hi] (hi − lo < 2π) or the full
// circle.
type AngWindow struct {
	Lo, Hi float64
	Full   bool
}

// NewAngWindow builds the window. A window is FULL only when it really closes
// on itself: `full` is an ADMISSION — it says every azimuth lies in the trim —
// and a tolerance that rounds a window up to full admits carrier points inside
// the sliver the window is missing. The closed carriers say so themselves (a
// Circle3 edge, a closed sphere/torus meridian, a full revolve) and pass
// `full` directly; nothing else earns it on a near miss.
func NewAngWindow(a, b float64) AngWindow {
	lo, hi := math.Min(a, b), math.Max(a, b)
	if hi-lo >= 2*math.Pi {
		return AngWindow{Full: true}
	}
	return AngWindow{Lo: lo, Hi: hi}
}

// classify reports +1 when th lies in the window with more than margin to
// spare, −1 when it is out by more than margin, 0 in between.
func (w AngWindow) Classify(th, margin float64) int {
	if w.Full {
		return 1
	}
	off := survey2d.Mod2pi(th - w.Lo)
	ext := w.Hi - w.Lo
	if off <= ext {
		if off >= margin && ext-off >= margin {
			return 1
		}
		return 0
	}
	if off-ext > margin && 2*math.Pi-off > margin {
		return -1
	}
	return 0
}

// poleReach is how far pastPoles opens a window beyond a pole, and how near a window's end must be to its pole for that.
const poleReach = 0.5

// toPoles bounds the angles from the two ends of a sphere's meridian window to the poles on their own sides: the ends of
// the half turn that holds the window. A side is infinite where that half turn has no points, on the axis's other side.
func (w AngWindow) toPoles() (lo, hi float64) {
	half := math.Floor((w.Lo + w.Hi) / 2 / math.Pi)
	if w.Full || math.Mod(half, 2) != 0 {
		return math.Inf(1), math.Inf(1)
	}
	// A float multiple of half a turn is off by less than 2^-50 for each half turn. None is needed for the pole at zero.
	to := func(n, off float64) float64 {
		if n == 0 {
			return math.Max(0, off)
		}
		return proofbound.AbsSumUpper(math.Max(0, off), math.Abs(n)*0x1p-50)
	}
	return to(half, w.Lo-half*math.Pi), to(half+1, (half+1)*math.Pi-w.Hi)
}

// pastPoles widens a sphere's meridian window beyond each of its ends that lies at a pole, for a face that goes all the
// way round the axis. Such a face has no edge at its pole: every point of the sphere near the pole belongs to it. start and
// end say which ends of the walk are poles, and rising that the walk starts at Lo. A point's angle lies between the poles,
// so the added range holds one only between such an end and the pole on its side. The two are apart where the walk's end
// was snapped onto the axis, and revolveGapMeter.poleStrip charges those points.
func (w AngWindow) pastPoles(start, end, rising bool) AngWindow {
	if !rising {
		start, end = end, start
	}
	lo, hi := w.toPoles()
	if start && lo <= poleReach {
		w.Lo -= poleReach
	}
	if end && hi <= poleReach {
		w.Hi += poleReach
	}
	return w
}

// LinWindow is a closed interval on a linear coordinate.
type LinWindow struct{ Lo, Hi float64 }

func NewLinWindow(a, b float64) LinWindow {
	return LinWindow{Lo: math.Min(a, b), Hi: math.Max(a, b)}
}

func (w LinWindow) Classify(z, margin float64) int {
	if z >= w.Lo+margin && z <= w.Hi-margin {
		return 1
	}
	if z < w.Lo-margin || z > w.Hi+margin {
		return -1
	}
	return 0
}
