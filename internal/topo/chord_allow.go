package topo

import (
	"math"

	"github.com/lestrrat-3d/r3"
)

// ChordAllowUnproven marks a face that chords a curve and has no proven allowance: a cap Chamfer's face over a curved
// Loft. Box and distance readers treat it as they would none; a reader that would claim something about the true face
// declines.
const ChordAllowUnproven float32 = -1

// ChordAllowUpper is mm rounded up to the float32 a Face holds. A value past math.MaxFloat32, or a NaN, is +Inf, which
// every reader refuses: it is never wrapped or cut to a smaller number.
func ChordAllowUpper(mm float64) float32 {
	if !(mm <= math.MaxFloat32) {
		return float32(math.Inf(1))
	}
	f := float32(mm)
	if float64(f) < mm {
		f = math.Nextafter32(f, float32(math.Inf(1)))
	}
	return f
}

// ChordAllowUnder is a face's allowance on a copy under xform. r3 admits a frame only within 1e-9 of orthonormal, so
// one float32 step up covers the stretch of a placement. Zero and ChordAllowUnproven stay.
func ChordAllowUnder(allow float32, xform r3.Transform) float32 {
	if allow <= 0 || xform == r3.Identity() {
		return allow
	}
	return math.Nextafter32(allow, float32(math.Inf(1)))
}
