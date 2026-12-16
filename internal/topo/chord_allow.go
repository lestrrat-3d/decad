package topo

import (
	"math"

	"github.com/lestrrat-3d/r3"
)

// ChordAllowUnproven marks a face that chords a curve and has no proven allowance: a cap Chamfer's face over a curved
// Loft. A sheet holding one refuses every reading of its true faces (UnprovenSheet).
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

// ChordAllowFor is the allowance a face of a Loft holds for departure, the distance its mesh proof states. The extra
// float32 step covers the stretch of the frames and placement the departure was measured before: r3 admits a basis
// only within 1e-9 of orthonormal.
func ChordAllowFor(departure float64) float32 {
	allow := ChordAllowUpper(departure)
	if allow == 0 {
		return 0
	}
	return math.Nextafter32(allow, float32(math.Inf(1)))
}

// ChordedFaceBound is the mesh bound of a face that states allow, whose vertex and axial bounds come to held. A face
// triangulated again after a weld moved its vertices reaches up to five times held past the allowance
// (agent-docs/surface-design.md §6.2); six covers the rounding of this sum.
func ChordedFaceBound(held float64, allow float32) float64 {
	if allow <= 0 {
		return held
	}
	return math.Nextafter(float64(allow)+6*held, math.Inf(1))
}

// UnprovenSheet reports whether b is a sheet holding a face that chords a curve with no proven allowance. No box, mesh
// or distance of it is claimed for the true faces.
func UnprovenSheet(b *Body) bool {
	if b.Kind != BodySheet {
		return false
	}
	for _, lump := range b.Lumps {
		for _, shell := range lump.Shells {
			for _, face := range shell.Faces {
				if face.ChordAllow < 0 {
					return true
				}
			}
		}
	}
	return false
}
