package topo

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// ChordAllowUnproven marks a face that chords a curve and has no proven allowance: a cap Chamfer's face over a curved
// Loft, or a face triangulated again with no proof for the new triangles. A sheet holding one refuses every box, mesh
// and distance of its true faces (UnprovenSheet).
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

// ChordedFaceBound is the mesh bound of a face that states allow, whose vertex and axial bounds come to held. It holds
// where the mesh keeps the source's own triangles, moved (agent-docs/surface-design.md §6.2).
func ChordedFaceBound(held float64, allow float32) float64 {
	if allow <= 0 {
		return held
	}
	return math.Nextafter(float64(allow)+held, math.Inf(1))
}

// MoreThanATriangle reports whether f has more than three corners, so that a mesh of it chooses its triangles.
func MoreThanATriangle(f *Face) bool {
	corners := 0
	for _, loop := range f.Loops {
		corners += len(loop.CoEdges)
	}
	return corners > 3
}

// UnprovenOnNewTriangles marks every face of faces that states an allowance and has more than three corners: its mesh
// takes new triangles, for which no proof is stated. A triangle keeps its own.
func UnprovenOnNewTriangles(faces []*Face) {
	for _, f := range faces {
		if f.ChordAllow > 0 && MoreThanATriangle(f) {
			f.ChordAllow = ChordAllowUnproven
		}
	}
}

// UnboundUnprovenBox states an infinite bound on the box of a sheet with an unproven face, so that every proof that
// reads the box to separate two bodies decides nothing. The payload keeps the finite bound (BoxBoundHolder). A document
// calls it on every body it places.
func UnboundUnprovenBox(b *Body) {
	if !UnprovenSheet(b) || math.IsInf(b.Bounds.Bound.Base(), 1) {
		return
	}
	b.Bounds.Bound = units.Millimeters(math.Inf(1))
	b.Bounds.Exactness = measurement.Approximate
}

// BoxBoundHolder is the payload of a sheet that can hold an unproven face: one of Stitch, Unstitch or PatchEdges.
// HeldBoxBound is the bound of the body's box in millimetres as it was built. It covers the faces that are proven.
type BoxBoundHolder interface {
	HeldBoxBound() float64
}

// HeldBox is b's box as a sheet builder computes with it. Where publication stated an infinite bound it has the finite
// one of b's payload: the document states the infinite one again on a result that has an unproven face, and a proven face
// split out of b needs the finite one. Without such a payload the bound stays infinite, which every builder refuses.
func HeldBox(b *Body) measurement.Box {
	box := b.Bounds
	if !math.IsInf(box.Bound.Base(), 1) {
		return box
	}
	if p, ok := b.ReadPayload().(BoxBoundHolder); ok {
		held := p.HeldBoxBound()
		box.Exactness, box.Bound = measurement.ExactnessOf(held), units.Millimeters(held)
	}
	return box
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
