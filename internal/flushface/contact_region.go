package flushface

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// ContactRegion encloses a solid or patch in axial and diagonal slabs.
type ContactRegion [9][2]float64

var slabAxes = [9]r3.Vec{
	{X: 1}, {Y: 1}, {Z: 1},
	{X: 1, Y: 1}, {X: 1, Y: -1}, {X: 1, Z: 1}, {X: 1, Z: -1}, {Y: 1, Z: 1}, {Y: 1, Z: -1},
}

// EncloseContact bounds all points and their distance pad in each slab.
func EncloseContact(points []r3.Vec, pad float64) ContactRegion {
	var out ContactRegion
	pad = proofbound.AbsSumUpper(pad, pad)
	for i, axis := range slabAxes {
		lo, hi := math.Inf(1), math.Inf(-1)
		for _, p := range points {
			d := p.Dot(axis)
			lo, hi = min(lo, d), max(hi, d)
		}
		out[i] = [2]float64{
			math.Nextafter(math.Nextafter(lo, math.Inf(-1))-pad, math.Inf(-1)),
			math.Nextafter(math.Nextafter(hi, math.Inf(1))+pad, math.Inf(1)),
		}
	}
	return out
}

// EncloseContactBox bounds an axis-aligned box in the same slab directions.
func EncloseContactBox(box [2]r3.Vec) ContactRegion {
	a, b := box[0], box[1]
	return EncloseContact([]r3.Vec{
		a, b, {X: a.X, Y: a.Y, Z: b.Z}, {X: a.X, Y: b.Y, Z: a.Z}, {X: a.X, Y: b.Y, Z: b.Z},
		{X: b.X, Y: a.Y, Z: a.Z}, {X: b.X, Y: a.Y, Z: b.Z}, {X: b.X, Y: b.Y, Z: a.Z},
	}, 0)
}

// Within returns false when an axis proves a gap greater than the pad.
func (r ContactRegion) Within(s ContactRegion, pad float64) bool {
	pad = proofbound.AbsSumUpper(pad, pad)
	for i, a := range r {
		b := s[i]
		if math.Nextafter(a[0]-b[1], math.Inf(-1)) > pad ||
			math.Nextafter(b[0]-a[1], math.Inf(-1)) > pad {
			return false
		}
	}
	return true
}
