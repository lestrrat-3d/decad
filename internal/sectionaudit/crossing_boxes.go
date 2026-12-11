package sectionaudit

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

type crossingBox struct {
	loU, loV, hiU, hiV float64
	du, dv             float64
	line, valid        bool
}

// crossingBoxes encloses the endpoints and the full supporting circle of an
// arc. Using the full circle also covers the angular slack in angleWithin.
func crossingBoxes(segs []Entry, floor float64) ([]crossingBox, float64) {
	if len(segs) < 16 || floor < 0 || proofbound.IsNonFinite(floor) {
		return nil, 0
	}
	boxes := make([]crossingBox, len(segs))
	scale := 1.0
	for i, seg := range segs {
		w := seg.w
		d := math.Max(math.Max(math.Abs(w.StartU), math.Abs(w.EndU)),
			math.Max(math.Abs(w.StartV), math.Abs(w.EndV)))
		b := crossingBox{
			loU: math.Min(w.StartU, w.EndU), loV: math.Min(w.StartV, w.EndV),
			hiU: math.Max(w.StartU, w.EndU), hiV: math.Max(w.StartV, w.EndV),
			line: w.IsLine(), valid: true,
		}
		if b.line {
			b.du, b.dv = w.EndU-w.StartU, w.EndV-w.StartV
		} else {
			if !w.IsCircular() || !(w.Radius > 0) ||
				!(math.Abs(w.Th0) <= 32*math.Pi && math.Abs(w.Th1) <= 32*math.Pi) {
				continue
			}
			d = math.Max(d, math.Max(w.Radius, math.Max(math.Abs(w.CU), math.Abs(w.CV))))
			b.loU, b.loV = math.Min(b.loU, w.CU-w.Radius), math.Min(b.loV, w.CV-w.Radius)
			b.hiU, b.hiV = math.Max(b.hiU, w.CU+w.Radius), math.Max(b.hiV, w.CV+w.Radius)
		}
		if !(d <= 0x1p100) {
			continue
		}
		boxes[i] = b
		scale = math.Max(scale, d)
	}

	// Leave more than the contact floor, CircleCircle's tolerance, and the
	// rounding allowances below. Round both the circle bounds and the
	// padded upper ends outward. An infinite upper end cannot decide a gap.
	margin := math.Nextafter(math.Nextafter(floor+Tolerance, math.Inf(1))+scale*0x1p-17, math.Inf(1))
	for i := range boxes {
		b := &boxes[i]
		b.loU, b.loV = math.Nextafter(b.loU, math.Inf(-1)), math.Nextafter(b.loV, math.Inf(-1))
		b.hiU = math.Nextafter(math.Nextafter(b.hiU, math.Inf(1))+margin, math.Inf(1))
		b.hiV = math.Nextafter(math.Nextafter(b.hiV, math.Inf(1))+margin, math.Inf(1))
	}
	return boxes, scale * scale * 0x1p-23
}

// separatedCrossingBoxes checks for a coordinate gap beyond the roundoff
// of the legacy predicates. Write S for the scale, e for 2^-53.
//
// A reported line crossing has t,u in [0,1]. Each of its three determinants
// has error at most 256e*S². Substitute the rounded determinants and quotients
// in q*det = r*cross(q,s) - s*cross(q,r) for the two line directions r,s.
// The evaluated parameters leave a coordinate residual of at most
// 2048e*S³/|det|. The determinant gate bounds this by S*2^-18
// even allowing the two determinant evaluations to round differently.
//
// For line/circle, a reported root is within a few ulps of the line box
// because s/length is in [0,1]. Substitution in the squared distance to the
// centre leaves at most 4096e*S² of residual: all products are of bounded
// coordinates, the direction is normalized, and the squared rounded square
// root differs from the nonnegative discriminant by at most a few ulps.
// Even at a tangent this is less than S*2^-20 of radial departure.
// Separated circle boxes already exceed CircleCircle's own radius-sum gate.
//
// Distance candidates use the endpoints, a clamped line projection, or a
// normalized radius direction or radial gap. Their coordinate roundoff is
// smaller than the padding, and separated circle boxes exclude the concentric
// shortcut. Ill-conditioned line pairs use the original predicates.
func separatedCrossingBoxes(a, b crossingBox, detFloor float64) bool {
	if !a.valid || !b.valid ||
		!(a.hiU < b.loU || b.hiU < a.loU || a.hiV < b.loV || b.hiV < a.loV) {
		return false
	}
	return !a.line || !b.line || math.Abs(a.du*b.dv-a.dv*b.du) >= detFloor
}
