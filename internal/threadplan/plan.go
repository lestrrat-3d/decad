// Package threadplan computes the groove profile and coil length of an ISO
// metric thread (agent-docs/thread-design.md). It works on plain millimetre
// data and touches no body, document or sketch.
package threadplan

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
)

// ISO 68-1 basic profile ratios, as fractions of the pitch P. H is the height
// of the sharp 60 degree triangle, √3/2·P.
const (
	height          = 0.8660254037844386   // √3/2
	externalDepth   = height * 17.0 / 24.0 // h3 of an external thread, 0.61343·P
	internalDepth   = height * 5.0 / 8.0   // depth of an internal thread's groove, 0.54127·P
	externalFlat    = 1.0 / 8.0            // root flat of an external thread
	internalFlat    = 1.0 / 4.0            // root flat of an internal thread
	flankSlope      = 0.5773502691896257   // tan 30 degrees: each flank widens the groove by this per unit of depth
	mouthOvershoot  = 0.05                 // how far the groove mouth opens past the surface, as a fraction of P
	startMargin     = 0.05                 // how far the first groove lies clear of the start plane, as a fraction of P
	maxProfileRatio = 0.95                 // the groove's axial width stays below this fraction of P, so turns never meet
)

// Plan is the groove profile and the coil that cuts it.
type Plan struct {
	// Profile is the groove polygon in the axis plane, as (radial, axial)
	// millimetres, its corners in order around the boundary. The axial coordinate is measured
	// from the start of the threaded length along the axis, and the first
	// groove is centred just before that start.
	Profile [4][2]float64
	// Turns is the number of turns, fractional, that carries the groove past
	// the far end of the threaded length.
	Turns float64
}

// Compute plans a thread cut into a cylindrical surface of the given radius.
// An external thread cuts a groove into a rod, and radius is its major radius.
// An internal thread cuts a groove out of a bore, and radius is its minor
// (drilled) radius. length is the axial length to thread. All three numbers are
// positive and finite.
//
// With partial false the groove runs out past the far end of length, so every
// point of it is cut at every angle. With partial true the coil stops where its
// last groove's far flank meets length, so the thread ends there with the
// coil's flat end and the groove never reaches past length.
func Compute(radius, pitch, length float64, external, partial bool) (Plan, error) {
	return ComputeForm(radius, pitch, length, external, partial, Form{})
}

// Form is a symmetric trapezoidal groove: the slope of each flank (tan of half
// the included angle, the flank's axial widening per unit of depth), the
// groove's depth and the width of its root flat, all millimetres bar the
// slope. The zero Form is the ISO basic profile of the pitch.
type Form struct {
	Slope, Depth, Flat float64
	// BackSlope is the slope of the flank toward the far end of the thread, when
	// it differs from Slope, the flank toward the start. Zero means Slope: a
	// symmetric groove.
	BackSlope float64
}

type magnitude struct {
	name  string
	value float64
}

// requirePositive refuses the first of values that is not positive and finite.
// With several bad values the error names the one listed first.
func requirePositive(values ...magnitude) error {
	for _, m := range values {
		if !(m.value > 0) || math.IsInf(m.value, 0) {
			return fmt.Errorf(`%w: the thread %s must be positive and finite`, decaderr.ErrDegenerate, m.name)
		}
	}
	return nil
}

// ComputeForm is [Compute] for a groove of the given form. A zero form is the
// ISO profile; any other must hold a positive finite slope, depth and flat.
func ComputeForm(radius, pitch, length float64, external, partial bool, form Form) (Plan, error) {
	if err := requirePositive(magnitude{"radius", radius}, magnitude{"pitch", pitch}, magnitude{"length", length}); err != nil {
		return Plan{}, err
	}
	slope := flankSlope
	backSlope := 0.0
	depth, flat := externalDepth*pitch, externalFlat*pitch
	if !external {
		depth, flat = internalDepth*pitch, internalFlat*pitch
	}
	if form != (Form{}) {
		err := requirePositive(magnitude{"flank slope", form.Slope}, magnitude{"depth", form.Depth}, magnitude{"root flat", form.Flat})
		if err != nil {
			return Plan{}, err
		}
		slope, depth, flat = form.Slope, form.Depth, form.Flat
		if form.BackSlope != 0 {
			if !(form.BackSlope > 0) || math.IsInf(form.BackSlope, 0) {
				return Plan{}, fmt.Errorf(`%w: the thread back flank slope must be positive and finite`, decaderr.ErrDegenerate)
			}
			backSlope = form.BackSlope
		}
	}
	root, mouth := radius-depth, radius+mouthOvershoot*pitch
	if !external {
		root, mouth = radius+depth, radius-mouthOvershoot*pitch
	}
	if root <= 0 || mouth <= 0 {
		return Plan{}, fmt.Errorf(`%w: a %g mm pitch is too coarse for a %g mm radius: the groove reaches the axis`,
			decaderr.ErrDegenerate, pitch, radius)
	}
	if backSlope == 0 {
		backSlope = slope
	}
	// lead and trail are how far the groove's mouth reaches from the middle of its root toward
	// the start of the thread and toward its far end.
	lead := flat/2 + math.Abs(mouth-root)*slope
	trail := flat/2 + math.Abs(mouth-root)*backSlope
	if lead+trail >= maxProfileRatio*pitch {
		return Plan{}, fmt.Errorf(`%w: the groove is %g mm wide, too wide for a %g mm pitch`,
			decaderr.ErrDegenerate, lead+trail, pitch)
	}
	first := -trail - startMargin*pitch
	var p [4][2]float64
	if external {
		p = [4][2]float64{{root, first - flat/2}, {root, first + flat/2}, {mouth, first + trail}, {mouth, first - lead}}
	} else {
		p = [4][2]float64{{mouth, first - lead}, {root, first - flat/2}, {root, first + flat/2}, {mouth, first + trail}}
	}
	turns := (length + lead + trail + 2*startMargin*pitch) / pitch
	if partial {
		// The last groove's centre advances to length-half, from -half-margin.
		turns = (length + startMargin*pitch) / pitch
	}
	return Plan{Profile: p, Turns: turns}, nil
}
