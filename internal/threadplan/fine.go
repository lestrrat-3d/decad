package threadplan

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/coil"
)

// Circle is a circle about the thread's axis: its radius and its height on the profile's axial coordinate.
type Circle struct{ Radius, At float64 }

// End is a flat or conical face the thread runs out through: the ring between two circles about the axis. A face square
// to the axis has both at one height.
type End struct{ Inner, Outer Circle }

const (
	// cornerMiss is how far, in millimetres, the groove's or the cylinder's held surface may let a corner slide where
	// the groove crosses an end. The crossing divides a surface's own departure by the thread's slope.
	cornerMiss = 0.002
	// maxParts is the most parts a station step is split into.
	maxParts = 32
	// splitReach is how many station steps each side of a crossing are split.
	splitReach = 1.5
)

// slope is the tangent of the helix angle where it is smallest, on the groove's largest radius: the angle at which the
// groove crosses a face square to the axis.
func (p Plan) slope(pitch float64) float64 {
	rho := 0.0
	for _, c := range p.Profile {
		rho = max(rho, c[0])
	}
	return pitch / (2 * math.Pi * rho)
}

// Chord is the chord tolerance, in millimetres, the threaded cylinder is meshed at (agent-docs/thread-design.md T9).
func (p Plan) Chord(pitch float64) float64 { return cornerMiss * p.slope(pitch) }

// FineRuns lists the station steps the groove's coil splits further (agent-docs/thread-design.md T9): the steps around
// every point where a corner of the groove's profile crosses one of ends, or one of its sides crosses an end's rim. The
// split grows as the thread's slope falls. perTurn is the coil's station density, and a split past limit stations is
// given up.
func FineRuns(plan Plan, pitch float64, ends []End, perTurn, limit int64) []coil.StationRun {
	n := int64(math.Ceil(plan.Turns * float64(perTurn)))
	if n <= 0 || n > limit {
		return nil
	}
	parts := int64(maxParts)
	for m := int64(2); m < maxParts; m++ {
		if d, ok := plan.departure(pitch, perTurn*m); ok && d <= cornerMiss*plan.slope(pitch) {
			parts = m
			break
		}
	}
	fine := make([]bool, n)
	mark := func(height, profileHeight float64) {
		at := (height - profileHeight) / pitch / plan.Turns * float64(n)
		for j := max(0, int64(math.Ceil(at-0.5-splitReach))); j < n && float64(j) <= at-0.5+splitReach; j++ {
			fine[j] = true
		}
	}
	for _, e := range ends {
		for i, c := range plan.Profile {
			if at, ok := e.heightAt(c[0]); ok {
				mark(at, c[1])
			}
			d := plan.Profile[(i+1)%len(plan.Profile)]
			for _, rim := range [2]Circle{e.Inner, e.Outer} {
				if (c[0]-rim.Radius)*(d[0]-rim.Radius) < 0 {
					mark(rim.At, c[1]+(d[1]-c[1])*(rim.Radius-c[0])/(d[0]-c[0]))
				}
			}
		}
	}
	var runs []coil.StationRun
	for j := int64(0); j < n; j++ {
		if !fine[j] {
			continue
		}
		end := j + 1
		for end < n && fine[end] {
			end++
		}
		runs = append(runs, coil.StationRun{First: j, Last: end, Parts: parts})
		j = end
	}
	if _, ok := coil.SplitCount(n, runs, limit); !ok {
		return nil
	}
	return slices.Clip(runs)
}

// heightAt is the height of the end at radius rho, and false where the end does not reach it.
func (e End) heightAt(rho float64) (float64, bool) {
	if rho < e.Inner.Radius || rho > e.Outer.Radius {
		return 0, false
	}
	if e.Inner.At == e.Outer.At || e.Inner.Radius == e.Outer.Radius {
		return e.Inner.At, true
	}
	return e.Inner.At + (e.Outer.At-e.Inner.At)*(rho-e.Inner.Radius)/(e.Outer.Radius-e.Inner.Radius), true
}
