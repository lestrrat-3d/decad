// Package screwshell builds the surface a straight-flanked groove leaves on a cylinder between two planes square to its
// axis (agent-docs/thread-surface-design.md). Every corner lies on the true surface and no Boolean runs. The package
// bounds how far the facets leave the true surface, and how far the corners may move before two facets touch.
package screwshell

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// maxFacets is the most facets a shell may have, the ceiling a coil has.
const maxFacets = 1 << 20

// Input is the groove over one turn, and the cylinder it is cut into.
type Input struct {
	// Q holds the groove's corners low mouth, low root, high root and high mouth, each as its radius and its height at
	// turn zero. The corners rise by P a turn.
	Q [4][2]float64
	// R is the cylinder's radius, P the pitch and L the cylinder's length.
	R, P, L float64
	// Turns is where a stopped groove ends, in turns. A groove that is not Stopped runs out of both ends.
	Turns   float64
	Stopped bool
	// Left is a left-handed groove, and External one cut into a rod.
	Left, External bool
	// N is the least number of stations a turn.
	N int
	// At places a point: across the axis at angle zero, across it a quarter turn on, and along it.
	At func(x, y, z float64) r3.Vec
	// Size is the sum of the largest coordinates At works with.
	Size float64
	// Slip is how far the held placement may put a point from the denoted one.
	Slip float64
	// Fine is the most a chord of the finer rings past a stopped groove spans, in radians.
	Fine float64
	// Gap is the clear width between the root and the plate's ring, less the plate's own bound. Zero means no plate.
	Gap float64
	// Work is the caller's budget for Choose and Build, or nil for Build to look at its context alone.
	Work *proofbound.WorkBudget

	full float64 // the cylinder's length where L stops short of it
}

// charge counts n units of work before they are done.
func (in Input) charge(n int) error {
	if in.Work == nil {
		return nil
	}
	return in.Work.SpendWork(uint64(n))
}

// Groove is a thread plan's profile as Input.Q. The plan states which corners are root and which are mouth, and plans
// the mouth past the surface, so each mouth corner is brought back along its flank to the radius r. The side is not read
// from which corner lies farther from the surface: in a groove shallower than the overshoot that is the mouth.
func Groove(p [4][2]float64, r float64, external bool) [4][2]float64 {
	if external {
		p = [4][2]float64{p[3], p[0], p[1], p[2]}
	}
	for _, e := range [2][2]int{{0, 1}, {3, 2}} {
		m, q := p[e[0]], p[e[1]]
		p[e[0]] = [2]float64{r, q[1] + (m[1]-q[1])*(r-q[0])/(m[0]-q[0])}
	}
	return p
}

// Admit reports why the groove has no shell, or an empty string. It requires a mouth at the radius, a root on the
// material side, and flanks too shallow for a cell of the least step to fold.
func (in Input) Admit() string {
	if in.Q[0][0] != in.R || in.Q[3][0] != in.R || in.Q[1][0] != in.Q[2][0] || in.Q[1][0] == in.R ||
		in.External != (in.Q[1][0] < in.R) {
		return "the groove has no depth"
	}
	low := in.least()
	w := 1 / float64(in.N)
	for i := range 3 {
		dz := in.Q[i+1][1] - in.Q[i][1]
		if !(dz > 0) {
			return "a face of the groove is too narrow"
		}
		if s := math.Abs(in.Q[i+1][0]-in.Q[i][0]) / dz; !(s*in.P*w < 0.5*low) {
			return "a flank is too steep"
		}
	}
	if !(in.Q[0][1]+in.P-in.Q[3][1] > 0) {
		return "the land is too narrow"
	}
	return ""
}

// least is the least radius of the groove's corners.
func (in Input) least() float64 { return min(in.Q[0][0], in.Q[1][0]) }

// radius is the true surface's radius at the angle turn, in turns, and the height z.
func (in Input) radius(turn, z float64) float64 {
	x := frac((z-in.Q[0][1])/in.P-turn)*in.P + in.Q[0][1]
	for i := range 3 {
		a, b := in.Q[i], in.Q[i+1]
		if x <= b[1] {
			return a[0] + (b[0]-a[0])*(x-a[1])/(b[1]-a[1])
		}
	}
	return in.R
}

// same is how far rounding and the held placement may part two readings of one crossing, in turns.
func (in Input) same() float64 {
	return (0x1p-46*(4+max(in.L, in.full)/in.P+in.Turns) + in.Slip/in.P) * (1 + 0x1p-50)
}

// floats is the most that rounding and the snapping of crossings move a corner, before the held placement moves it.
func (in Input) floats() float64 {
	return 0x1p-48*(in.Size+in.R+max(in.L, in.full)+2*in.P) + 2*in.same()*in.P
}

// round is the most that floats and the held placement move a corner.
func (in Input) round() float64 { return (in.floats() + in.Slip) * (1 + 0x1p-50) }

// Rounding is the most that floats move a corner off the exact figures Margin speaks of.
func (in Input) Rounding() float64 { return 3 * in.round() }

func frac(x float64) float64 { return x - math.Floor(x) }
