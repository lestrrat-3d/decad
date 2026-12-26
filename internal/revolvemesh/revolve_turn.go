package revolvemesh

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

const (
	// turnSlack covers the rounding of TurnApart's own products and quotients, and the stretch of a frame and a
	// placement that r3 admits, whose axes are orthonormal within 1e-9.
	turnSlack = 1.1
	// turnUnitSlack covers the rounding of the distance between two unit directions.
	turnUnitSlack = 1e-12
	// turnSizeMin and turnSizeMax bound every radius and section edge, turnSizeMax every coordinate, and turnStepsMax
	// the angular steps. Every ring chord and facet height below is then finite and normal.
	turnSizeMin  = 0x1p-100
	turnSizeMax  = 0x1p100
	turnStepsMax = 1 << 30
	// turnMoveFloor covers the underflow of a displacement at or near zero, and keeps every product with it normal.
	turnMoveFloor = 0x1p-1000
)

// TurnApart reports whether the mesh of a full turn has no two facets that meet outside the corners they share,
// whichever way every vertex moves by up to delta, the bound on the stored vertices. False proves nothing.
//
// samples are the closed section loops, turned in nPhi equal steps of exactly one turn. A loop may have one edge on the
// axis, which sweeps nothing: its section is the open line between that edge's two poles. within is a lower bound on the
// distance between two section edges of one loop that share no corner, across one between two loops. The frame and the
// placement must be orthonormal within 1e-9.
//
// Two points of the exact mesh at distance d are joined by a path on it no longer than reach·d. The displacement of the
// vertices, linear on each facet, changes by at most 3·move/height per unit of that path. While that times reach is
// below one, no two points can meet (agent-docs/tessellation-design.md §9).
func TurnApart(samples [][]RevMeridian, nPhi int, within, across, delta float64) bool {
	if !TurnEligible(samples, nPhi) {
		return false
	}
	sin, cos := math.Sincos(math.Pi / float64(nPhi))
	gap, reach, height := 0.0, 0.0, math.Inf(1)
	for _, loop := range samples {
		n := len(loop)
		length, sharpest, open := 0.0, 1.0, false
		last := &loop[n-1]
		inU, inV := loop[0].Z-last.Z, loop[0].Rho-last.Rho
		in := math.Hypot(inU, inV)
		for k := range loop {
			s, next := &loop[k], &loop[(k+1)%n]
			gap = max(gap, proofbound.IntervalFloatError(s.ZIv, s.Z), proofbound.IntervalFloatError(s.RhoIv, s.Rho))
			outU, outV := next.Z-s.Z, next.Rho-s.Rho
			out := math.Hypot(outU, outV)
			if s.OnAxis && next.OnAxis {
				open, inU, inV, in = true, outU, outV, out
				continue
			}
			// Half the distance between the unit directions from this corner to its two neighbours is the sine of
			// half the angle between the edges.
			if !s.OnAxis {
				sharpest = min(sharpest, math.Hypot(outU/out+inU/in, outV/out+inV/in)/2-turnUnitSlack)
			}
			// A facet has a ring chord as base, no side longer than the edge and the longer chord together, and at
			// least half the area of the shorter chord times the cell's height. A cell at a pole has one chord.
			low, high := 2*sin*min(s.Rho, next.Rho), 2*sin*max(s.Rho, next.Rho)
			if s.OnAxis || next.OnAxis {
				low = high
			}
			height = min(height, low*cos*out/(out+high))
			length += out
			inU, inV, in = outU, outV, out
		}
		if !(sharpest > 0) {
			return false
		}
		reach = max(reach, 1/sharpest)
		if n > 3 {
			// The path between two such edges takes the shorter way round a closed section.
			if !open {
				length /= 2
			}
			reach = max(reach, length/within)
		}
	}
	reach = reach/cos + (1+1/cos)*math.Pi/(2*cos*cos)
	move := turnSlack*(math.Sqrt2*gap+2*delta) + turnMoveFloor
	return 3*move*reach < height && (len(samples) == 1 || 2*move < cos*across)
}

// TurnEligible reports whether TurnApart can apply to the section: at least three steps, and closed loops of at least
// three samples, all of ordinary size, each clear of the axis but for at most one edge that lies on it. It reads each sample once, so a caller can ask before it
// measures the gaps.
func TurnEligible(samples [][]RevMeridian, nPhi int) bool {
	if nPhi < 3 || nPhi > turnStepsMax || len(samples) == 0 {
		return false
	}
	for _, loop := range samples {
		if len(loop) < 3 {
			return false
		}
		poles, axisEdges := 0, 0
		for k := range loop {
			s, next := &loop[k], &loop[(k+1)%len(loop)]
			if s.OnAxis {
				poles++
				if next.OnAxis {
					axisEdges++
				}
			}
			if s.OnAxis != (s.Rho == 0) || !s.OnAxis && !turnSized(s.Rho) || !(math.Abs(s.Z) < turnSizeMax) ||
				!turnSized(math.Hypot(next.Z-s.Z, next.Rho-s.Rho)) {
				return false
			}
		}
		if poles != 2*axisEdges || axisEdges > 1 {
			return false
		}
	}
	return true
}

func turnSized(x float64) bool { return x > turnSizeMin && x < turnSizeMax }
