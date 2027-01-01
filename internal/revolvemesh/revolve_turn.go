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
	// turnSweepMax is half a turn, with room for the rounding of a recorded half turn.
	turnSweepMax = math.Pi * (1 + 1e-9)
	// turnMoveFloor covers the underflow of a displacement at or near zero, and keeps every product with it normal.
	turnMoveFloor = 0x1p-1000
)

// TurnApart reports whether the mesh of a full turn has no two facets that meet outside the corners they share,
// whichever way every vertex moves by up to delta, the bound on the stored vertices. False proves nothing.
//
// samples are the closed section loops, turned in nPhi equal steps of exactly one turn. An edge on the axis sweeps
// nothing, so it cuts its loop into chains (TurnChains): each is an open line from one pole to another, or the whole
// closed loop where the loop has no such edge. within is a lower bound on the distance between two edges of one chain
// that share no corner, across one between two chains. The frame and the placement must be orthonormal within 1e-9.
//
// Two points of the exact mesh of one chain at distance d are joined by a path on it no longer than reach·d. The
// displacement of the vertices, linear on each facet, changes by at most 3·move/height per unit of that path. While
// that times reach is below one, no two points can meet (agent-docs/tessellation-design.md §9). Two chains stay apart
// while twice move is below their distance.
func TurnApart(samples [][]RevMeridian, nPhi int, within, across, delta float64) bool {
	if !TurnEligible(samples, nPhi) {
		return false
	}
	return turnProof(samples, math.Pi/float64(nPhi), math.Inf(1), within, across, delta)
}

// PartTurnApart is TurnApart for the closed mesh of a sweep of at most half a turn in nPhi equal steps, whose two
// ends are flat caps. Every loop must lie clear of the axis (PartTurnEligible). capHeight is a lower bound on the
// height of every cap facet, each of which turns one way with its section (agent-docs/tessellation-design.md §3).
//
// A point of a wall reaches a cap's half plane round its ring, and from there a point of that cap by the straight
// segment between them, with every stretch that leaves the section replaced by the way round the loop it left. That
// path is no longer than TurnApart's. The facet heights that admit a move also keep the two caps apart: they lie in
// different half planes, and no ring's height exceeds its radius times the sine of one step.
func PartTurnApart(samples [][]RevMeridian, nPhi int, sweep, capHeight, within, across, delta float64) bool {
	if !PartTurnEligible(samples, nPhi, sweep) || !(capHeight > 0) {
		return false
	}
	return turnProof(samples, sweep/(2*float64(nPhi)), capHeight, within, across, delta)
}

// PartTurnEligible reports whether PartTurnApart can apply to the section and the sweep.
func PartTurnEligible(samples [][]RevMeridian, nPhi int, sweep float64) bool {
	if !(sweep > 0 && sweep <= turnSweepMax) || !TurnEligible(samples, nPhi) {
		return false
	}
	for _, loop := range samples {
		for k := range loop {
			if loop[k].OnAxis {
				return false
			}
		}
	}
	return true
}

// turnProof is the proof of TurnApart and PartTurnApart. half is half the angle of one step, and capHeight the least
// height of the facets that no ring carries.
func turnProof(samples [][]RevMeridian, half, capHeight, within, across, delta float64) bool {
	sin, cos := math.Sincos(half)
	gap, reach, height := 0.0, 0.0, capHeight
	chains := TurnChains(samples)
	for _, chain := range chains {
		n := len(chain.At)
		loop := samples[chain.Loop]
		edges := n
		if chain.Open {
			edges = n - 1
		}
		length, sharpest := 0.0, 1.0
		first, last := &loop[chain.At[0]], &loop[chain.At[n-1]]
		// An open chain starts at a pole, whose corner is not read.
		inU, inV := first.Z-last.Z, first.Rho-last.Rho
		in := math.Hypot(inU, inV)
		for _, k := range chain.At {
			s := &loop[k]
			gap = max(gap, proofbound.IntervalFloatError(s.ZIv, s.Z), proofbound.IntervalFloatError(s.RhoIv, s.Rho))
		}
		for e := range edges {
			s, next := &loop[chain.At[e]], &loop[chain.At[(e+1)%n]]
			outU, outV := next.Z-s.Z, next.Rho-s.Rho
			out := math.Hypot(outU, outV)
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
			if !chain.Open {
				length /= 2
			}
			reach = max(reach, length/within)
		}
	}
	reach = reach/cos + (1+1/cos)*math.Pi/(2*cos*cos)
	move := turnSlack*(math.Sqrt2*gap+2*delta) + turnMoveFloor
	return 3*move*reach < height && (len(chains) == 1 || 2*move < cos*across)
}

// TurnChain is one run of a section loop that sweeps one connected surface: At indexes its samples in order. An open
// chain runs from the pole that ends one axis edge to the pole that starts the next.
type TurnChain struct {
	Loop int
	At   []int
	Open bool
}

// TurnChains cuts every loop at its edges on the axis, those whose two ends lie on it.
func TurnChains(samples [][]RevMeridian) []TurnChain {
	var out []TurnChain
	for li, loop := range samples {
		n := len(loop)
		axis := func(k int) bool { return loop[k].OnAxis && loop[(k+1)%n].OnAxis }
		open := false
		for k := range n {
			if !axis(k) {
				continue
			}
			open = true
			chain := TurnChain{Loop: li, Open: true}
			for j := 1; j <= n; j++ {
				at := (k + j) % n
				chain.At = append(chain.At, at)
				if j > 1 && loop[at].OnAxis {
					break
				}
			}
			out = append(out, chain)
		}
		if !open {
			chain := TurnChain{Loop: li, At: make([]int, n)}
			for k := range chain.At {
				chain.At[k] = k
			}
			out = append(out, chain)
		}
	}
	return out
}

// TurnEligible reports whether TurnApart can apply to the section: at least three steps, and closed loops of at least
// three samples, all of ordinary size, each clear of the axis but for edges that lie on it, every pole the end of
// exactly one such edge. It reads each sample once, so a caller can ask before it measures the gaps.
func TurnEligible(samples [][]RevMeridian, nPhi int) bool {
	if nPhi < 3 || nPhi > turnStepsMax || len(samples) == 0 {
		return false
	}
	for _, loop := range samples {
		n := len(loop)
		if n < 3 {
			return false
		}
		for k := range loop {
			s, next, prev := &loop[k], &loop[(k+1)%n], &loop[(k+n-1)%n]
			if s.OnAxis && next.OnAxis == prev.OnAxis {
				return false
			}
			if s.OnAxis != (s.Rho == 0) || !s.OnAxis && !turnSized(s.Rho) || !(math.Abs(s.Z) < turnSizeMax) ||
				!turnSized(math.Hypot(next.Z-s.Z, next.Rho-s.Rho)) {
				return false
			}
		}
	}
	return true
}

func turnSized(x float64) bool { return x > turnSizeMin && x < turnSizeMax }
