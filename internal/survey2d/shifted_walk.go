package survey2d

import "github.com/lestrrat-3d/decad/internal/proofbound"

// ShiftedWalk is w with its bounds widened for a record whose arcs, and every corner on one, lie up to by off the
// denoted ones, while each line still lies on its own line (agent-docs/prism-boolean-design.md, the arc radius shift).
// An arc keeps its centre, so its radius and end bounds widen. A line keeps its endpoints' plane bounds, which state the
// line itself, and widens only the radial bounds of its ends, which slide along it.
func ShiftedWalk(w SegmentWalk, by float64) SegmentWalk {
	if by == 0 {
		return w
	}
	widen := func(b float64) float64 { return proofbound.AbsSumUpper(b, by) }
	w.StartVBound, w.EndVBound = widen(w.StartVBound), widen(w.EndVBound)
	if w.IsCircular() {
		w.StartBound = proofbound.WalkEndBound{U: widen(w.StartBound.U), V: widen(w.StartBound.V)}
		w.EndBound = proofbound.WalkEndBound{U: widen(w.EndBound.U), V: widen(w.EndBound.V)}
		w.RadiusBound = widen(w.RadiusBound)
	}
	return w
}

// ShiftLoops applies ShiftedWalk to every walk of loops in place.
func ShiftLoops(loops [][]SideWalk, by float64) {
	for _, loop := range loops {
		for i := range loop {
			loop[i].SegmentWalk = ShiftedWalk(loop[i].SegmentWalk, by)
		}
	}
}
