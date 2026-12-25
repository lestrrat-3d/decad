package screwshell

import "math"

// Margin is half a floor under the distance between any two pieces (facets, edges, corners) that share no corner, where
// one is of the shell or of a strip between its rims and the plate's ring. While each corner moves by less than that,
// no two such pieces can touch. It reads the groove, the stations and gap alone, where gap is the clear width between the
// root and the ring. need is the most the plate's held corners stand off the exact ring. Zero proves nothing.
//
// The figures: h is the least height between two corners of one station, or of a corner over an end's plane; c a floor
// under the distance of a corner from the half-plane of a station it is not on; open the clear width left beside the
// ring once chords cut in; t the longest a facet reaches across the axis within one wedge, and far its longest side.
//
// Foot rule. Two pieces A and B lie on two sides of a plane, or B in it. Each corner of theirs off the plane is at least
// x from it, and no side of theirs is longer along the plane than y. Their corners on the plane, their feet, are at least
// d apart. A point of A that has the share s of its weight off the plane is at least s·x away from it, and at most s·y
// along the plane from A's foot. With B's share u the points are at least max((s+u)·x, d-(s+u)·y) apart, which is never
// less than d·x/(x+y). A piece without a foot is x away at least.
func (in Input) Margin(at []float64, gap, need float64) float64 {
	f := in.Floors(at, gap, need)
	return surely(min(f.Wall, f.WallStrip, f.Strip, f.WallPlate) / 2 * (1 - 0x1p-40)) // the factor covers the products' floats
}

// Between small and large every product and quotient of a floor stays a normal float, so a factor covers its rounding.
const small, large = 0x1p-200, 0x1p200

// surely is a floor that carries relative rounding, or zero where it is too small for that rounding to be relative.
func surely(x float64) float64 {
	if !(x > small) {
		return 0
	}
	return x
}

// Floors are floors under the distance between two pieces that share no corner, by what the pieces belong to. All are
// zero where nothing is proven. The strip and the plate's end face are one flat picture with the ring inside it, so a
// piece of the strip and one of the plate have the lesser of Strip and the plate's own figure, never WallPlate
// (agent-docs/thread-surface-design.md §5, step 11).
type Floors struct {
	Wall      float64 // two of the shell
	WallStrip float64 // the shell and a strip
	Strip     float64 // two of one strip
	WallPlate float64 // the shell and the plate, which the ring parts
	Rim       float64 // a corner of a rim and the rim's other sides
}

// Floors works out the figures Margin takes the least of.
func (in Input) Floors(at []float64, gap, need float64) Floors {
	var none Floors
	lo, hi, slop := math.Inf(1), 0.0, in.round() // slop covers the floats in every difference below
	h, slope := in.Q[0][1]+in.P-in.Q[3][1], 0.0
	for i, q := range in.Q {
		lo, hi = min(lo, q[0]), max(hi, q[0])
		if i < 3 {
			dz := in.Q[i+1][1] - q[1]
			h, slope = min(h, dz), max(slope, math.Abs(in.Q[i+1][0]-q[0])/dz)
		}
	}
	h = min(h, in.L)
	same := in.same()
	thin, wide := 1.0, 0.0 // the steps
	for k := range at {
		w := stepAt(at, k)
		thin, wide = min(thin, w), max(wide, w)
	}
	for e, z := range [2]float64{0, in.L} {
		for _, q := range in.Q {
			t := (z - q[1]) / in.P
			if in.Stopped && t > in.Turns-same {
				continue
			}
			for _, a := range at { // how far past the end's plane this edge next passes each station
				x := frac(a - t)
				if e == 1 {
					x = frac(t - a)
				}
				if x > 2*same && x < 1-2*same {
					h = min(h, in.P*x)
				}
			}
		}
	}
	// A cell between two edges of the groove must not fold: a wedge turns a flank by at most half its height.
	if !(wide <= 1.0/12) || !(slope*in.P*wide < 0.499*lo) || !(in.Q[3][1] < 0) {
		return none
	}
	if in.External {
		lo -= gap
	} else {
		hi += gap
	}
	if !(lo > 0) {
		return none
	}
	if in.Stopped {
		top := in.Q[3][1] + in.P*in.Turns
		h = min(h, (in.L-top)/5, 2*math.Pi*in.R*wide, in.Q[0][1]+in.P*in.Turns)
	}
	h -= slop
	turn := 2 * math.Pi * wide
	open := gap - hi*turn*turn/8 - slop
	eps := 2 * math.Pi * (thin - 0x1p-50)
	if in.Stopped { // the finer rings past the groove halve a step at most below what they ask for
		eps = min(eps, in.Fine) / 2
	}
	c := 0.85 * lo * eps            // cos(15°)·sin(x)/x is above 0.92 for x up to 30°
	if !(min(h, open, c) > small) { // h is no more than the root's width
		return none
	}
	t := hi - lo + hi*turn
	far := t + in.L
	if in.full > far {
		far = t + in.full
	}
	if !(far < large) {
		return none
	}
	// Two pieces in one wedge, seen along a station's ray: a flat picture with a straight side.
	d := h * c * lo / (2 * hi * far)
	// Two pieces in wedges side by side. Their feet are on the station between, h apart, or on a groove's flat end.
	foot := h
	if in.Stopped {
		deep := math.Abs(in.R-in.Q[1][0]) - slop
		root := in.Q[2][1] - in.Q[1][1] - slop // both facets of the flat end stand on a side at least this long
		foot = min(foot, root*deep/(deep+in.P))
	}
	d = min(d, foot*c/(c+far))
	d = min(d, c*h/(h+t))              // over and under a level ring, whose own pieces are c apart
	strip := surely(c*open/t - 2*need) // two pieces of one strip, on the plate's ring
	return Floors{
		Wall:      d,
		WallStrip: strip * h / (h + t), // over the end's plane
		Strip:     strip,
		WallPlate: open - 2*need, // across the axis
		Rim:       c,
	}
}
