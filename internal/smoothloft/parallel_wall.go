package smoothloft

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// parallelWall is a loft wall whose edge keeps one direction. Lengths are measured across that direction (offset) and along it
// (ends). The fields bound absolute derivatives by the parameter over [0, 1] (agent-docs/loft-sections-design.md §4.1).
type parallelWall struct {
	width            *big.Rat    // largest edge length
	offset1, offset2 *big.Rat    // first and second derivative of the offset
	ends1, ends2     [2]*big.Rat // the same of both ends
}

// areaGap bounds the area difference between any part of the wall and the flat strips of n equal bands under it. low and
// high bound the height the wall would have if every band rose like the lowest or the highest one. It reports false where a
// band turns too far for the proof.
func (w parallelWall) areaGap(low, high *big.Rat, n int) (*big.Rat, bool) {
	step := div(rint(1), rint(int64(n)))
	eta := div(mul(w.offset2, step), mul(rint(2), low))
	if eta.Cmp(big.NewRat(1, 2)) > 0 {
		return nil, false
	}
	step2 := mul(step, step)
	longer := div(mul(mul(w.width, mul(w.offset2, w.offset2)), step2), mul(mul(rint(24), low), sub(rint(1), eta)))
	ends := new(big.Rat)
	for i := range w.ends1 {
		ends.Add(ends, add(w.ends2[i], div(mul(w.ends1[i], w.offset2), mul(rint(2), low))))
	}
	slivers := mul(div(step2, rint(8)), mul(add(high, w.offset1), ends))
	return add(longer, slivers), true
}

// slopes bounds the first and second derivative of start + b*t + a*t².
func slopes(b, a *big.Rat) (first, second *big.Rat) {
	twice := mul(rint(2), a)
	return maxRat(abs(b), abs(add(b, twice))), abs(twice)
}

// lengthBelow is a positive rational below the length of p, or nil.
func (p pair) lengthBelow() *big.Rat {
	square := p.dot(p)
	f, _ := square.Float64()
	f = math.Sqrt(f) * (1 - 0x1p-40)
	if !(f > 0) || math.IsInf(f, 0) {
		return nil
	}
	if r := rf(f); mul(r, r).Cmp(square) <= 0 {
		return r
	}
	return nil
}

// flatWallGap bounds the area difference between the wall of the corner paths p and q and the ruled strips between its n+1
// rings. The wall is compared with one whose edge keeps the direction it has at t = 0; what the edge turns away from it is
// charged once for the wall and once for the strips. It reports false where that proof does not apply.
func flatWallGap(p, q cornerPath, low, high *big.Rat, n int) (*big.Rat, bool) {
	along := q.start.sub(p.start)
	length := along.lengthBelow()
	if length == nil {
		return nil, false
	}
	square := along.dot(along)
	edge := q.sub(p)
	// The edge is grow*along + turn, and turn stays across along.
	part := func(v pair) (*big.Rat, pair) {
		k := div(v.dot(along), square)
		return k, v.sub(along.scale(k))
	}
	growB, turnB := part(edge.b)
	growA, turnA := part(edge.a)
	turn := cornerPath{start: pair{new(big.Rat), new(big.Rat)}, b: turnB, a: turnA}
	kept := cornerPath{start: along, b: along.scale(growB), a: along.scale(growA)}

	var w parallelWall
	w.width = new(big.Rat)
	for _, c := range kept.controls() {
		w.width = maxRat(w.width, div(abs(c.dot(along)), length))
	}
	w.offset1, w.offset2 = slopes(div(along.cross(p.b), length), div(along.cross(p.a), length))
	for i, end := range [...]cornerPath{p, {start: q.start, b: p.b.add(kept.b), a: p.a.add(kept.a)}} {
		w.ends1[i], w.ends2[i] = slopes(div(along.dot(end.b), length), div(along.dot(end.a), length))
	}
	gap, ok := w.areaGap(low, high, n)
	if !ok {
		return nil, false
	}
	away := new(big.Rat)
	for _, c := range turn.controls() {
		away = maxRat(away, c.long())
	}
	if away.Sign() == 0 {
		return gap, true
	}
	turning := maxRat(turnB.long(), turnB.add(turnA.scale(rint(2))).long())
	speed := new(big.Rat)
	for _, c := range [...]cornerPath{p, q} {
		speed = maxRat(speed, maxRat(c.b.long(), c.b.add(c.a.scale(rint(2))).long()))
	}
	once := add(mul(away, add(high, speed)), mul(add(w.width, away), turning))
	return add(gap, mul(rint(2), once)), true
}

// wallBounds are the proven gaps between a loft and its held mesh at one band count.
type wallBounds struct{ mesh, volume, area *big.Rat }

const (
	maxBands = 128
	// verifyShare is the part of a reading that its bound may take at the default tolerance of Verify.
	verifyShare = 1e-3
)

// loftSize estimates the readings that Verify holds the bounds of a loft against. It only steers chooseBands and proves nothing.
type loftSize struct{ volume, area, across, diameter float64 }

// admits reports whether bounds take at most share of each reading. The box of a body states its mesh bound on three axes, and
// its centroid states the volume bound's share of the volume, times the diameter bound.
func (s loftSize) admits(b wallBounds, share float64) bool {
	mesh, _ := b.mesh.Float64()
	volume, _ := b.volume.Float64()
	area, _ := b.area.Float64()
	return volume*max(1, s.diameter/s.across) <= share*s.volume && area <= share*s.area && math.Sqrt(3)*mesh <= share*s.across
}

// near reports whether the mesh lies within 0.05 mm of the loft. Where it does not, the volume and the area bound prove
// nothing (cornerPathGaps).
func (b wallBounds) near() bool { return b.mesh.Cmp(big.NewRat(1, 20)) <= 0 }

// chooseBands returns the first of coarsest, 2*coarsest, ... whose mesh lies within 0.05 mm of the loft. If that is
// coarsest, but its bounds are too wide for Verify and twice the count brings them under the limit, with its mesh within
// 0.05 mm too, it returns twice the count. It reports false where no count meets the mesh bound.
func chooseBands(coarsest int, size loftSize, at func(bands int) (wallBounds, error)) (int, wallBounds, bool, error) {
	for bands := coarsest; bands <= maxBands; bands *= 2 {
		b, err := at(bands)
		if err != nil {
			return 0, wallBounds{}, false, err
		}
		if !b.near() {
			continue
		}
		if bands > coarsest || size.admits(b, verifyShare) {
			return bands, b, true, nil
		}
		finer, err := at(2 * bands)
		if err != nil {
			return 0, wallBounds{}, false, err
		}
		if finer.near() && size.admits(finer, 0.99*verifyShare) { // the rest is for the rounding of the readings
			return 2 * bands, finer, true, nil
		}
		return bands, b, true, nil
	}
	return 0, wallBounds{}, false, nil
}

// sizeOf estimates the size of a loft from the corners of its sections.
func sizeOf(height float64, section func(t float64) [][2]float64) loftSize {
	const panels = 16
	var size loftSize
	widest := 0.0
	type corner struct{ x, y, z float64 }
	var held []corner
	var before [][2]float64
	for i := range panels + 1 {
		t := float64(i) / panels
		ring := section(t)
		area := 0.0
		for j, p := range ring {
			q := ring[(j+1)%len(ring)]
			area += (p[0]*q[1] - p[1]*q[0]) / 2
			widest = max(widest, math.Hypot(p[0], p[1]))
			if i > 0 { // the wall strip between two sections, from its middle edge and its middle step
				p0, q0 := before[j], before[(j+1)%len(ring)]
				ex, ey := (q[0]-p[0]+q0[0]-p0[0])/2, (q[1]-p[1]+q0[1]-p0[1])/2
				dx, dy := (p[0]-p0[0]+q[0]-q0[0])/2, (p[1]-p0[1]+q[1]-q0[1])/2
				size.area += math.Hypot(height/panels*math.Hypot(ex, ey), ex*dy-ey*dx)
			}
			if i%(panels/2) == 0 {
				held = append(held, corner{p[0], p[1], t * height})
			}
		}
		weight := 2.0 + 2*float64(i%2) // Simpson's rule
		if i == 0 || i == panels {
			weight = 1
			size.area += area
		}
		size.volume += weight * height / (3 * panels) * area
		before = append(before[:0], ring...)
	}
	for i, p := range held {
		for _, q := range held[:i] {
			dx, dy, dz := p.x-q.x, p.y-q.y, p.z-q.z
			size.across = max(size.across, dx*dx+dy*dy+dz*dz)
		}
	}
	size.across = math.Sqrt(size.across)
	size.diameter = math.Hypot(2*widest, height)
	return size
}

// diameterBound bounds the distance between any two points of a loft of this height whose sections lie within a circle about
// the common axis. square is the square of that circle's radius.
func diameterBound(square, height *big.Rat) *big.Rat {
	d2 := add(mul(rint(4), square), mul(height, height))
	if d := proofbound.RatSqrtUp(d2); !math.IsInf(d, 0) && !math.IsNaN(d) {
		return rf(d)
	}
	return add(d2, rint(1)) // above the root of any number
}

// farthest is the square of a radius about the common axis that holds all paths.
func farthest(paths []cornerPath) *big.Rat {
	square := new(big.Rat)
	for _, p := range paths {
		for _, c := range p.controls() {
			square = maxRat(square, c.dot(c))
		}
	}
	return square
}

// rectangleWall holds the bounds of half a width or depth over one parameter range.
type rectangleWall struct{ maximum, slope, curvature *big.Rat }

// rectangleWallGap bounds the area difference between the four walls of a rectangle loft and their flat strips.
func rectangleWallGap(w, h rectangleWall, low, high *big.Rat, n int) (*big.Rat, bool) {
	sum := new(big.Rat)
	for _, pick := range [...][2]rectangleWall{{w, h}, {h, w}} {
		across, along := pick[0], pick[1]
		gap, ok := parallelWall{width: mul(rint(2), along.maximum), offset1: across.slope, offset2: across.curvature,
			ends1: [2]*big.Rat{along.slope, along.slope}, ends2: [2]*big.Rat{along.curvature, along.curvature}}.areaGap(low, high, n)
		if !ok {
			return nil, false
		}
		sum.Add(sum, mul(rint(2), gap))
	}
	return sum, true
}

// rectangleSize is sizeOf a rectangle loft over one parameter range.
func rectangleSize(w, h rectangularStationDimension, height *big.Rat) loftSize {
	z, _ := height.Float64()
	return sizeOf(z, func(t float64) [][2]float64 {
		x, _ := w.at(rf(t)).Float64()
		y, _ := h.at(rf(t)).Float64()
		return [][2]float64{{-x, -y}, {x, -y}, {x, y}, {-x, y}}
	})
}
