package boxball

import (
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

func (p Payload) width(i int) proofbound.BoundedScalar {
	return proofbound.BoundedSub(exact(p.hi[i]), exact(p.lo[i]))
}

func (p Payload) diskArea() proofbound.BoundedScalar {
	r := exact(p.radius)
	return proofbound.BoundedMul(piScalar(), proofbound.BoundedMul(r, r))
}

func (p Payload) planeArea(i int, cut bool) proofbound.BoundedScalar {
	area := proofbound.BoundedMul(p.width((i+1)%3), p.width((i+2)%3))
	if cut {
		area = proofbound.BoundedSub(area, proofbound.BoundedMul(p.diskArea(), exact(1/float64(int(1)<<(p.supports-1)))))
	}
	return area
}

func (p Payload) sphereArea() proofbound.BoundedScalar {
	share := 4 / float64(int(1)<<p.supports) // of a disk's area, the part of the sphere inside the box
	if !p.covered() {
		share = 4 - share
	}
	return proofbound.BoundedMul(p.diskArea(), exact(share))
}

func measureArea(b *topo.Body, faces []*topo.Face) {
	area := exact(0)
	for _, f := range faces {
		area = proofbound.BoundedAdd(area, proofbound.MeasuredScalar(f.Area, f.AreaBound))
	}
	b.Area = measurement.Measurement{Value: units.SquareMillimeters(area.Value),
		Bound: units.SquareMillimeters(area.Bound), Exactness: measurement.ExactnessOf(area.Bound)}
}

// overlapMoment is the first moment of the ball inside the box about the ball's centre, inward along each cut axis:
// πr⁴/4 divided by two for each other cut support.
func (p Payload) overlapMoment() proofbound.BoundedScalar {
	r := exact(p.radius)
	return proofbound.BoundedMul(proofbound.BoundedMul(p.diskArea(), proofbound.BoundedMul(r, r)),
		exact(1/float64(int(2)<<p.supports)))
}

// measureOverlap reads the ball inside the box. It reaches from the centre to the ball's extreme along a cut axis,
// and across the whole ball along an edge.
func (p Payload) measureOverlap(b *topo.Body, faces []*topo.Face) {
	add, mul, div := proofbound.BoundedAdd, proofbound.BoundedMul, proofbound.BoundedDiv
	measureArea(b, faces)
	volume := div(mul(p.sphereArea(), exact(p.radius)), exact(3))
	b.Volume = measurement.CubicMillimeters(volume.Value, volume.Bound)
	shift := div(p.overlapMoment(), volume)
	var center, lo, hi [3]float64
	bound := 0.0
	for i := range 3 {
		at := add(exact(p.center[i]), mul(shift, exact(float64(p.inward[i]))))
		center[i], bound = at.Value, proofbound.AbsSumUpper(bound, at.Bound)
		lo[i], hi[i] = p.ballLo[i], p.ballHi[i]
		if p.inward[i] > 0 {
			lo[i] = p.center[i]
		}
		if p.inward[i] < 0 {
			hi[i] = p.center[i]
		}
	}
	p.hull(b, center, bound, lo, hi)
}

// measureCut reads the ball less one octant. Its bounding box is the ball's: each of the ball's six axis points lies on
// the solid.
func (p Payload) measureCut(b *topo.Body, faces []*topo.Face) {
	sub, mul, div := proofbound.BoundedSub, proofbound.BoundedMul, proofbound.BoundedDiv
	measureArea(b, faces)
	r := exact(p.radius)
	volume := div(mul(p.sphereArea(), r), exact(3))
	b.Volume = measurement.CubicMillimeters(volume.Value, volume.Bound)
	// The octant's first moment about the centre is πr⁴/16 along each axis, and the full ball's is zero.
	moment := mul(mul(p.diskArea(), mul(r, r)), exact(1.0/16))
	var center [3]float64
	bound := 0.0
	for i := range 3 {
		at := sub(exact(p.center[i]), div(mul(moment, exact(float64(p.inward[i]))), volume))
		center[i], bound = at.Value, proofbound.AbsSumUpper(bound, at.Bound)
	}
	p.hull(b, center, bound, p.ballLo, p.ballHi)
}

func (p Payload) hull(b *topo.Body, center [3]float64, bound float64, lo, hi [3]float64) {
	b.Centroid = measurement.VecMeasurement{Value: xyz(center), Bound: units.Millimeters(bound), Exactness: measurement.ExactnessOf(bound)}
	b.Bounds = measurement.Box{Min: xyz(lo), Max: xyz(hi), Bound: units.Millimeters(0), Exactness: measurement.ExactnessOf(0)}
}

func (p Payload) measure(b *topo.Body, faces []*topo.Face) {
	add, sub, mul, div := proofbound.BoundedAdd, proofbound.BoundedSub, proofbound.BoundedMul, proofbound.BoundedDiv
	measureArea(b, faces)
	box := mul(mul(p.width(0), p.width(1)), p.width(2))
	// The ball's part outside the box, or inside it, has the same spherical fraction as its area.
	part := div(mul(p.sphereArea(), exact(p.radius)), exact(3))
	volume := add(box, part)
	if p.kind == notched {
		volume = sub(box, part)
	}
	b.Volume = measurement.CubicMillimeters(volume.Value, volume.Bound)
	// The full ball has zero moment about its centre, so both the join and the notch lose the overlap's moment.
	moment := p.overlapMoment()
	var center, lo, hi [3]float64
	bound := 0.0
	for i := range 3 {
		c := exact(p.center[i])
		mid := add(exact(p.lo[i]), mul(p.width(i), exact(0.5)))
		local := sub(mul(box, sub(mid, c)), mul(moment, exact(float64(p.inward[i]))))
		at := add(c, div(local, volume))
		center[i], bound = at.Value, proofbound.AbsSumUpper(bound, at.Bound)
		lo[i], hi[i] = p.lo[i], p.hi[i]
		if p.kind == joined {
			lo[i], hi[i] = min(lo[i], p.ballLo[i]), max(hi[i], p.ballHi[i])
		}
	}
	p.hull(b, center, bound, lo, hi)
}
