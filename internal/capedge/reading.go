package capedge

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/slantend"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// ReadFillet states out's published volume, area and box from closed forms of
// the solid ObliqueCapEdgeFillet denotes: the exact prism pp less the sliver
// outside a radius-r quarter cylinder along edge, ended by the two neighbouring
// walls (agent-docs/modify-design.md §4.3d). The caller has passed
// ObliqueProfile and pp's height is over 4r. A closed form is published only
// where it has the smaller bound and agrees with out's held mesh reading. The
// held readings stay: later operations start from them.
func ReadFillet(out *topo.Body, pp prismrecord.Payload, edge *topo.Edge, radius float64) {
	vertices, match, level, ok := matchEdge(pp, edge)
	if !ok || match < 0 {
		return
	}
	m, err := slantend.MapOf(pp.Frame, pp.Xform)
	if err != nil {
		return
	}
	volume, area, ok := filletSection(vertices, match, pp.Z0, pp.Z1, radius)
	if !ok {
		return
	}
	var read topo.SolidReading
	if v, ok := m.Volume(volume); ok && tighter(out.Volume, v) {
		read.Volume = &v
	}
	if a, ok := m.Area(area); ok && tighter(out.Area, a) {
		read.Area = &a
	}
	if box, ok := filletBox(m, vertices, match, pp.Z0, pp.Z1, level); ok && tighterBox(out.Bounds, box) {
		read.Bounds = &box
	}
	out.SolidRead = &read
}

// filletSection encloses the section-coordinate volume and area of the
// filleted prism.
//
// Let u be the distance into the section from the selected edge, of length l.
// The section's width along the edge at u is l − k·u, with k = ka + kb the
// cotangents of the two neighbouring walls. The sliver's cross-section has
// area r²(1−π/4) and first moment r³(5/6−π/4) in u.
func filletSection(vertices []sectionrecord.Point2, match int, z0, z1, radius float64) (volume, area proofbound.RatInterval, ok bool) {
	n := len(vertices)
	points := make([][2]*big.Rat, n)
	for i, v := range vertices {
		points[i] = [2]*big.Rat{proofarith.FloatRat(v.U), proofarith.FloatRat(v.V)}
		if points[i][0] == nil || points[i][1] == nil {
			return volume, area, false
		}
	}
	r, lo, hi := proofarith.FloatRat(radius), proofarith.FloatRat(z0), proofarith.FloatRat(z1)
	if r == nil || lo == nil || hi == nil {
		return volume, area, false
	}
	height := new(big.Rat).Sub(hi, lo)

	double := new(big.Rat)
	perimeter := proofbound.PointInterval(new(big.Rat))
	for i, p := range points {
		q := points[(i+1)%n]
		double.Add(double, new(big.Rat).Sub(new(big.Rat).Mul(p[0], q[1]), new(big.Rat).Mul(q[0], p[1])))
		side, ok := slantend.LineLength(p, q)
		if !ok {
			return volume, area, false
		}
		perimeter = proofbound.IntervalAdd(perimeter, side)
	}
	double.Abs(double)
	section := new(big.Rat).Mul(double, big.NewRat(1, 2))

	a, b := points[match], points[(match+1)%n]
	length, ok := slantend.LineLength(a, b)
	if !ok {
		return volume, area, false
	}
	// cot is the run of the neighbouring wall along the edge per unit of u.
	cot := func(at, along, to [2]*big.Rat) (*big.Rat, bool) {
		eu, ev := new(big.Rat).Sub(along[0], at[0]), new(big.Rat).Sub(along[1], at[1])
		du, dv := new(big.Rat).Sub(to[0], at[0]), new(big.Rat).Sub(to[1], at[1])
		dot := new(big.Rat).Add(new(big.Rat).Mul(eu, du), new(big.Rat).Mul(ev, dv))
		cross := new(big.Rat).Sub(new(big.Rat).Mul(eu, dv), new(big.Rat).Mul(ev, du))
		if cross.Sign() == 0 {
			return nil, false
		}
		return dot.Quo(dot, cross.Abs(cross)), true
	}
	ka, okA := cot(a, b, points[(match+n-1)%n])
	kb, okB := cot(b, a, points[(match+2)%n])
	if !okA || !okB {
		return volume, area, false
	}
	k := new(big.Rat).Add(ka, kb)
	r2 := new(big.Rat).Mul(r, r)
	r3Power := new(big.Rat).Mul(r2, r)

	pi := proofbound.Interval(proofbound.PiLower, proofbound.PiUpper)
	point := proofbound.PointInterval
	add, sub, scale := proofbound.IntervalAdd, proofbound.IntervalSub, proofbound.IntervalScale
	quarter := scale(pi, big.NewRat(1, 4))
	// cross is the sliver's cross-section area, moment its first moment.
	cross := scale(sub(point(big.NewRat(1, 1)), quarter), r2)
	moment := scale(sub(point(big.NewRat(5, 6)), quarter), r3Power)

	prism := new(big.Rat).Mul(section, height)
	volume = add(sub(point(prism), proofbound.IntervalMul(length, cross)), scale(moment, k))

	stretch := point(new(big.Rat))
	for _, slope := range []*big.Rat{ka, kb} {
		root, ok := proofbound.IntervalSqrt(point(new(big.Rat).Add(big.NewRat(1, 1), new(big.Rat).Mul(slope, slope))))
		if !ok {
			return volume, area, false
		}
		stretch = add(stretch, root)
	}
	area = add(point(double), scale(perimeter, height))
	// The cap and the wall under the edge each lose a strip of width r.
	area = sub(area, sub(scale(length, new(big.Rat).Mul(r, big.NewRat(2, 1))), point(new(big.Rat).Mul(k, new(big.Rat).Mul(r2, big.NewRat(1, 2))))))
	// The cylinder strip, then the two neighbouring walls' lost corners.
	strip := sub(scale(proofbound.IntervalMul(length, pi), new(big.Rat).Mul(r, big.NewRat(1, 2))),
		scale(sub(scale(pi, big.NewRat(1, 2)), point(big.NewRat(1, 1))), new(big.Rat).Mul(k, r2)))
	area = sub(add(area, strip), proofbound.IntervalMul(stretch, cross))
	return volume, area, true
}

// filletBox is the filleted prism's world box. It answers only where each of
// the six extremes of the prism is met by a corner the fillet keeps, so the
// filleted solid, which lies inside the prism, has the prism's box.
func filletBox(m slantend.Map, vertices []sectionrecord.Point2, match int, z0, z1, level float64) (measurement.Box, bool) {
	var all, kept [3][2]*big.Rat
	widen := func(ends *[3][2]*big.Rat, axis int, x *big.Rat) {
		if ends[axis][0] == nil || x.Cmp(ends[axis][0]) < 0 {
			ends[axis][0] = x
		}
		if ends[axis][1] == nil || x.Cmp(ends[axis][1]) > 0 {
			ends[axis][1] = x
		}
	}
	for i, v := range vertices {
		for _, z := range []float64{z0, z1} {
			local := [3]*big.Rat{proofarith.FloatRat(v.U), proofarith.FloatRat(v.V), proofarith.FloatRat(z)}
			if local[0] == nil || local[1] == nil || local[2] == nil {
				return measurement.Box{}, false
			}
			removed := z == level && (i == match || i == (match+1)%len(vertices))
			for axis := range all {
				x := new(big.Rat).Set(m.O[axis])
				for c := range local {
					x.Add(x, new(big.Rat).Mul(m.L[axis][c], local[c]))
				}
				widen(&all, axis, x)
				if !removed {
					widen(&kept, axis, x)
				}
			}
		}
	}
	var lo, hi, off [3]float64
	for axis := range all {
		if all[axis][0].Cmp(kept[axis][0]) != 0 || all[axis][1].Cmp(kept[axis][1]) != 0 {
			return measurement.Box{}, false
		}
		low, lowBound, okLow := slantend.Middle(proofbound.PointInterval(all[axis][0]))
		high, highBound, okHigh := slantend.Middle(proofbound.PointInterval(all[axis][1]))
		if !okLow || !okHigh {
			return measurement.Box{}, false
		}
		lo[axis], hi[axis], off[axis] = low, high, max(lowBound, highBound)
	}
	bound := proofbound.BoxRadius(off)
	return measurement.Box{Min: r3.NewVec(lo[0], lo[1], lo[2]), Max: r3.NewVec(hi[0], hi[1], hi[2]),
		Exactness: measurement.ExactnessOf(bound), Bound: units.Millimeters(bound)}, true
}

// tighter reports that exact has a smaller bound than held and that the two
// enclosures meet.
func tighter(held, exact measurement.Measurement) bool {
	gap := exact.Value.Base() - held.Value.Base()
	reach := proofbound.AbsSumUpper(held.Bound.Base(), exact.Bound.Base())
	return exact.Bound.Base() < held.Bound.Base() && gap <= reach && -gap <= reach
}

// tighterBox is tighter for the body's box, whose bound is the radius of a
// corner's error.
func tighterBox(held, exact measurement.Box) bool {
	reach := proofbound.AbsSumUpper(held.Bound.Base(), exact.Bound.Base())
	return exact.Bound.Base() < held.Bound.Base() &&
		exact.Min.Sub(held.Min).Len() <= reach && exact.Max.Sub(held.Max).Len() <= reach
}
