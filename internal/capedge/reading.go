package capedge

import (
	"math"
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
// walls (agent-docs/modify-design.md §4.3e). The caller has passed
// ObliqueProfile and pp's height is over 4r. tool is the cutter that was
// built; volume and area are widened by what its rounded placement can move,
// so they enclose both the ideal fillet and the built cut. A reading is
// published only where it has the smaller bound and agrees with out's held
// mesh reading. The held readings stay: later operations start from them.
// A section an earlier blend rewrote or rounded publishes nothing: its recorded
// corners are not proven to be the ones it denotes.
func ReadFillet(out *topo.Body, pp prismrecord.Payload, edge *topo.Edge, radius float64, tool prismrecord.Payload) {
	if pp.BlendKind != "" || pp.Rounded != nil || pp.Carriers != nil || pp.BlendCarriers != nil ||
		pp.InsetBlend || prismrecord.HasInset(pp) {
		return
	}
	vertices, match, level, ok := matchEdge(pp, edge)
	if !ok || match < 0 {
		return
	}
	m, err := slantend.MapOf(pp.Frame, pp.Xform)
	if err != nil || !nearlyRigid(m) {
		return
	}
	volume, area, ok := filletSection(vertices, match, pp.Z0, pp.Z1, radius)
	if !ok {
		return
	}
	placed, err := slantend.MapOf(tool.Frame, tool.Xform)
	if err != nil {
		return
	}
	volumeCharge, areaCharge, ok := cutterCharge(m, placed, vertices, match, level == pp.Z1, level, radius, tool.Z1)
	if !ok {
		return
	}
	var read topo.SolidReading
	if v, ok := m.Volume(volume); ok {
		v.Bound = units.CubicMillimeters(proofbound.AbsSumUpper(v.Bound.Base(), volumeCharge))
		v.Exactness = measurement.ExactnessOf(v.Bound.Base())
		if tighter(out.Volume, v) {
			read.Volume = &v
		}
	}
	if a, ok := m.Area(area); ok {
		a.Bound = units.SquareMillimeters(proofbound.AbsSumUpper(a.Bound.Base(), areaCharge))
		a.Exactness = measurement.ExactnessOf(a.Bound.Base())
		if tighter(out.Area, a) {
			read.Area = &a
		}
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

// nearlyRigid reports that every entry of LᵀL is within 1/1024 of the
// identity's, so a section length or area is its world one to within one part
// in a hundred, which cutterCharge's constants cover.
func nearlyRigid(m slantend.Map) bool {
	limit := big.NewRat(1, 1024)
	for i := range 3 {
		for j := range 3 {
			dot := new(big.Rat)
			for k := range 3 {
				dot.Add(dot, new(big.Rat).Mul(m.L[k][i], m.L[k][j]))
			}
			if i == j {
				dot.Sub(dot, big.NewRat(1, 1))
			}
			if dot.Abs(dot).Cmp(limit) > 0 {
				return false
			}
		}
	}
	return true
}

// cutterCharge bounds how far the volume and area of the cut by the built
// cutter can lie from those of the ideal fillet. placed is the cutter's own
// map, reaching span both ways along its sweep. It answers false where the
// cutter strays by more than r/64.
//
// The built cutter is the image of the ideal one under an affine map that moves
// no point of the box [−r, r]² × [−span, span] by more than d, the largest gap
// at its corners. The constants are derived in agent-docs/modify-design.md
// §4.3e.
func cutterCharge(m, placed slantend.Map, vertices []sectionrecord.Point2, match int, top bool,
	level, radius, span float64) (volume, area float64, ok bool) {
	a, b := vertices[match], vertices[(match+1)%len(vertices)]
	prev := vertices[(match+len(vertices)-1)%len(vertices)]
	exact := func(x float64) *big.Rat { return proofarith.FloatRat(x) }
	au, av, bu, bv := exact(a.U), exact(a.V), exact(b.U), exact(b.V)
	pu, pv := exact(prev.U), exact(prev.V)
	r, z, far := exact(radius), exact(level), exact(span)
	if au == nil || av == nil || bu == nil || bv == nil || pu == nil || pv == nil || r == nil || z == nil || far == nil {
		return 0, 0, false
	}
	eu, ev := new(big.Rat).Sub(bu, au), new(big.Rat).Sub(bv, av)
	length, ok := proofbound.IntervalSqrt(proofbound.PointInterval(
		new(big.Rat).Add(new(big.Rat).Mul(eu, eu), new(big.Rat).Mul(ev, ev))))
	if !ok {
		return 0, 0, false
	}
	one := proofbound.PointInterval(big.NewRat(1, 1))
	inverse, ok := proofbound.IntervalQuo(one, length)
	if !ok {
		return 0, 0, false
	}
	du, dv := proofbound.IntervalScale(inverse, eu), proofbound.IntervalScale(inverse, ev)
	// (nu, nv) is the unit normal of the edge that points out of the section.
	nu, nv := proofbound.IntervalNeg(dv), du
	cross := new(big.Rat).Sub(new(big.Rat).Mul(eu, new(big.Rat).Sub(pv, av)), new(big.Rat).Mul(ev, new(big.Rat).Sub(pu, au)))
	if cross.Sign() > 0 {
		nu, nv = dv, proofbound.IntervalNeg(du)
	}
	up := big.NewRat(1, 1)
	if !top {
		up.Neg(up)
	}
	half := big.NewRat(1, 2)
	origin := [3]proofbound.RatInterval{
		proofbound.PointInterval(new(big.Rat).Mul(new(big.Rat).Add(au, bu), half)),
		proofbound.PointInterval(new(big.Rat).Mul(new(big.Rat).Add(av, bv), half)),
		proofbound.PointInterval(z),
	}
	zero := proofbound.PointInterval(new(big.Rat))
	axes := [3][3]proofbound.RatInterval{{nu, nv, zero}, {zero, zero, proofbound.PointInterval(up)}, {du, dv, zero}}

	// gap is the largest squared distance between the built and ideal corners,
	// with the ideal sweep taken in the sign that fits the built one.
	var gap *big.Rat
	for _, sense := range []int64{1, -1} {
		worst := new(big.Rat)
		for corner := range 8 {
			local := [3]*big.Rat{new(big.Rat).Set(r), new(big.Rat).Set(r), new(big.Rat).Set(far)}
			for i := range local {
				if corner&(1<<i) != 0 {
					local[i].Neg(local[i])
				}
			}
			var point [3]proofbound.RatInterval
			for i := range point {
				point[i] = origin[i]
				for k, axis := range axes {
					x := local[k]
					if k == 2 {
						x = new(big.Rat).Mul(x, big.NewRat(sense, 1))
					}
					point[i] = proofbound.IntervalAdd(point[i], proofbound.IntervalScale(axis[i], x))
				}
			}
			square := proofbound.PointInterval(new(big.Rat))
			for i := range 3 {
				built := new(big.Rat).Set(placed.O[i])
				ideal := proofbound.PointInterval(m.O[i])
				for k := range 3 {
					built.Add(built, new(big.Rat).Mul(placed.L[i][k], local[k]))
					ideal = proofbound.IntervalAdd(ideal, proofbound.IntervalScale(point[k], m.L[i][k]))
				}
				square = proofbound.IntervalAdd(square,
					proofbound.IntervalSquare(proofbound.IntervalSub(proofbound.PointInterval(built), ideal)))
			}
			if square.Hi.Cmp(worst) > 0 {
				worst = square.Hi
			}
		}
		if gap == nil || worst.Cmp(gap) < 0 {
			gap = worst
		}
	}
	d := proofbound.RatSqrtUp(gap)
	if !(d <= radius/64) {
		return 0, 0, false
	}
	// The strip's run along the edge is under the edge's length plus 16r: the
	// gates keep each end wall's cotangent under 4.
	edgeLength := proofbound.RatFloatUp(length.Hi)
	run := proofbound.AbsSumUpper(edgeLength, proofbound.ProductUpper(16, radius))
	rd := proofbound.ProductUpper(radius, d)
	dd := proofbound.ProductUpper(d, d)
	volume = proofbound.ProductUpper(proofbound.AbsSumUpper(proofbound.ProductUpper(4, rd), proofbound.ProductUpper(4, dd)),
		proofbound.AbsSumUpper(run, proofbound.ProductUpper(2, d)))
	root := proofbound.ProductUpper(math.Sqrt(rd), 1+0x1p-50)
	area = proofbound.AbsSumUpper(
		proofbound.ProductUpper(run, proofbound.AbsSumUpper(proofbound.ProductUpper(16, root), proofbound.ProductUpper(32, d))),
		proofbound.ProductUpper(256, proofbound.AbsSumUpper(rd, dd)))
	return volume, area, !proofbound.IsNonFinite(volume) && !proofbound.IsNonFinite(area)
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
