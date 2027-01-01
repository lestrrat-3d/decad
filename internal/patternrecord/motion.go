package patternrecord

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

type Point2 = sectionrecord.Point2

// Spec holds a validated pattern's inputs for its plane-local record motion.
type Spec struct {
	Count        int
	Circular     bool
	Dir          r3.Vec
	StepMM       float64
	StepRat      *big.Rat
	Center, Axis r3.Vec
}

// Perpendicular decides the exact dot product of the held direction and normal.
func Perpendicular(dir, normal r3.Vec) bool {
	return ratVecDot(ratVecOf(dir), ratVecOf(normal)).Sign() == 0
}

// TurnsExactly reports that a circular pattern's in-plane turn of the held
// section is, after placement, exactly the world turn about Axis. It decides
// four facts with exact arithmetic on the placed axes U and V, the placed sweep
// N and the vector C from the placed origin to Center:
//
//   - Axis is parallel to N, in either sense and at any length, so the turn
//     fixes the sweep.
//   - U and V are perpendicular to N, so the turn keeps the section plane.
//   - U and V are perpendicular to each other and equally long, so the local
//     turn and the world turn are the same map at any common length.
//   - C is parallel to Axis, or U and V have length 1, so the local centre
//     CircularMotion reads as (C·U, C·V) lies on the axis.
//
// A frame is orthonormal only to rounding, so none of these follows from the
// others. The held coordinates' rounding stays CircularMotion's charge.
func (rp Spec) TurnsExactly(frame r3.Frame, xform r3.Transform) bool {
	axis := proofarith.DyVec(rp.Axis)
	if !rp.Circular || !proofarith.DvIsZero(proofarith.DvCross(axis, placedDir(frame.N(), xform))) {
		return false
	}
	u, v := placedDir(frame.U(), xform), placedDir(frame.V(), xform)
	if !proofarith.DvDot(u, axis).IsZero() || !proofarith.DvDot(v, axis).IsZero() || !proofarith.DvDot(u, v).IsZero() {
		return false
	}
	square := proofarith.DvDot(u, u)
	if proofarith.DyCmp(square, proofarith.DvDot(v, v)) != 0 {
		return false
	}
	rel := proofarith.DvSub(proofarith.DyVec(rp.Center), proofarith.DvTransform(xform, proofarith.DyVec(frame.Origin())))
	return proofarith.DyCmp(square, proofarith.DyInt(1)) == 0 || proofarith.DvIsZero(proofarith.DvCross(rel, axis))
}

// Miss bounds how far instance i's in-plane motion of the held regions, lifted
// to |height| along the sweep, lies from the pattern's world motion of the same
// points. The in-plane motion reads the placed axes U and V as an orthonormal
// basis of the section plane, which a held frame is only to rounding. It is zero
// for a basis that is exactly so.
//
// The miss splits along U, V and the placed sweep N: section bounds the part in
// the section plane as a plane-local displacement, and level how far it moves a
// recorded level. A shift moves levels by its exact component, so one that stays
// in the plane leaves them exact, whatever the plane does to it. With
// w = U×V / (N·(U×V)), which reads that component, a turn moves a level by at
// most 2·|w⊥|·(|x| + |N⊥|·height + |e⊥|), x being a section point from the local
// centre, so an axis exactly normal to U and V leaves levels exact too.
//
// A linear motion misses by the part of the world offset that U and V do not
// reproduce. A turn about a unit axis a, with centre C and placed origin O,
// misses by at most 2·|e⊥| + 2·ε·reach + 2·|N⊥|·height: e is what C − O leaves
// outside U and V, N⊥ and e⊥ are the parts off the axis, reach bounds the
// section's distance from the local centre, and ε = α + γ + α² bounds the
// distance from (U, V) to an isometry onto the plane normal to a, with α the
// axes' component along a and γ their Gram matrix's distance from the identity.
func (rp Spec) Miss(frame r3.Frame, xform r3.Transform, i int, regions []Region, height float64) (float64, float64) {
	if rp.TurnsExactly(frame, xform) {
		return 0, 0
	}
	u, v, o := placedAxes(frame, xform)
	n := placedSweep(frame, xform)
	w := ratVecCross(u, v)
	det := ratVecDot(n, w)
	if det.Sign() == 0 {
		return math.Inf(1), math.Inf(1)
	}
	for k := range w {
		w[k] = new(big.Rat).Quo(w[k], det)
	}
	sub := func(a, b *big.Rat) *big.Rat { return new(big.Rat).Sub(a, b) }
	// outside is what x leaves after its parts along U and V.
	outside := func(x ratVec) ratVec {
		cu, cv := ratVecDot(x, u), ratVecDot(x, v)
		var out ratVec
		for k := range out {
			out[k] = sub(x[k], proofbound.RatAdd(proofbound.RatMul(cu, u[k]), proofbound.RatMul(cv, v[k])))
		}
		return out
	}
	one := big.NewRat(1, 1)
	abs := func(x *big.Rat) *big.Rat { return new(big.Rat).Abs(x) }
	uv := abs(ratVecDot(u, v))
	gamma := proofbound.RatAdd(abs(sub(ratVecDot(u, u), one)), abs(sub(ratVecDot(v, v), one)), uv, uv)
	if gamma.Cmp(big.NewRat(1, 2)) > 0 {
		return math.Inf(1), math.Inf(1)
	}
	// stretch bounds how far U and V lengthen or shorten a plane-local vector.
	stretch := proofbound.RatFloatUp(proofbound.RatAdd(one, gamma))
	if !rp.Circular {
		dir := ratVecOf(rp.Dir)
		left := outside(dir)
		if ratVecDot(left, left).Sign() == 0 {
			return 0, 0
		}
		axial := ratVecDot(w, dir)
		for k := range left {
			left[k] = sub(left[k], new(big.Rat).Mul(axial, n[k]))
		}
		lo := proofbound.RatSqrtDown(ratVecDot(dir, dir))
		if lo <= 0 {
			return math.Inf(1), math.Inf(1)
		}
		step := proofbound.RatFloatUp(new(big.Rat).Abs(new(big.Rat).Mul(big.NewRat(int64(i), 1), rp.StepRat)))
		scale := proofbound.DivUpper(step, lo)
		section, level := 0.0, 0.0
		if ll := ratVecDot(left, left); ll.Sign() != 0 {
			section = proofbound.ProductUpper(proofbound.ProductUpper(scale, proofbound.RatSqrtUp(ll)), stretch)
		}
		if axial.Sign() != 0 {
			level = proofbound.ProductUpper(scale, proofbound.RatFloatUp(abs(axial)))
		}
		return section, level
	}
	axis := ratVecOf(rp.Axis)
	aa := ratVecDot(axis, axis)
	// offAxis bounds the length of x's part normal to the axis.
	offAxis := func(x ratVec) float64 {
		along := ratVecDot(x, axis)
		sq := sub(ratVecDot(x, x), new(big.Rat).Quo(new(big.Rat).Mul(along, along), aa))
		if sq.Sign() == 0 {
			return 0
		}
		return proofbound.RatSqrtUp(sq)
	}
	c := ratVecOf(rp.Center)
	rel := ratVec{sub(c[0], o[0]), sub(c[1], o[1]), sub(c[2], o[2])}
	cu, cv := ratVecDot(rel, u), ratVecDot(rel, v)
	ua, va := ratVecDot(u, axis), ratVecDot(v, axis)
	alphaSq := new(big.Rat).Quo(proofbound.RatAdd(proofbound.RatMul(ua, ua), proofbound.RatMul(va, va)), aa)
	alpha := 0.0
	if alphaSq.Sign() != 0 {
		alpha = proofbound.RatSqrtUp(alphaSq)
	}
	eps := proofbound.AbsSumUpper(alpha, proofbound.RatFloatUp(proofbound.RatAdd(gamma, alphaSq)))
	reach := 0.0
	point := func(p Point2, radius float64) {
		d := proofbound.AbsSumUpper(proofbound.RatFloatUp(abs(sub(proofarith.FloatRat(p.U), cu))),
			proofbound.RatFloatUp(abs(sub(proofarith.FloatRat(p.V), cv))), radius)
		reach = math.Max(reach, d)
	}
	for _, region := range regions {
		for _, loop := range append([]LoopRecord{region.Outer}, region.Holes...) {
			for _, seg := range loop.Segments {
				switch s := seg.(type) {
				case LineSeg:
					point(s.Start, 0)
					point(s.End, 0)
				case ArcSeg:
					// Twice the radius covers the arc from its centre.
					r := proofbound.AbsSumUpper(s.Start.U-s.Center.U, s.Start.V-s.Center.V)
					point(s.Center, proofbound.ProductUpper(2, r))
				case CircleSeg:
					point(s.Center, proofbound.ProductUpper(2, math.Abs(s.Radius.Mag())))
				default:
					return math.Inf(1), math.Inf(1)
				}
			}
		}
	}
	offCentre, lift := offAxis(outside(rel)), proofbound.ProductUpper(offAxis(n), height)
	section, level := proofbound.AbsSumUpper(proofbound.ProductUpper(2, offCentre),
		proofbound.ProductUpper(proofbound.ProductUpper(2, eps), reach), proofbound.ProductUpper(2, lift)), 0.0
	if tilt := offAxis(w); tilt != 0 {
		level = proofbound.ProductUpper(proofbound.ProductUpper(2, tilt),
			proofbound.AbsSumUpper(proofbound.ProductUpper(reach, stretch), lift, offCentre))
		// The part in the plane is the whole miss less level along N.
		section = proofbound.AbsSumUpper(section, proofbound.ProductUpper(level, proofbound.RatSqrtUp(ratVecDot(n, n))))
	}
	return proofbound.ProductUpper(section, stretch), level
}

// placedDir is the exact image of a held direction under the placement's
// linear part.
func placedDir(dir r3.Vec, xform r3.Transform) proofarith.DyV3 {
	return proofarith.DvSub(proofarith.DvTransform(xform, proofarith.DyVec(dir)),
		proofarith.DyVec(xform.Translation()))
}

// ratVec is an exact rational 3-vector.
type ratVec [3]*big.Rat

func ratVecOf(v r3.Vec) ratVec {
	return ratVec{proofarith.FloatRat(v.X), proofarith.FloatRat(v.Y), proofarith.FloatRat(v.Z)}
}

func ratVecDot(a, b ratVec) *big.Rat {
	return proofbound.RatAdd(proofbound.RatMul(a[0], b[0]), proofbound.RatMul(a[1], b[1]), proofbound.RatMul(a[2], b[2]))
}

// placedSweep is the receiver's frame normal as placed in world space, exact as
// placedAxes is.
func placedSweep(frame r3.Frame, xform r3.Transform) ratVec {
	d := placedDir(frame.N(), xform)
	return ratVec{d[0].Rat(), d[1].Rat(), d[2].Rat()}
}

// placedAxes are the receiver's frame axes and origin as placed in world
// space, exact rationals of the held floats: B·U, B·V and B·O + t, with B the
// placement's basis and t its translation.
func placedAxes(frame r3.Frame, xform r3.Transform) (u, v, o ratVec) {
	basis := xform.Basis()
	ex, ey, ez := ratVecOf(basis.EX), ratVecOf(basis.EY), ratVecOf(basis.EZ)
	apply := func(w r3.Vec) ratVec {
		r := ratVecOf(w)
		var out ratVec
		for k := range out {
			out[k] = proofbound.RatAdd(proofbound.RatMul(ex[k], r[0]), proofbound.RatMul(ey[k], r[1]), proofbound.RatMul(ez[k], r[2]))
		}
		return out
	}
	u, v = apply(frame.U()), apply(frame.V())
	o = apply(frame.Origin())
	t := ratVecOf(xform.Translation())
	for k := range o {
		o[k] = new(big.Rat).Add(o[k], t[k])
	}
	return u, v, o
}

// PointMotion moves one plane-local point exactly and rounds it once,
// returning the held point beside the distance it can sit from the exact
// image (the two coordinates' errors summed, or the one that rounded).
type PointMotion func(Point2) (Point2, float64, error)

// heldOf rounds an exact coordinate interval to the float nearest its
// midpoint, beside the farthest the true coordinate can sit from it.
func heldOf(iv proofbound.RatInterval) (float64, float64, error) {
	mid := new(big.Rat).Add(iv.Lo, iv.Hi)
	mid.Quo(mid, big.NewRat(2, 1))
	held, _ := mid.Float64()
	if math.IsInf(held, 0) {
		return 0, 0, fmt.Errorf(`%w: a pattern instance coordinate overflows a float`, decaderr.ErrNotFinite)
	}
	return held, proofbound.IntervalFloatError(iv, held), nil
}

func heldPoint(u, v proofbound.RatInterval) (Point2, float64, error) {
	hu, eu, err := heldOf(u)
	if err != nil {
		return Point2{}, 0, err
	}
	hv, ev, err := heldOf(v)
	if err != nil {
		return Point2{}, 0, err
	}
	p := Point2{U: hu, V: hv}
	switch {
	case eu == 0:
		return p, ev, nil
	case ev == 0:
		return p, eu, nil
	default:
		return p, proofbound.AbsSumUpper(eu, ev), nil
	}
}

// LinearMotion is instance i's in-plane offset (§6.2): the world offset
// t = i·step·Dir/|Dir| read on the placed frame axes, (t·U, t·V). step is the
// exact rational the caller's Step denotes in millimetres, and 1/|Dir| is a
// certified enclosure from RatSqrtDown/RatSqrtUp over the exact Dir·Dir, of
// zero width when Dir·Dir is a float's square. Each moved coordinate is an
// exact interval rounded once at its midpoint, so the step's conversion, the
// enclosure's width and the sum's rounding are all inside the one charge.
func (rp Spec) LinearMotion(frame r3.Frame, xform r3.Transform, i int) (PointMotion, error) {
	dir := ratVecOf(rp.Dir)
	q := ratVecDot(dir, dir)
	lo, hi := proofbound.RatSqrtDown(q), proofbound.RatSqrtUp(q)
	if lo <= 0 || math.IsInf(hi, 0) {
		return nil, fmt.Errorf(`%w: the pattern direction's length has no certified enclosure`, decaderr.ErrUnsupported)
	}
	scale := new(big.Rat).Mul(big.NewRat(int64(i), 1), rp.StepRat)
	k := proofbound.IntervalScale(proofbound.Interval(
		new(big.Rat).Inv(proofarith.FloatRat(hi)), new(big.Rat).Inv(proofarith.FloatRat(lo))), scale)
	u, v, _ := placedAxes(frame, xform)
	ou := proofbound.IntervalScale(k, ratVecDot(dir, u))
	ov := proofbound.IntervalScale(k, ratVecDot(dir, v))
	return func(p Point2) (Point2, float64, error) {
		return heldPoint(
			proofbound.IntervalAdd(proofbound.PointInterval(proofarith.FloatRat(p.U)), ou),
			proofbound.IntervalAdd(proofbound.PointInterval(proofarith.FloatRat(p.V)), ov))
	}, nil
}

// CircularMotion is instance i's in-plane rotation (§6.2) by i/Count of a
// turn about the centre the pattern's axis passes through, read on the placed
// frame axes as an exact rational. The sense is the world rotation's, carried
// into the plane: reversed when Axis points against the placed sweep, by the
// sign of their exact dot product, and reversed again when the placement is a
// reflection, which conjugates a rotation into its inverse.
//
// A half turn and a quarter turn are the exact maps (u, v) ↦ (−u, −v) and
// (−v, u) about the centre: the angle denotes exactly those, and no trig
// runs. Every other turn reads cos and sin from TurnSinCosInterval, the
// certified enclosure of sin(2πt) and cos(2πt) for a rational turn t, so each
// rotated coordinate is an exact interval rounded once at its midpoint.
func (rp Spec) CircularMotion(frame r3.Frame, xform r3.Transform, i int) PointMotion {
	u, v, o := placedAxes(frame, xform)
	c := ratVecOf(rp.Center)
	rel := ratVec{new(big.Rat).Sub(c[0], o[0]), new(big.Rat).Sub(c[1], o[1]), new(big.Rat).Sub(c[2], o[2])}
	cu, cv := ratVecDot(rel, u), ratVecDot(rel, v)
	sense := int64(1)
	if proofarith.DvDot(proofarith.DyVec(rp.Axis), placedDir(frame.N(), xform)).Sign() < 0 {
		sense = -sense
	}
	if xform.IsReflection() {
		sense = -sense
	}
	turn := big.NewRat(sense*int64(i), int64(rp.Count))
	// Reduce into [0, 1) to name the exact quarter and half turns.
	whole := new(big.Int).Div(turn.Num(), turn.Denom())
	frac := new(big.Rat).Sub(turn, new(big.Rat).SetInt(whole))
	var cosIv, sinIv proofbound.RatInterval
	switch {
	case frac.Cmp(big.NewRat(1, 4)) == 0:
		cosIv, sinIv = proofbound.PointInterval(new(big.Rat)), proofbound.PointInterval(big.NewRat(1, 1))
	case frac.Cmp(big.NewRat(1, 2)) == 0:
		cosIv, sinIv = proofbound.PointInterval(big.NewRat(-1, 1)), proofbound.PointInterval(new(big.Rat))
	case frac.Cmp(big.NewRat(3, 4)) == 0:
		cosIv, sinIv = proofbound.PointInterval(new(big.Rat)), proofbound.PointInterval(big.NewRat(-1, 1))
	default:
		sinIv, cosIv = proofbound.TurnSinCosInterval(frac)
	}
	return func(p Point2) (Point2, float64, error) {
		du := proofbound.PointInterval(new(big.Rat).Sub(proofarith.FloatRat(p.U), cu))
		dv := proofbound.PointInterval(new(big.Rat).Sub(proofarith.FloatRat(p.V), cv))
		ru := proofbound.IntervalAdd(proofbound.PointInterval(cu),
			proofbound.IntervalSub(proofbound.IntervalMul(cosIv, du), proofbound.IntervalMul(sinIv, dv)))
		rv := proofbound.IntervalAdd(proofbound.PointInterval(cv),
			proofbound.IntervalAdd(proofbound.IntervalMul(sinIv, du), proofbound.IntervalMul(cosIv, dv)))
		return heldPoint(ru, rv)
	}
}

// Motion is instance i's in-plane motion of the frame-keeping arm.
func (rp Spec) Motion(frame r3.Frame, xform r3.Transform, i int) (PointMotion, error) {
	if rp.Circular {
		return rp.CircularMotion(frame, xform, i), nil
	}
	return rp.LinearMotion(frame, xform, i)
}
