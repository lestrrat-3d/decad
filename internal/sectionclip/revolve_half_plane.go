package sectionclip

import (
	"math"
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// RevolveHalfPlaneSection is the section of a partial solid Revolve by a plane
// holding its axis, where the sweep reaches exactly one of the two half-planes
// more than 2^-40 radians inside its ends: the recorded meridian region turned into that
// half-plane. delta bounds how far the returned boundaries lie from the exact
// section; it is zero where every mapped value is exact. A meridian with an
// arc, a half-plane on or too near an end of the sweep, or a plane reaching the
// sweep on both sides is a miss. See agent-docs/section-design.md.
func RevolveHalfPlaneSection(budget *proofbound.WorkBudget, rp revolvePayload, plane r3.Frame) (
	[]profileRecord, float64, bool, error,
) {
	w := &scan{budget: budget}
	records, delta, ok := revolveHalfPlaneSection(w, rp, plane)
	return records, delta, ok, w.err
}

func revolveHalfPlaneSection(w *scan, rp revolvePayload, plane r3.Frame) ([]profileRecord, float64, bool) {
	if rp.Full || !proofbound.FiniteVec(plane.Origin()) {
		return nil, 0, false
	}
	m, ok := readRevolveMeridian(w, rp)
	if !ok {
		return nil, 0, false
	}
	u, v, origin := proofarith.DyVec(plane.U()), proofarith.DyVec(plane.V()), proofarith.DyVec(plane.Origin())
	n := proofarith.DvCross(u, v)
	offset := proofarith.DvSub(m.anchor, origin)
	if !proofarith.DvDot(offset, n).IsZero() || !proofarith.DvDot(m.axial, n).IsZero() {
		return nil, 0, false
	}
	// radial and turned are the unit directions at sweep angles zero and a
	// quarter turn: the meridian map is a rotation of a cardinal source frame.
	// Both are placed as vectors, so a mirroring placement carries them too.
	du, dv := proofarith.DyOfFinite(rp.Ax.DU), proofarith.DyOfFinite(rp.Ax.DV)
	fu, fv := proofarith.DyVec(rp.Frame.U()), proofarith.DyVec(rp.Frame.V())
	axis := proofarith.DvAdd(proofarith.DvScale(fu, du), proofarith.DvScale(fv, dv))
	radial := proofarith.DvSub(proofarith.DvScale(fv, du), proofarith.DvScale(fu, dv))
	turned := proofarith.DvCross(axis, radial)
	placed := func(d proofarith.DyV3) proofarith.DyV3 {
		return proofarith.DvSub(proofarith.DvTransform(rp.Xform, d), proofarith.DvTransform(rp.Xform, proofarith.DyV3{}))
	}
	radial, turned = placed(radial), placed(turned)
	// across spans the plane square to the axis; its length is near one.
	across := proofarith.DvCross(n, m.axial)
	reached, negated, ok := reachedHalfPlane(rp, proofarith.DvDot(across, radial), proofarith.DvDot(across, turned))
	if !ok || !reached {
		return nil, 0, false
	}
	if negated {
		across = proofarith.DvScale(across, proofarith.DyInt(-1))
	}
	squared := proofarith.DvDot(across, across)
	lo, hi := proofarith.DySqrtBounds(squared)
	if !(lo > 0) || math.IsInf(hi, 0) {
		return nil, 0, false
	}
	invLo, invHi := new(big.Rat).Inv(new(big.Rat).SetFloat64(hi)), new(big.Rat).Inv(new(big.Rat).SetFloat64(lo))

	// stretch bounds how far a recorded circle's radius is held from itself in
	// a frame whose axes are unit and perpendicular only to rounding.
	one := proofarith.DyInt(1)
	stretch := new(big.Rat).Abs(proofarith.DySubScalar(proofarith.DvDot(u, u), one).Rat())
	stretch.Add(stretch, new(big.Rat).Abs(proofarith.DySubScalar(proofarith.DvDot(v, v), one).Rat()))
	stretch.Add(stretch, new(big.Rat).Abs(proofarith.DvDot(u, v).Rat()))

	worst := new(big.Rat)
	place := func(p meridianPoint) (planePoint, bool) {
		// The exact station is base + s*across with s = rho/|across|.
		base := proofarith.DvAdd(m.anchor, proofarith.DvScale(m.axial, p.a))
		rel := proofarith.DvSub(base, origin)
		sLo, sHi := new(big.Rat).Mul(p.rho.Rat(), invLo), new(big.Rat).Mul(p.rho.Rat(), invHi)
		coordinate := func(axis proofarith.DyV3) float64 {
			value, _ := new(big.Rat).Add(proofarith.DvDot(rel, axis).Rat(),
				new(big.Rat).Mul(sLo, proofarith.DvDot(across, axis).Rat())).Float64()
			return value
		}
		point := planePoint{U: coordinate(u), V: coordinate(v)}
		if !proofbound.FiniteVec(r3.Vec{X: point.U, Y: point.V}) {
			return planePoint{}, false
		}
		held := proofarith.DvAdd(origin, proofarith.DvAdd(
			proofarith.DvScale(u, proofarith.DyOfFinite(point.U)),
			proofarith.DvScale(v, proofarith.DyOfFinite(point.V))))
		residual := proofarith.DvSub(held, base)
		// The sum of the three axis distances is at least the length.
		miss := new(big.Rat)
		for _, axis := range [3][2]proofarith.Dyadic{
			{residual[0], across[0]}, {residual[1], across[1]}, {residual[2], across[2]},
		} {
			atLo := new(big.Rat).Sub(axis[0].Rat(), new(big.Rat).Mul(sLo, axis[1].Rat()))
			atHi := new(big.Rat).Sub(axis[0].Rat(), new(big.Rat).Mul(sHi, axis[1].Rat()))
			atLo.Abs(atLo)
			if atHi.Abs(atHi); atHi.Cmp(atLo) > 0 {
				atLo = atHi
			}
			miss.Add(miss, atLo)
		}
		if miss.Cmp(worst) > 0 {
			worst = miss
		}
		return point, true
	}

	var widest float64
	loops := make([]loopRecord, 0, len(m.holes)+1)
	for _, loop := range append([][]meridianSegment{m.outer}, m.holes...) {
		for _, seg := range loop {
			if !w.next() || seg.kind == meridianArc {
				return nil, 0, false
			}
			if seg.kind == meridianCircle {
				widest = math.Max(widest, proofarith.DySqrtUp(seg.radius2))
			}
		}
		// (a, rho) lands as the meridian is wound only for the unnegated side.
		segments, ok := placeLoop(w, loop, place, negated)
		if !ok {
			return nil, 0, false
		}
		loops = append(loops, loopRecord{Segments: segments})
	}
	if widest > 0 {
		if math.IsInf(widest, 0) {
			return nil, 0, false
		}
		worst.Add(worst, new(big.Rat).Mul(stretch, new(big.Rat).SetFloat64(widest)))
	}
	delta, exact := worst.Float64()
	if !exact {
		delta = math.Nextafter(delta, math.Inf(1))
	}
	if math.IsInf(delta, 0) {
		return nil, 0, false
	}
	return []profileRecord{{Outer: loops[0], Holes: loops[1:]}}, delta, true
}

// reachedHalfPlane decides which of the two half-planes, at the direction
// (cos, sin) or its negation, lies strictly inside the sweep's ends. decided is
// false where either one is not proven strictly inside or strictly outside, or
// where both are inside.
func reachedHalfPlane(rp revolvePayload, cos, sin proofarith.Dyadic) (reached, negated, decided bool) {
	start, okStart := rp.Den.Phi0.Enclosure()
	end, okEnd := rp.Den.Phi1.Enclosure()
	if !okStart || !okEnd || cos.IsZero() && sin.IsZero() {
		return false, false, false
	}
	// A plane this near an end of the sweep is read as neither inside nor
	// outside it, so a frame turned onto an end cap by rounding refuses.
	near := big.NewRat(1, 1<<40)
	first, last := new(big.Rat).Add(start.Hi, near), new(big.Rat).Sub(end.Lo, near)
	before, after := new(big.Rat).Sub(start.Lo, near), new(big.Rat).Add(end.Hi, near)
	turn := proofbound.TwoPiInterval()
	inside := [2]bool{}
	for side, sign := range [2]int64{1, -1} {
		factor := big.NewRat(sign, 1)
		angle := proofbound.Atan2Interval(new(big.Rat).Mul(sin.Rat(), factor), new(big.Rat).Mul(cos.Rat(), factor), false)
		for k := int64(-2); k <= 2; k++ {
			at := proofbound.IntervalAdd(angle, proofbound.IntervalScale(turn, big.NewRat(k, 1)))
			switch {
			case at.Lo.Cmp(first) > 0 && at.Hi.Cmp(last) < 0:
				inside[side] = true
			case at.Hi.Cmp(before) < 0 || at.Lo.Cmp(after) > 0:
			default:
				return false, false, false
			}
		}
	}
	if inside[0] && inside[1] {
		return false, false, false
	}
	return inside[0] || inside[1], inside[1], true
}
