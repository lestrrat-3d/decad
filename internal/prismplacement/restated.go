package prismplacement

import (
	"math"
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Restated is op's frame written under the placement to, for a figure swept round an axis in the frame's plane: the frame's
// origin, both its axes and the exact cross product of the two lie where op.Xform of op.Frame puts them, except that the
// product can point the opposite way, as after a mirror. The origins are held as two floats per coordinate: rest is what
// op's frame leaves out of its true origin, and the vector returned is what the new frame leaves out. ok is false where that
// does not hold exactly, such as where a number of an axis is no float. Nothing is rounded.
func Restated(op Operand, rest r3.Vec, to r3.Transform) (r3.Frame, r3.Vec, bool) {
	from := op.Xform
	for _, v := range []r3.Vec{op.Frame.Origin(), rest, from.Translation(), to.Translation()} {
		if !proofbound.FiniteVec(v) {
			return r3.Frame{}, r3.Vec{}, false
		}
	}
	world, err := r3.NewFrame(r3.Vec{}, r3.NewVec(1, 0, 0), r3.NewVec(0, 1, 0))
	if err != nil {
		return r3.Frame{}, r3.Vec{}, false
	}
	base := Operand{Frame: world, Xform: to}
	// solved is the vector that to's linear part takes to d, as the nearest floats and what they leave.
	solved := func(d proofarith.DyV3) (held, left r3.Vec, ok bool) {
		x, y, z := solveAxes(base, d)
		if x == nil {
			return r3.Vec{}, r3.Vec{}, false
		}
		var near, over [3]float64
		for i, c := range []*big.Rat{x, y, z} {
			near[i], _ = c.Float64()
			if math.IsInf(near[i], 0) {
				return r3.Vec{}, r3.Vec{}, false
			}
			c.Sub(c, new(big.Rat).SetFloat64(near[i]))
			over[i], _ = c.Float64()
			if proofarith.RationalFloatError(c, over[i]) != 0 {
				return r3.Vec{}, r3.Vec{}, false
			}
		}
		return r3.NewVec(near[0], near[1], near[2]), r3.NewVec(over[0], over[1], over[2]), true
	}
	linear := func(m r3.Transform, v proofarith.DyV3) proofarith.DyV3 {
		return proofarith.DvSub(proofarith.DvTransform(m, v), proofarith.DyVec(m.Translation()))
	}
	was, wasU, wasV := op.Frame, proofarith.DyVec(op.Frame.U()), proofarith.DyVec(op.Frame.V())
	at := proofarith.DvAdd(proofarith.DyVec(was.Origin()), proofarith.DyVec(rest))
	origin, left, okO := solved(proofarith.DvSub(proofarith.DvTransform(from, at), proofarith.DyVec(to.Translation())))
	u, overU, okU := solved(linear(from, wasU))
	v, overV, okV := solved(linear(from, wasV))
	if !okO || !okU || !okV || overU != (r3.Vec{}) || overV != (r3.Vec{}) {
		return r3.Frame{}, r3.Vec{}, false
	}
	out, err := r3.NewFrame(origin, u, v)
	if err != nil || out.Origin() != origin || out.U() != u || out.V() != v {
		return r3.Frame{}, r3.Vec{}, false
	}
	// The placements are orthonormal to rounding only, so the direction out of the plane is a condition of its own.
	want := linear(from, proofarith.DvCross(wasU, wasV))
	got := linear(to, proofarith.DvCross(proofarith.DyVec(u), proofarith.DyVec(v)))
	if !proofarith.DvEqual(got, want) && !proofarith.DvIsZero(proofarith.DvAdd(got, want)) {
		return r3.Frame{}, r3.Vec{}, false
	}
	return out, left, true
}
