package prismplacement

import (
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Restated is op's frame written under the placement to, for a figure swept round an axis in the frame's plane: the frame's
// origin, both its axes and the exact cross product of the two lie where op.Xform of op.Frame puts them, except that the
// product can point the opposite way, as after a mirror. ok is false where that does not hold exactly, such as where a
// number of the frame is no float. Nothing is rounded.
func Restated(op Operand, to r3.Transform) (r3.Frame, bool) {
	from := op.Xform
	for _, v := range []r3.Vec{op.Frame.Origin(), from.Translation(), to.Translation()} {
		if !proofbound.FiniteVec(v) {
			return r3.Frame{}, false
		}
	}
	world, err := r3.NewFrame(r3.Vec{}, r3.NewVec(1, 0, 0), r3.NewVec(0, 1, 0))
	if err != nil {
		return r3.Frame{}, false
	}
	base := Operand{Frame: world, Xform: to}
	// solved is the vector that to's linear part takes to d.
	solved := func(d proofarith.DyV3) (r3.Vec, bool) {
		x, y, z := solveAxes(base, d)
		if x == nil {
			return r3.Vec{}, false
		}
		var held [3]float64
		for i, c := range []*big.Rat{x, y, z} {
			held[i], _ = c.Float64()
			if proofarith.RationalFloatError(c, held[i]) != 0 {
				return r3.Vec{}, false
			}
		}
		return r3.NewVec(held[0], held[1], held[2]), true
	}
	linear := func(m r3.Transform, v proofarith.DyV3) proofarith.DyV3 {
		return proofarith.DvSub(proofarith.DvTransform(m, v), proofarith.DyVec(m.Translation()))
	}
	was, wasU, wasV := op.Frame, proofarith.DyVec(op.Frame.U()), proofarith.DyVec(op.Frame.V())
	origin, okO := solved(proofarith.DvSub(proofarith.DvTransform(from, proofarith.DyVec(was.Origin())), proofarith.DyVec(to.Translation())))
	u, okU := solved(linear(from, wasU))
	v, okV := solved(linear(from, wasV))
	if !okO || !okU || !okV {
		return r3.Frame{}, false
	}
	out, err := r3.NewFrame(origin, u, v)
	if err != nil || out.Origin() != origin || out.U() != u || out.V() != v {
		return r3.Frame{}, false
	}
	// The placements are orthonormal to rounding only, so the direction out of the plane is a condition of its own.
	want := linear(from, proofarith.DvCross(wasU, wasV))
	got := linear(to, proofarith.DvCross(proofarith.DyVec(u), proofarith.DyVec(v)))
	if !proofarith.DvEqual(got, want) && !proofarith.DvIsZero(proofarith.DvAdd(got, want)) {
		return r3.Frame{}, false
	}
	return out, true
}
