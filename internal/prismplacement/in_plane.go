package prismplacement

import (
	"math"
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// InPlaneShift is the exact translation from B's section coordinates into A's
// for two placements that share one linear map.
type InPlaneShift struct{ U, V *big.Rat }

// ExactInPlane solves the difference of the two composed origins against the
// three columns of the shared map (agent-docs/prism-boolean-design.md §7). It
// reports false unless the two frames hold equal U and V and the placements equal
// bases, every stored float is finite, the map is not singular, and the axial
// coefficient is exactly zero.
func ExactInPlane(a, b Operand) (*InPlaneShift, bool) {
	shift, axial, ok := SharedTranslation(a, b)
	if !ok || axial.Sign() != 0 {
		return nil, false
	}
	return shift, true
}

// SharedTranslation solves the exact in-plane and axial offsets of b in a's
// coordinates when both records share their placement basis and frame axes.
func SharedTranslation(a, b Operand) (*InPlaneShift, *big.Rat, bool) {
	basis := a.Xform.Basis()
	if basis != b.Xform.Basis() || a.Frame.U() != b.Frame.U() || a.Frame.V() != b.Frame.V() {
		return nil, nil, false
	}
	for _, v := range []r3.Vec{basis.EX, basis.EY, basis.EZ, a.Frame.U(), a.Frame.V(), a.Frame.N(),
		a.Frame.Origin(), b.Frame.Origin(), a.Xform.Translation(), b.Xform.Translation()} {
		if !proofbound.FiniteVec(v) {
			return nil, nil, false
		}
	}
	d := proofarith.DvSub(proofarith.DvTransform(b.Xform, proofarith.DyVec(b.Frame.Origin())),
		proofarith.DvTransform(a.Xform, proofarith.DyVec(a.Frame.Origin())))
	u, v, n := solveAxes(a, d)
	if u == nil {
		return nil, nil, false
	}
	return &InPlaneShift{U: u, V: v}, n, true
}

// solveAxes returns the exact coefficients of d in a's placed frame axes U, V
// and N, or nils when those axes are linearly dependent.
func solveAxes(a Operand, d proofarith.DyV3) (*big.Rat, *big.Rat, *big.Rat) {
	axis := func(v r3.Vec) proofarith.DyV3 {
		return proofarith.DvSub(proofarith.DvTransform(a.Xform, proofarith.DyVec(v)),
			proofarith.DyVec(a.Xform.Translation()))
	}
	u, v, n := axis(a.Frame.U()), axis(a.Frame.V()), axis(a.Frame.N())
	det := proofarith.DvDot(u, proofarith.DvCross(v, n)).Rat()
	if det.Sign() == 0 {
		return nil, nil, nil
	}
	ru := new(big.Rat).Quo(proofarith.DvDot(d, proofarith.DvCross(v, n)).Rat(), det)
	rv := new(big.Rat).Quo(proofarith.DvDot(u, proofarith.DvCross(d, n)).Rat(), det)
	rn := new(big.Rat).Quo(proofarith.DvDot(u, proofarith.DvCross(v, d)).Rat(), det)
	return ru, rv, rn
}

// Residual bounds the distance from held, the float image of B's point p, to the
// exact point p+t in A's coordinates. It is zero exactly when the two are equal,
// and +Inf when either is not finite.
func (s *InPlaneShift) Residual(p, held sectionrecord.Point2) float64 {
	pu, pv := proofarith.FloatRat(p.U), proofarith.FloatRat(p.V)
	if pu == nil || pv == nil {
		return math.Inf(1)
	}
	du := proofarith.RationalFloatError(pu.Add(pu, s.U), held.U)
	dv := proofarith.RationalFloatError(pv.Add(pv, s.V), held.V)
	if du == 0 && dv == 0 {
		return 0
	}
	return proofbound.AbsSumUpper(du, dv)
}

// ParallelShift is the exact distance, along A's lifted sweep, from A's section plane to B's, where the two lifted sweep
// vectors are one vector and B's section axes lie exactly square to it. A level z of B then lies at z plus the shift from
// A's plane, whatever turn and in-plane offset the placements put between the sections.
func ParallelShift(a, b Operand) (*big.Rat, bool) {
	for _, op := range []Operand{a, b} {
		m := op.Xform.Basis()
		for _, v := range []r3.Vec{op.Frame.Origin(), op.Xform.Translation(), m.EX, m.EY, m.EZ} {
			if !proofbound.FiniteVec(v) {
				return nil, false
			}
		}
	}
	originA, axesA := exactLift(a)
	originB, axesB := exactLift(b)
	n := axesA[2]
	if !proofarith.DvEqual(n, axesB[2]) || proofarith.DvIsZero(n) {
		return nil, false
	}
	for _, v := range []proofarith.DyV3{axesA[0], axesA[1], axesB[0], axesB[1]} {
		d := proofarith.DvDot(v, n)
		if d.Sign() != 0 {
			return nil, false
		}
	}
	along, square := proofarith.DvDot(proofarith.DvSub(originB, originA), n), proofarith.DvDot(n, n)
	return new(big.Rat).Quo(along.Rat(), square.Rat()), true
}
