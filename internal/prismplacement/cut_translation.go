package prismplacement

import (
	"math"
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// CutTranslation resolves a same-frame, same-basis translation exactly into section and sweep coordinates.
func CutTranslation(a, b Operand) (Relative, *big.Rat, bool) {
	if a.Frame != b.Frame || a.Xform.Basis() != b.Xform.Basis() {
		return Relative{}, nil, false
	}
	basis := a.Xform.Basis()
	for _, v := range []r3.Vec{basis.EX, basis.EY, basis.EZ, a.Frame.U(), a.Frame.V(), a.Frame.N(),
		a.Frame.Origin(), a.Xform.Translation(), b.Xform.Translation()} {
		if !proofbound.FiniteVec(v) {
			return Relative{}, nil, false
		}
	}
	d := proofarith.DvSub(proofarith.DyVec(b.Xform.Translation()), proofarith.DyVec(a.Xform.Translation()))
	ru, rv, rz := solveAxes(a, d)
	if ru == nil {
		return Relative{}, nil, false
	}
	fu, _ := ru.Float64()
	fv, _ := rv.Float64()
	if math.IsInf(fu, 0) || math.IsInf(fv, 0) {
		return Relative{}, nil, false
	}
	m, err := r3.Translation(r3.NewVec(fu, fv, 0))
	if err != nil {
		return Relative{}, nil, false
	}
	charge := proofbound.AbsSumUpper(proofarith.RationalFloatError(ru, fu), proofarith.RationalFloatError(rv, fv))
	return Relative{Map: m, Identity: ru.Sign() == 0 && rv.Sign() == 0,
		TransAbs: max(math.Abs(fu), math.Abs(fv)), TransError: charge}, rz, true
}
