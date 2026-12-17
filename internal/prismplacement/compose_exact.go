package prismplacement

import (
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// ComposeExact is Compose with its map checked: it reports true only where the
// composed translation and all three columns equal the exact map from b into a,
// solved against a's axes. A record's point at level z is Xform of its frame
// point plus z times the held value of Frame.N() (prismrecord.Payload.Point), so
// the third axis solved here is that value, not the exact cross of U and V. Equal
// placements are removed before composing, as the frames alone state the pair.
// An identity map states equal axes and an offset along the sweep, which its
// caller reads exactly.
func ComposeExact(a, b Operand) (Relative, bool, error) {
	if a.Xform == b.Xform {
		a.Xform, b.Xform = r3.Identity(), r3.Identity()
	}
	re, err := Compose(a, b)
	if err != nil || re.Identity {
		return re, err == nil, err
	}
	for _, v := range []r3.Vec{a.Frame.Origin(), b.Frame.Origin(), a.Xform.Translation(), b.Xform.Translation()} {
		if !proofbound.FiniteVec(v) {
			return re, false, nil
		}
	}
	// states reports that the exact solve of d in a's axes is held.
	states := func(d proofarith.DyV3, held r3.Vec) bool {
		u, v, n := solveAxes(a, d)
		if u == nil {
			return false
		}
		for i, exact := range []*big.Rat{u, v, n} {
			h := proofarith.FloatRat([]float64{held.X, held.Y, held.Z}[i])
			if h == nil || h.Cmp(exact) != 0 {
				return false
			}
		}
		return true
	}
	offset := proofarith.DvSub(proofarith.DvTransform(b.Xform, proofarith.DyVec(b.Frame.Origin())),
		proofarith.DvTransform(a.Xform, proofarith.DyVec(a.Frame.Origin())))
	basis := re.Map.Basis()
	if !states(offset, re.Map.Translation()) {
		return re, false, nil
	}
	for _, column := range []struct{ axis, held r3.Vec }{
		{b.Frame.U(), basis.EX}, {b.Frame.V(), basis.EY}, {b.Frame.N(), basis.EZ},
	} {
		turned := proofarith.DvSub(proofarith.DvTransform(b.Xform, proofarith.DyVec(column.axis)),
			proofarith.DyVec(b.Xform.Translation()))
		if !states(turned, column.held) {
			return re, false, nil
		}
	}
	return re, true, nil
}
