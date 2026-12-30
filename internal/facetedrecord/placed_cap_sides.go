package facetedrecord

import (
	"math/big"

	"github.com/lestrrat-3d/r3"
)

// placedCapSides returns fp's global cap sides moved by delta, read exactly: a point x goes to B·x + t with B and t the
// held linear part and translation of delta, and a side's normal to the cofactor image of its own, with the sign of
// det B, so the moved solid lies in the moved closed half-space and meets its plane only in the moved face. It returns
// nil when delta is not finite or not invertible.
func (fp Payload) placedCapSides(delta r3.Transform) []CapSideRecord {
	records := fp.CapSideRecords()
	records = records[:max(0, len(records)-len(fp.CapSideLocals))]
	if len(records) == 0 {
		return nil
	}
	b := delta.Basis()
	var cols [4][3]*big.Rat
	for i, v := range [4]r3.Vec{b.EX, b.EY, b.EZ, delta.Translation()} {
		cols[i] = ratVec(v)
		for _, c := range cols[i] {
			if c == nil {
				return nil
			}
		}
	}
	cof := [3][3]*big.Rat{ratCross(cols[1], cols[2]), ratCross(cols[2], cols[0]), ratCross(cols[0], cols[1])}
	sign := dotRat(cols[0], cof[0]).Sign()
	if sign == 0 {
		return nil
	}
	image := func(columns [3][3]*big.Rat, v [3]*big.Rat) [3]*big.Rat {
		var out [3]*big.Rat
		for k := range out {
			out[k] = dotRat([3]*big.Rat{columns[0][k], columns[1][k], columns[2][k]}, v)
		}
		return out
	}
	linear := [3][3]*big.Rat{cols[0], cols[1], cols[2]}
	out := make([]CapSideRecord, len(records))
	for i, r := range records {
		o := image(linear, r.O)
		n := image(cof, r.N)
		for k := range o {
			o[k].Add(o[k], cols[3][k])
			if sign < 0 {
				n[k].Neg(n[k])
			}
		}
		out[i] = CapSideRecord{Group: r.Group, O: o, N: n, KeptOutline: r.KeptOutline}
	}
	return out
}
