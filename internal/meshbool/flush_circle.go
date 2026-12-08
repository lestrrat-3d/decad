package meshbool

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/flushface"
	"github.com/lestrrat-3d/r3"
)

// rimCircle reads the circle an outline edge of carrier face f lies on from the face gf across it
// (agent-docs/flush-contact-design.md §4.4.1, "Reading"). gf's PlaneRim must name f's plane exactly (every corner of
// f's first facet satisfies (x − O)·N = 0) and state the side of the plane that holds f's material, the side opposite
// f's outward normal, and its Bound must be finite and not negative. Otherwise the edge states no circle.
func (op *flushOperand) rimCircle(f, gf *flushFace) *flushface.Circle {
	if gf == nil || gf.source == nil || gf.source.PlaneRim == nil {
		return nil
	}
	rim := gf.source.PlaneRim
	if rim.Side == 0 || !(rim.R > 0) || math.IsInf(rim.R, 0) || !finiteVec(rim.O) || !finiteVec(rim.N) || !finiteVec(rim.C) ||
		!(rim.Bound >= 0) || math.IsInf(rim.Bound, 0) {
		return nil
	}
	o, n, c := ratVec(rim.O), ratVec(rim.N), ratVec(rim.C)
	if ratIsZero(n) || ratDot(n, ratSub(c, o)).Sign() != 0 {
		return nil
	}
	for _, v := range op.bm.Tris[f.first] {
		if ratDot(n, ratSub(ratVec(op.bm.Verts[v]), o)).Sign() != 0 {
			return nil
		}
	}
	// The material side of f is where (x − O)·N has the sign opposite to N·outward.
	facing := ratDot(n, facetNormal(op.bm, f.first)).Sign()
	if facing == 0 || int(rim.Side) != -facing {
		return nil
	}
	return &flushface.Circle{C: rim.C, N: rim.N, R: rim.R, Bound: rim.Bound, Out: int8(facing)}
}

func finiteVec(v r3.Vec) bool {
	return !math.IsInf(v.X, 0) && !math.IsInf(v.Y, 0) && !math.IsInf(v.Z, 0) &&
		!math.IsNaN(v.X) && !math.IsNaN(v.Y) && !math.IsNaN(v.Z)
}

// zoneCharges pairs each crossing's zone with the plane of the first carrier face's first facet, the carrier plane, and
// with what the band certificate reads of each operand: its facets' records, its carrier face and its mesh.
func zoneCharges(ops [2]*flushOperand, key [2]int, zones []*flushface.Zone) []*zoneCharge {
	bm := ops[0].bm
	first := ops[0].head(key[0]).first
	tri := bm.Tris[first]
	plane := exactPlane{o: ratVec(bm.Verts[tri[0]]), n: facetNormal(bm, first)}
	var bands [2]bandSide
	for f, op := range ops {
		bands[f] = bandSide{source: op.m.Source, carrier: key[f], bm: op.bm}
	}
	out := make([]*zoneCharge, len(zones))
	for i, z := range zones {
		out[i] = &zoneCharge{Zone: z, plane: plane, bands: bands}
	}
	return out
}
