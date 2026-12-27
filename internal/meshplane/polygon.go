package meshplane

import (
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// PolygonCentroid reads the exact area centroid of a flat face from its loops' corners in walk order: the outer loop
// first, each hole walked the other way round. The corners MUST be finite and held exactly. It reports false where they
// do not lie in one plane or enclose no area.
//
// Every edge pq of every loop spans a triangle with the first corner o. The triangles' normals add up to the face's
// normal N, a hole's taking away from the outer loop's, and each triangle's signed area is its normal's dot product with
// N over twice the length of N. The centroid is therefore the sum of w·(o+p+q) over three times the sum of w, all exact.
func PolygonCentroid(loops [][]r3.Vec) (measurement.VecMeasurement, bool) {
	if len(loops) == 0 || len(loops[0]) < 3 {
		return measurement.VecMeasurement{}, false
	}
	exact := make([][]proof.DyV3, len(loops))
	for i, loop := range loops {
		exact[i] = make([]proof.DyV3, len(loop))
		for j, p := range loop {
			exact[i][j] = proof.DyVec(p)
		}
	}
	origin := exact[0][0]
	var normals []proof.DyV3
	var normal proof.DyV3
	for _, loop := range exact {
		for j, p := range loop {
			n := proof.DvCross(proof.DvSub(p, origin), proof.DvSub(loop[(j+1)%len(loop)], origin))
			normals = append(normals, n)
			normal = proof.DvAdd(normal, n)
		}
	}
	var sums groupSums
	k := 0
	for _, loop := range exact {
		for j, p := range loop {
			if proof.DvDot(proof.DvSub(p, origin), normal).Sign() != 0 {
				return measurement.VecMeasurement{}, false
			}
			sums.add(normals[k], normal, origin, p, loop[(j+1)%len(loop)])
			k++
		}
	}
	num := proof.DyV3{sums.moment[0].Dyadic(), sums.moment[1].Dyadic(), sums.moment[2].Dyadic()}
	return centroid(num, proof.DyMul(sums.weight.Dyadic(), proof.DyInt(3)))
}
