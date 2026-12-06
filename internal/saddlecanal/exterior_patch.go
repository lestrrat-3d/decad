package saddlecanal

import (
	"context"
	"math/big"
	"slices"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// ExteriorOpenPatch is the held pipe up to the upper plane. Its original
// grid points keep their indices, including any points above the plane.
// ClipVertices maps each split grid edge to the shared index used on the
// resulting seam. ClipDeparture bounds rounding at the new vertices.
type ExteriorOpenPatch struct {
	Vertices      []r3.Vec
	Triangles     [][3]int
	ClipVertices  map[[2]int]int
	ClipDeparture float64
}

// ClipTop splits each grid cell on the same diagonal used by the pipe proof
// and clips its triangles to Z <= top. Call it on samples constructed by
// SampleExteriorCollar.
func (s ExteriorSamples) ClipTop(ctx context.Context, top float64) (ExteriorOpenPatch, error) {
	if s.Rows < 1 || s.Rows > maxExteriorDivisions || len(s.Points)%(s.Rows+1) != 0 || proofbound.IsNonFinite(top) {
		return ExteriorOpenPatch{}, exteriorSamplingRefusal()
	}
	stride := s.Rows + 1
	result := ExteriorOpenPatch{
		Vertices:     slices.Clone(s.Points),
		Triangles:    make([][3]int, 0, 2*len(s.Points)),
		ClipVertices: make(map[[2]int]int),
	}
	for start := 0; start < len(s.Points); start += stride {
		if err := ctx.Err(); err != nil {
			return ExteriorOpenPatch{}, err
		}
		next := (start + stride) % len(s.Points)
		for j := range s.Rows {
			a, b := start+j, next+j
			result.clipTopTriangle([3]int{a, a + 1, b + 1}, top)
			result.clipTopTriangle([3]int{a, b + 1, b}, top)
		}
	}
	return result, nil
}

func (m *ExteriorOpenPatch) clipTopTriangle(triangle [3]int, level float64) {
	var kept [4]int
	n := 0
	for i, a := range triangle {
		b := triangle[(i+1)%3]
		za, zb := m.Vertices[a].Z, m.Vertices[b].Z
		if za <= level {
			kept[n] = a
			n++
		}
		if (za < level && zb > level) || (za > level && zb < level) {
			kept[n] = m.topEdgeCrossing(a, b, level)
			n++
		}
	}
	for i := 1; i+1 < n; i++ {
		m.Triangles = append(m.Triangles, [3]int{kept[0], kept[i], kept[i+1]})
	}
}

func (m *ExteriorOpenPatch) topEdgeCrossing(i, j int, level float64) int {
	key := [2]int{min(i, j), max(i, j)}
	if found, ok := m.ClipVertices[key]; ok {
		return found
	}
	a, b := m.Vertices[key[0]], m.Vertices[key[1]]
	r := proofarith.FloatRat
	num := new(big.Rat).Sub(r(level), r(a.Z))
	den := new(big.Rat).Sub(r(b.Z), r(a.Z))
	t := new(big.Rat).Quo(num, den)
	x, dx := exteriorEdgeCoordinate(a.X, b.X, t)
	y, dy := exteriorEdgeCoordinate(a.Y, b.Y, t)
	m.ClipDeparture = max(m.ClipDeparture, proofbound.AbsSumUpper(dx, dy))
	id := len(m.Vertices)
	m.Vertices = append(m.Vertices, r3.Vec{X: x, Y: y, Z: level})
	m.ClipVertices[key] = id
	return id
}

func exteriorEdgeCoordinate(a, b float64, t *big.Rat) (float64, float64) {
	start := proofarith.FloatRat(a)
	step := new(big.Rat).Sub(proofarith.FloatRat(b), start)
	exact := step.Mul(step, t).Add(step, start)
	held, _ := exact.Float64()
	departure := new(big.Rat).Sub(exact, proofarith.FloatRat(held))
	return held, proofbound.RatFloatUp(departure.Abs(departure))
}
