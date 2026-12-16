package explodeblock

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"
)

// farFrom is the magnitude, 2^20 mm, from which Origin moves an axis. Further
// out, the grid's cell numbers can leave int32 (a projected coordinate is at
// most √3 times a world one and the smallest cell is 1e-3 mm), and the products
// the clipping takes of two coordinates lose the area.
const farFrom = 1 << 20

// Origin returns the point to subtract from every mesh of a set before any of
// them is projected, so that the pair tests work near the origin. It is chosen
// axis by axis: where every vertex has one sign, lies at least 2^20 mm out and
// within 2^20 mm of every other, it is the coordinate of smallest magnitude;
// otherwise it is zero. Each coordinate then lies between that value and twice
// it, so subtracting it is exact.
func Origin(meshes []Mesh) r3.Vec {
	lo := r3.NewVec(math.Inf(1), math.Inf(1), math.Inf(1))
	hi := r3.NewVec(math.Inf(-1), math.Inf(-1), math.Inf(-1))
	for _, m := range meshes {
		for _, v := range m.Vertices {
			lo = r3.NewVec(math.Min(lo.X, v.X), math.Min(lo.Y, v.Y), math.Min(lo.Z, v.Z))
			hi = r3.NewVec(math.Max(hi.X, v.X), math.Max(hi.Y, v.Y), math.Max(hi.Z, v.Z))
		}
	}
	return r3.NewVec(originAxis(lo.X, hi.X), originAxis(lo.Y, hi.Y), originAxis(lo.Z, hi.Z))
}

func originAxis(lo, hi float64) float64 {
	switch {
	case !(lo <= hi) || !(hi-lo <= farFrom): // no vertex, or too wide
		return 0
	case lo >= farFrom:
		return lo
	case hi <= -farFrom:
		return hi
	}
	return 0
}

// Shifted returns meshes with by subtracted from every vertex, and meshes
// itself when by is zero. It never writes the vertices it is given. Meshes that
// share a vertex slice share the shifted one.
func Shifted(meshes []Mesh, by r3.Vec) []Mesh {
	if by == (r3.Vec{}) {
		return meshes
	}
	out := slices.Clone(meshes)
	done := map[*r3.Vec][]r3.Vec{}
	for i, m := range meshes {
		if len(m.Vertices) == 0 {
			continue
		}
		vs, ok := done[&m.Vertices[0]]
		if !ok || len(vs) != len(m.Vertices) {
			vs = make([]r3.Vec, len(m.Vertices))
			for k, v := range m.Vertices {
				vs[k] = v.Sub(by)
			}
			done[&m.Vertices[0]] = vs
		}
		out[i].Vertices = vs
	}
	return out
}
