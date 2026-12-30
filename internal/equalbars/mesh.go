package equalbars

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Face names the bar's face a facet lies on.
type Face struct {
	Bar  int
	Part Part
}

// Part is a face of a round bar.
type Part int

// The faces of a round bar: its wall, and its ends at the lower and the upper level.
const (
	Wall Part = iota
	Low
	High
)

// Mesh is the held surface of the union or the common part, facing outward.
type Mesh struct {
	Verts []r3.Vec
	// Bound is how far the true surface around each corner may lie from the held one.
	Bound []float64
	Tris  [][3]int
	Src   []Face
	// Tee names each facet's face in a tee's mesh, which has no Src.
	Tee []TeeFace
	// Volume bounds the volume of the difference between the held and the true solid.
	Volume float64
	// Area bounds the integral of the difference between the held and the true area over any part of the surface.
	Area float64
}

// New meshes the union of two bars, or their common part, with no chord farther than tol from its circle. It reports
// false for a pair outside the class, and once ctx is canceled.
func New(ctx context.Context, p, q prismrecord.Payload, common bool, tol float64) (Mesh, bool) {
	pr, ok := pairOf(p, q)
	if !ok || !(tol > 0) {
		return Mesh{}, false
	}
	n := float64(stationsMin)
	if tol < pr.r/8 {
		n = max(n, math.Ceil(math.Pi/2/math.Acos(1-tol/pr.r)))
	}
	if !(n <= stationsMax) {
		return Mesh{}, false
	}
	b := builder{pair: pr, x: make([]float64, int(n)+1), w: make([]float64, int(n)+1)}
	for k := range b.x {
		b.w[k], b.x[k] = math.Sincos(math.Pi * float64(k) / n)
		b.w[k], b.x[k] = pr.r*b.w[k], pr.r*b.x[k]
	}
	last := len(b.x) - 1
	b.x[0], b.w[0], b.x[last], b.w[last] = pr.r, 0, -pr.r, 0
	if !b.charge(common) {
		return Mesh{}, false
	}
	b.build(common)
	// A corner's floats lie up to round from its place: the volume that motion sweeps, and what it changes of each
	// facet's area.
	m := &b.mesh
	area, allows, err := proofbound.PerturbedAreaUpperAllowsContext(ctx, m.Verts, m.Tris, pr.round)
	m.Volume = proofbound.AbsSumUpper(m.Volume, proofbound.SweptVolumeAllow(pr.round, area))
	m.Area = proofbound.AbsSumUpper(append(allows, m.Area)...)
	return b.mesh, err == nil
}

type builder struct {
	pair
	x, w []float64 // the stations of the half circle from r to -r
	// rim and mouth are how far a corner on an end's circle, and one on the crossing, may lie from the true surface.
	rim, mouth float64
	mesh       Mesh
}

// charge reads the chords as they are held and states every bound (agent-docs/equal-bars-design.md §4).
func (b *builder) charge(common bool) bool {
	r, near, inside := b.r, math.Inf(1), 0.0
	for k := range len(b.x) - 1 {
		x0, w0, x1, w1 := b.x[k], b.w[k], b.x[k+1], b.w[k+1]
		if !(x1 < x0) || math.Abs(x0*x0+w0*w0-r*r) > r*r*0x1p-48 {
			return false
		}
		near = min(near, (x0*w1-x1*w0)/math.Hypot(x1-x0, w1-w0))
		inside += (x0 - x1) * (w0 + w1)
	}
	if !(near > 0) {
		return false
	}
	// spare covers the stations' own distance from the circle.
	spare := r * 0x1p-40
	sag := (r/near-1)*r + spare
	b.rim = sag*slop + b.round
	b.mouth = sag*math.Hypot(1, b.lean)*slop + b.round
	missing := math.Pi*r*r - inside + r*spare
	// Turned by the same angle, circle and chord run at speeds r and at most r²/near, at least near: they differ by at
	// most speed. A wall's lines end off by at most lean·sag at each of the two crossings.
	speed := r*r/near - near + spare
	wall := func(area float64) float64 { return area*speed/r + 2*math.Pi*r*r/near*2*b.lean*sag }
	if common {
		b.mesh.Volume = 2 * missing * 2 * r * b.lean
		b.mesh.Area = 2 * wall(8*r*r/b.sin)
	} else {
		for _, l := range b.level {
			b.mesh.Volume += missing * (l[1] - l[0])
			b.mesh.Area += wall(2*math.Pi*r*(l[1]-l[0])) + 2*missing
		}
	}
	b.mesh.Volume *= slop
	b.mesh.Area *= slop
	return true
}

func (b *builder) build(common bool) {
	last := len(b.x) - 1
	vertex := func(p r3.Vec, bound float64) int {
		b.mesh.Verts, b.mesh.Bound = append(b.mesh.Verts, p), append(b.mesh.Bound, bound)
		return len(b.mesh.Verts) - 1
	}
	// around numbers a corner at every station for each sign of the bar's own coordinate; the two are one at the ends.
	around := func(at func(k int, sign float64) int) [2][]int {
		out := [2][]int{make([]int, last+1), make([]int, last+1)}
		for k := range last + 1 {
			out[0][k] = at(k, -1)
			out[1][k] = out[0][k]
			if k > 0 && k < last {
				out[1][k] = at(k, 1)
			}
		}
		return out
	}
	// mouth[i][j] is the crossing where m[0] has the sign i and m[1] the sign j.
	var mouth [2][2][]int
	mouth[0] = around(func(k int, sign float64) int {
		return vertex(b.o.Add(b.e.Scale(b.x[k])).Sub(b.f[0].Scale(b.w[k])).Add(b.f[1].Scale(sign*b.w[k])), b.mouth)
	})
	mouth[1] = around(func(k int, sign float64) int {
		if k == 0 || k == last {
			return mouth[0][0][k]
		}
		return vertex(b.o.Add(b.e.Scale(b.x[k])).Add(b.f[0].Scale(b.w[k])).Add(b.f[1].Scale(sign*b.w[k])), b.mouth)
	})
	hand := b.e.Dot(b.f[0].Cross(b.f[1])) > 0
	for i := range 2 {
		// The other coordinate grows along this bar's axis when up.
		up := b.f[1-i].Dot(b.d[i]) > 0
		// crossing is the mouth at this bar's own sign own and the other's sign side.
		crossing := func(own, side int) []int {
			if i == 0 {
				return mouth[own][side]
			}
			return mouth[side][own]
		}
		out := hand == (i == 0) // a strip on the side of a positive coordinate faces out
		if common {
			for own := range 2 {
				b.strip(crossing(own, 0), crossing(own, 1), out == (own == 1), Face{i, Wall})
			}
			continue
		}
		for side := range 2 {
			end := side
			if !up {
				end = 1 - side
			}
			centre := b.c[i].Add(b.d[i].Scale(b.level[i][end]))
			rim := around(func(k int, sign float64) int {
				return vertex(centre.Add(b.a[i].Scale(b.x[k])).Add(b.b[i].Scale(sign*b.w[k])), b.rim)
			})
			for own := range 2 {
				b.strip(crossing(own, side), rim[own], out == (own == side), Face{i, Wall})
			}
			b.strip(rim[0], rim[1], out == (side == 0), Face{i, Low + Part(end)})
		}
	}
}

// strip joins two lines of corners station by station. It turns the facets round unless forward.
func (b *builder) strip(from, to []int, forward bool, face Face) {
	for k := range len(from) - 1 {
		for _, t := range [2][3]int{{from[k], from[k+1], to[k+1]}, {from[k], to[k+1], to[k]}} {
			if t[0] == t[1] || t[1] == t[2] || t[2] == t[0] {
				continue
			}
			if !forward {
				t[1], t[2] = t[2], t[1]
			}
			b.mesh.Tris, b.mesh.Src = append(b.mesh.Tris, t), append(b.mesh.Src, face)
		}
	}
}
