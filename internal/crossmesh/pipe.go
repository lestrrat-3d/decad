package crossmesh

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/triangulation"
)

// pipe is what a mesh of joined bars less joined bores was put together from. The faces of inner come after those of
// outer, and its ends that open a bar have no facets.
type pipe struct{ outer, inner *Mesh }

// BuildPipe meshes the union of bars outer less the union of bores inner (agent-docs/bored-shaft-design.md, "Pipes"). Each
// has its chord tolerances as BuildBars takes them, and rings names the flat ends that the bores open.
//
// Both unions are meshed alone, and inner's facets turned round. An opened end is the plane polygon between the two rims
// there. With every corner at its true place it is outer's end less inner's, so the errors of the two meshes add up, and the
// rings add only what the corners' move to their held places sweeps.
func BuildPipe(ctx context.Context, outer, inner boredshaft.Model, rings [][2]boredshaft.Ring, outerTol, innerTol []float64) (*Mesh, error) {
	o, err := BuildBars(ctx, outer, false, outerTol)
	if err != nil {
		return nil, err
	}
	in, err := BuildBars(ctx, inner, false, innerTol)
	if err != nil {
		return nil, err
	}
	first := len(o.Verts)
	m := &Mesh{Verts: slices.Concat(o.Verts, in.Verts), Bound: slices.Concat(o.Bound, in.Bound), Facets: slices.Clone(o.Facets),
		Rims: o.Rims, Volume: o.Volume + in.Volume, Area: o.Area + in.Area, Rest: o.Rest + in.Rest, move: max(o.move, in.move),
		Cells: slices.Concat(o.Cells, in.Cells), bars: true, pipe: &pipe{outer: o, inner: in}}
	for _, facets := range in.Facets {
		turned := make([][3]int, len(facets))
		for i, t := range facets {
			turned[i] = [3]int{first + t[0], first + t[2], first + t[1]}
		}
		m.Facets = append(m.Facets, turned)
	}
	var added [][3]int
	for i, pair := range rings {
		for k, ring := range pair {
			if !ring.Open {
				continue
			}
			end, hole := endFace(ring.Bar, ring.End), len(o.Facets)+endFace(i, k)
			facets, err := m.ring(ctx, m.Facets[end], m.Facets[hole])
			if err != nil {
				return nil, err
			}
			m.Facets[end], m.Facets[hole] = facets, nil
			added = append(added, facets...)
		}
	}
	for _, t := range added {
		p, u, v := m.Verts[t[0]], m.Verts[t[1]], m.Verts[t[2]]
		m.Area += 2*m.move*(u.Sub(p).Len()+v.Sub(u).Len()+p.Sub(v).Len()) + 16*m.move*m.move
	}
	area, err := proofbound.PerturbedAreaUpperWithBudget(proofbound.NewWorkBudget(ctx), m.Verts, added, m.move)
	if err != nil {
		return nil, err
	}
	swept := proofbound.SweptVolumeAllow(m.move, area)
	m.Volume, m.Rest, m.Area = up(m.Volume+swept), up(m.Rest+swept), up(m.Area)
	if proofbound.IsNonFinite(m.Volume + m.Area) {
		return nil, declined("the mesh has no finite bound")
	}
	return m, nil
}

// endFace is the face of a union's mesh that is the flat end of one of its bars, by the numbers of [boredshaft.Ring].
func endFace(bar, end int) int {
	if bar == 0 {
		return Start + end
	}
	return FirstBore + barFaces*(bar-1) + nearEnd + end
}

// ring is the flat face end without hole, a turned face in the same plane.
func (m *Mesh) ring(ctx context.Context, end, hole [][3]int) ([][3]int, error) {
	rim, ok := outline(end)
	inner, closed := outline(hole)
	if !ok || !closed {
		return nil, declined("a flat end has no single rim")
	}
	var normal r3.Vec
	for _, t := range end {
		normal = normal.Add(m.Verts[t[1]].Sub(m.Verts[t[0]]).Cross(m.Verts[t[2]].Sub(m.Verts[t[0]])))
	}
	o := m.Verts[rim[0]]
	frame, err := r3.NewFrame(o, m.Verts[rim[1]].Sub(o), normal.Cross(m.Verts[rim[1]].Sub(o)))
	if err != nil {
		return nil, declined("a flat end has no plane")
	}
	corners := slices.Concat(rim, inner)
	points, place := make([]triangulation.Point2, len(corners)), make([]int, len(corners))
	for i, v := range corners {
		d := m.Verts[v].Sub(o)
		points[i], place[i] = triangulation.Point2{U: d.Dot(frame.U()), V: d.Dot(frame.V())}, i
	}
	loops := [][]int{place[:len(rim)], place[len(rim):]}
	if !(triangulation.SignedLoopArea(points, loops[0]) > 0) || !(triangulation.SignedLoopArea(points, loops[1]) < 0) {
		return nil, declined("a rim runs the wrong way")
	}
	for _, i := range loops[1] {
		if !inside(points, loops[0], points[i]) {
			return nil, declined("a bore's rim leaves the bar's end")
		}
	}
	tris, err := triangulation.Triangulate(ctx, points, loops)
	if err != nil {
		return nil, err
	}
	out := make([][3]int, len(tris))
	for i, t := range tris {
		out[i] = [3]int{corners[t[0]], corners[t[1]], corners[t[2]]}
	}
	return out, nil
}

// outline walks the boundary of a flat face's facets. It is false where that is not one loop.
func outline(facets [][3]int) ([]int, bool) {
	next := map[int]int{}
	inner := map[[2]int]bool{}
	for _, t := range facets {
		for i := range t {
			inner[[2]int{t[(i+1)%3], t[i]}] = true
		}
	}
	for _, t := range facets {
		for i := range t {
			if from, to := t[i], t[(i+1)%3]; !inner[[2]int{from, to}] {
				if _, twice := next[from]; twice {
					return nil, false
				}
				next[from] = to
			}
		}
	}
	if len(next) < 3 {
		return nil, false
	}
	var loop []int
	for v := facets[0][0]; len(loop) < len(next); {
		loop = append(loop, v)
		to, ok := next[v]
		if !ok || to == facets[0][0] && len(loop) < len(next) {
			return nil, false
		}
		v = to
	}
	return loop, true
}

// face is the face of m that f stands for, where before are the faces of its body ahead of f. The bores' walls are the
// faces whose material is outside them.
func (p *pipe) face(f *topo.Face, before []*topo.Face) int {
	of, first := p.outer, 0
	if f.Reversed {
		of, first = p.inner, len(p.outer.Facets)
	}
	var alike []*topo.Face
	for _, g := range before {
		if g.Reversed == f.Reversed {
			alike = append(alike, g)
		}
	}
	if _, flat := f.Surface.(surfacegeom.Plane); flat && f.Reversed {
		return first + len(of.Facets) // Body declines it
	}
	return first + of.barFace(f, alike)
}
