package crossmesh

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/prismtess"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// slantStations is the most corners a slanted hole's rim takes.
const slantStations = 4096

// SlantHost builds the prism p cuts through, for BuildSlant to mesh.
func SlantHost(ctx context.Context, env topo.Env, p boredshaft.Slant) (*topo.Body, error) {
	host, err := p.Target.Placed(ctx, env, p.Target.Xform)
	if err != nil {
		return nil, err
	}
	host.Payload = p.Target
	return host, nil
}

// BuildSlant meshes the prism host with p's slanted hole through it. It keeps host's own mesh but for the two caps, and
// joins the two elliptic rims along the hole's own straight lines, so each strip of the wall is a flat parallelogram and
// what the mesh misses of the hole is the slice between the ellipse and its inscribed polygon, the same at every height.
// tol is the chord tolerance of the host and then of the hole's tool. role names the wall roles of host's prism.
func BuildSlant(ctx context.Context, p boredshaft.Slant, host *topo.Body, role func(int, int) string,
	tol []float64) (*Mesh, error) {
	pp, ok := host.Payload.(prismrecord.Payload)
	if !ok {
		return nil, declined("the target is not a plain prism")
	}
	s, err := p.Read()
	if err != nil {
		return nil, err
	}
	mesh, err := prismtess.Build(ctx, host, pp, role, 0.9*tol[0], true, nil, 0)
	if err != nil {
		return nil, err
	}
	located := mesh.Located.Of(mesh.Vertices, mesh.Triangles, mesh.VolSymDiff)
	if !mesh.SymDiffOK || located == nil && mesh.VolSymDiff != 0 {
		return nil, declined("the target's mesh states no volume error")
	}
	// A mesh of flat faces alone may state no place for an error it does not have.
	if located == nil {
		located = &topo.LocatedError{}
	}

	// A chord over an angle 2π/n lies within semi·(1−cos(π/n)) of the ellipse, semi being the major semi-axis.
	radius, semi := s.Radius.Hi, up(s.Radius.Hi*s.Stretch.Hi)
	want := 0.9 * tol[1]
	if !(want > 0) {
		return nil, declined("the hole has no chord tolerance")
	}
	n := 8
	if want < semi {
		n = max(n, int(math.Ceil(math.Pi/math.Acos(1-want/semi))))
	}
	if n > slantStations {
		return nil, declined("the hole needs too many chords")
	}
	step := 2 * math.Pi / float64(n)
	half := up(math.Pi / float64(n))
	// 1−cos x ≤ x²/2 and 1−sin x/x ≤ x²/6.
	sag := up(semi * up(half*half/2))
	short := up(up(up(2*half)*up(2*half)) / 6)

	out := &Mesh{Verts: slices.Clone(mesh.Vertices), Volume: mesh.VolSymDiff, Area: mesh.AreaSlack,
		Cells: slices.Clone(located.Cells)}
	if out.Bound, err = topobuild.VertexBounds(mesh); err != nil {
		return nil, err
	}

	// The major axis runs along the lean, and the minor one across it, the two in the rim's counterclockwise order.
	lean := [2]float64{s.Lean[0].Lo + s.Lean[0].Width()/2, s.Lean[1].Lo + s.Lean[1].Width()/2}
	long := math.Hypot(lean[0], lean[1])
	major := [2]float64{lean[0] / long, lean[1] / long}
	stretch := math.Sqrt(1 + long*long)
	mid := s.Radius.Lo + s.Radius.Width()/2
	move := 0.0
	var rims [2][]int
	for side, w := range [2]intervaljet.Interval{{}, intervaljet.Point(s.Height)} {
		for i := range n {
			sin, cos := math.Sincos(step * float64(i))
			along, across := mid*stretch*cos, mid*sin
			offset := [2]float64{along*major[0] - across*major[1], along*major[1] + across*major[0]}
			slack := up(0x1p-44*(semi+1) + 4*s.Radius.Width()*s.Stretch.Hi + 4*semi*(s.Lean[0].Width()+s.Lean[1].Width()))
			pad := intervaljet.Interval{Lo: -slack, Hi: slack}
			at, bound := s.World(s.Center[side][0].Add(intervaljet.Point(offset[0])).Add(pad),
				s.Center[side][1].Add(intervaljet.Point(offset[1])).Add(pad), w)
			rims[side] = append(rims[side], len(out.Verts))
			// A corner's bound covers the facets at it, which stand off the wall by up to sag.
			out.Verts, out.Bound = append(out.Verts, at), append(out.Bound, up(sag+2*bound))
			move = max(move, bound)
		}
	}
	out.remade = slices.Concat(rims[0], rims[1])

	faces := topobuild.Faces(host)
	facets := map[*topo.Face][][3]int{}
	for t, f := range mesh.Source {
		facets[f] = append(facets[f], mesh.Triangles[t])
	}
	capped := 0
	for i, f := range faces {
		tris := facets[f]
		if len(tris) == 0 {
			return nil, declined("a face of the target has no facets")
		}
		// A cap is flat along the sweep, and takes the rim at its own height.
		low, high := math.Inf(1), math.Inf(-1)
		for _, t := range tris {
			for _, v := range t {
				z := s.Local(out.Verts[v]).Z
				low, high = min(low, z), max(high, z)
			}
		}
		if high-low < s.Height/2 {
			side := 0
			if low > s.Height/2 {
				side = 1
			}
			loops := boundary(tris)
			if len(loops) != 1 {
				return nil, declined("a cap of the target has no single outline")
			}
			if tris, err = out.flat(ctx, tris, append(loops, slices.Clone(rims[side]))); err != nil {
				return nil, err
			}
			capped++
		}
		out.Facets = append(out.Facets, tris)
		out.order = append(out.order, i)
	}
	if capped != 2 {
		return nil, declined("the target has no two caps")
	}

	// The wall faces into the hole.
	budget := proofbound.NewWorkBudget(ctx)
	segment := up(up(math.Pi*up(radius*radius)) * s.Stretch.Hi * short)
	sliver := up(segment * s.Height / float64(n) * (1 + 0x1p-40))
	wall := make([][3]int, 0, 2*n)
	for i := range n {
		j := (i + 1) % n
		b0, b1, t0, t1 := rims[0][i], rims[0][j], rims[1][i], rims[1][j]
		wall = append(wall, [3]int{b0, t0, t1}, [3]int{b0, t1, b1})
		if out.Cells, err = topo.AppendSliver(budget, out.Cells, out.Verts[b0], out.Verts[b1], out.Verts[t0], out.Verts[t1],
			up(sag+2*move), sliver, 4); err != nil {
			return nil, err
		}
	}
	out.order = append(out.order, len(out.Facets))
	out.Facets = append(out.Facets, wall)
	out.Volume = proofbound.AbsSumUpper(out.Volume, up(sliver*float64(n)))
	// The wall's perimeter and each cap's hole fall short by their own shares, and the corners may move.
	out.Area = proofbound.AbsSumUpper(out.Area, up(up(2*math.Pi*radius)*s.Height*s.Stretch.Hi*short), up(2*segment))
	area, err := proofbound.PerturbedAreaUpperWithBudget(budget, out.Verts, slices.Concat(out.Facets...), move)
	if err != nil {
		return nil, err
	}
	rounding := proofbound.SweptVolumeAllow(move, area)
	out.Rest = proofbound.AbsSumUpper(located.Rest, rounding)
	out.Volume = proofbound.AbsSumUpper(out.Volume, rounding)
	out.Rims = len(out.Verts)
	if proofbound.IsNonFinite(out.Volume + out.Area) {
		return nil, declined("the mesh has no finite bound")
	}
	return out, nil
}
