package crossmesh

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/prismtess"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/triangulation"
)

// HoleHost builds the target of p from its record where the body stands now, for BuildHole.
func HoleHost(ctx context.Context, env topo.Env, p boredshaft.Holes) (*topo.Body, error) {
	host, err := p.Target.Placed(ctx, env, p.Target.Xform)
	if err != nil {
		return nil, err
	}
	host.Payload = p.Target
	return host, nil
}

// BuildHole meshes the prism host with d's bore crossing one of its round holes. It takes host's own mesh, keeps every face
// but the crossed hole's wall, the face the bore enters by and the two faces the hole ends in, and meshes the bore and the
// two pieces of the hole's wall as BuildBars meshes joined bars, turned inside out. tol is the chord tolerance of the bore
// and then of the host. role names the wall roles of host's prism.
func BuildHole(ctx context.Context, d boredshaft.HoleDrilling, host *topo.Body, role func(int, int) string, tol []float64) (*Mesh, error) {
	pp, ok := host.Payload.(prismrecord.Payload)
	if !ok {
		return nil, declined("the target is not a plain prism")
	}
	mesh, err := prismtess.Build(ctx, host, pp, role, 0.9*tol[1], true, nil, 0)
	if err != nil {
		return nil, err
	}
	located := mesh.Located.Of(mesh.Vertices, mesh.Triangles, mesh.VolSymDiff)
	if !mesh.SymDiffOK || located == nil {
		return nil, declined("the target's mesh states no volume error")
	}
	b, err := newBuilder(d.Model, tol)
	if err != nil {
		return nil, err
	}
	b.out.Facets = make([][][3]int, FirstBore+barFaces)
	if b.out.Bound, err = topobuild.VertexBounds(mesh); err != nil {
		return nil, err
	}
	held := len(mesh.Vertices)
	b.out.Verts, b.at = slices.Clone(mesh.Vertices), make([]r3.Vec, held)
	b.out.Volume, b.out.Area, b.out.Cells = mesh.VolSymDiff, mesh.AreaSlack, slices.Clone(located.Cells)

	budget := proofbound.NewWorkBudget(ctx)
	b.rimCorners()
	if err := b.bar(budget, FirstBore, d.Model.Cuts[0], tol[1]); err != nil {
		return nil, err
	}
	// The floor is a fan over its rim, and the mouth in the entry face is that face's to fill.
	rims := [2][]int{}
	for j := range b.n {
		rims[0], rims[1] = append(rims[0], b.on[j][0]), append(rims[1], b.on[j][1])
	}
	var floor [][3]int
	for i := 1; i+1 < b.n; i++ {
		x, y, z := rims[d.Floor][0], rims[d.Floor][i], rims[d.Floor][i+1]
		if d.Floor == 0 {
			y, z = z, y
		}
		floor = append(floor, [3]int{x, y, z})
	}
	out, err := b.walls(ctx, budget)
	if err != nil {
		return nil, err
	}
	out.Rest = proofbound.AbsSumUpper(out.Rest, located.Rest)

	// Every facet the builder made faces out of the bore or the hole, and the body lies on that side.
	turned := func(facets [][3]int) [][3]int {
		for i, t := range facets {
			facets[i] = [3]int{t[0], t[2], t[1]}
		}
		return facets
	}
	bore, floor := turned(out.Facets[Wall]), turned(floor)
	var pieces [2][][3]int
	var mouth [2][]int
	for side, kind := range [2]int{nearWall, farWall} {
		pieces[side] = turned(out.Facets[FirstBore+kind])
		if mouth[side], ok = outline(out.Facets[FirstBore+[2]int{nearEnd, farEnd}[side]]); !ok {
			return nil, declined("an end of the crossed hole has no single rim")
		}
	}

	faces := topobuild.Faces(host)
	facets := map[*topo.Face][][3]int{}
	for t, f := range mesh.Source {
		facets[f] = append(facets[f], mesh.Triangles[t])
	}
	if d.Wall >= len(faces) || d.Entry >= len(faces) {
		return nil, declined("the target has other faces than its record")
	}
	old := boundary(facets[faces[d.Wall]])
	if len(old) != 2 {
		return nil, declined("the crossed hole's wall has no two rims")
	}
	// Each of the host's rims is replaced by the new ring nearest it.
	middle := func(loop []int) r3.Vec {
		var sum r3.Vec
		for _, v := range loop {
			sum = sum.Add(out.Verts[v])
		}
		return sum.Scale(1 / float64(len(loop)))
	}
	replaced := 0
	for i, f := range faces {
		if i == d.Wall {
			continue
		}
		loops := boundary(facets[f])
		changed := false
		for at, loop := range loops {
			for _, rim := range old {
				if !same(loop, rim) {
					continue
				}
				side := 0
				if middle(rim).Sub(middle(mouth[1])).Len() < middle(rim).Sub(middle(mouth[0])).Len() {
					side = 1
				}
				loops[at], changed = mouth[side], true
				replaced++
			}
		}
		if i == d.Entry {
			loops, changed = append(loops, rims[1-d.Floor]), true
		}
		if changed {
			if facets[f], err = out.flat(ctx, facets[f], loops); err != nil {
				return nil, err
			}
		}
	}
	if replaced != 2 {
		return nil, declined("the crossed hole does not end in two faces")
	}

	var all [][][3]int
	for i, f := range faces {
		if i == d.Wall {
			all = append(all, pieces[0], pieces[1])
			continue
		}
		all = append(all, facets[f])
	}
	all = append(all, bore, floor)
	out.Facets, out.order = all, make([]int, len(all))
	for i := range out.order {
		out.order[i] = i
	}
	out.Rims = out.compact(held)
	return out, nil
}

// boundary walks the loops around a face's facets.
func boundary(facets [][3]int) [][]int {
	inner := map[[2]int]bool{}
	for _, t := range facets {
		for i := range t {
			inner[[2]int{t[(i+1)%3], t[i]}] = true
		}
	}
	next := map[int]int{}
	var starts []int
	for _, t := range facets {
		for i := range t {
			if from, to := t[i], t[(i+1)%3]; !inner[[2]int{from, to}] {
				next[from] = to
				starts = append(starts, from)
			}
		}
	}
	var loops [][]int
	for _, start := range starts {
		var loop []int
		for v, ok := start, true; ok; {
			var to int
			if to, ok = next[v]; ok {
				delete(next, v)
				loop, v = append(loop, v), to
			}
		}
		if len(loop) >= 3 {
			loops = append(loops, loop)
		}
	}
	return loops
}

// same reports whether two loops have the same corners.
func same(a, b []int) bool {
	if len(a) != len(b) {
		return false
	}
	x, y := slices.Clone(a), slices.Clone(b)
	slices.Sort(x)
	slices.Sort(y)
	return slices.Equal(x, y)
}

// flat triangulates the flat face that facets covered, within loops. The longest of them is the outline.
func (m *Mesh) flat(ctx context.Context, facets [][3]int, loops [][]int) ([][3]int, error) {
	var normal r3.Vec
	for _, t := range facets {
		normal = normal.Add(m.Verts[t[1]].Sub(m.Verts[t[0]]).Cross(m.Verts[t[2]].Sub(m.Verts[t[0]])))
	}
	if len(loops) == 0 || len(loops[0]) < 3 {
		return nil, declined("a flat face has no outline")
	}
	o := m.Verts[loops[0][0]]
	along := m.Verts[loops[0][1]].Sub(o)
	frame, err := r3.NewFrame(o, along, normal.Cross(along))
	if err != nil {
		return nil, declined("a flat face has no plane")
	}
	var corners []int
	var points []triangulation.Point2
	var placed [][]int
	outer, widest := 0, 0.0
	for i, loop := range loops {
		var place []int
		for _, v := range loop {
			d := m.Verts[v].Sub(o)
			place = append(place, len(corners))
			corners = append(corners, v)
			points = append(points, triangulation.Point2{U: d.Dot(frame.U()), V: d.Dot(frame.V())})
		}
		if area := math.Abs(triangulation.SignedLoopArea(points, place)); area > widest {
			outer, widest = i, area
		}
		placed = append(placed, place)
	}
	ordered := [][]int{placed[outer]}
	for i, place := range placed {
		if i != outer {
			ordered = append(ordered, place)
		}
	}
	for i, place := range ordered {
		if (triangulation.SignedLoopArea(points, place) > 0) != (i == 0) {
			slices.Reverse(place)
		}
	}
	tris, err := triangulation.Triangulate(ctx, points, ordered)
	if err != nil {
		return nil, err
	}
	out := make([][3]int, len(tris))
	for i, t := range tris {
		out[i] = [3]int{corners[t[0]], corners[t[1]], corners[t[2]]}
	}
	return out, nil
}

// compact drops the corners that no facet uses, and returns how many of the first held ones stay.
func (m *Mesh) compact(held int) int {
	used := make([]bool, len(m.Verts))
	for _, facets := range m.Facets {
		for _, t := range facets {
			used[t[0]], used[t[1]], used[t[2]] = true, true, true
		}
	}
	place := make([]int, len(m.Verts))
	n, kept := 0, 0
	for i := range m.Verts {
		if !used[i] {
			continue
		}
		place[i] = n
		m.Verts[n], m.Bound[n] = m.Verts[i], m.Bound[i]
		n++
		if i < held {
			kept = n
		}
	}
	m.Verts, m.Bound = m.Verts[:n], m.Bound[:n]
	for _, facets := range m.Facets {
		for i, t := range facets {
			facets[i] = [3]int{place[t[0]], place[t[1]], place[t[2]]}
		}
	}
	return kept
}
