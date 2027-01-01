package crossmesh

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolvetess"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// BuildTurned meshes the turned solid host with the bores of m through its face wall, a whole round wall that m reads as its
// shaft. It takes host's own mesh and makes anew the strips of the wall that a mouth meets. tol is as for Build.
func BuildTurned(ctx context.Context, m boredshaft.Model, host *topo.Body, wall int, tol []float64) (*Mesh, error) {
	turned, ok := host.Payload.(revolveplan.Payload)
	if !ok || turned.OutlineDelta() != 0 {
		return nil, declined("the solid is not a plain turned one")
	}
	b, err := turnedBuilder(ctx, m, turned, tol)
	if err != nil {
		return nil, err
	}
	// Only the full level states the volume and area that the bounds start from.
	mesh, err := revolvetess.TessellateRevolveWithAngularCount(ctx, host, turned, 0.9*tol[0], revolvetess.VerifyAll, nil, b.n)
	if err != nil {
		return nil, err
	}
	located := mesh.Located.Of(mesh.Vertices, mesh.Triangles, mesh.VolSymDiff)
	if !mesh.SymDiffOK || located == nil {
		return nil, declined("the turned solid's mesh states no volume error")
	}
	if b.out.Bound, err = topobuild.VertexBounds(mesh); err != nil {
		return nil, err
	}
	b.out.Verts, b.at, b.out.Rims = slices.Clone(mesh.Vertices), make([]r3.Vec, len(mesh.Vertices)), len(mesh.Vertices)
	b.out.Volume, b.out.Area, b.out.Cells = mesh.VolSymDiff, mesh.AreaSlack, slices.Clone(located.Cells)

	faces := topobuild.Faces(host)
	facets := map[*topo.Face][][3]int{}
	for t, f := range mesh.Source {
		facets[f] = append(facets[f], mesh.Triangles[t])
	}
	for i, f := range faces {
		if i == wall {
			b.out.order = append(b.out.order, Wall)
			continue
		}
		b.out.order = append(b.out.order, len(b.out.Facets))
		b.out.Facets = append(b.out.Facets, facets[f])
	}
	if err := b.strip(facets[faces[wall]]); err != nil {
		return nil, err
	}
	budget := proofbound.NewWorkBudget(ctx)
	rims := slices.Clone(b.on) // a bore adds its corners to copies of these
	for i, c := range m.Cuts {
		b.out.order = append(b.out.order, FirstBore+2*i)
		if err := b.bore(budget, FirstBore+2*i, c, tol[i+1]); err != nil {
			return nil, err
		}
		if len(b.out.Facets[FirstBore+2*i+1]) != 0 {
			b.out.order = append(b.out.order, FirstBore+2*i+1)
		}
	}
	out, err := b.walls(ctx, budget)
	if err != nil {
		return nil, err
	}
	out.Rest = proofbound.AbsSumUpper(out.Rest, located.Rest)
	for j, next := range b.next {
		if next != nil {
			out.remade = append(append(out.remade, rims[j]...), rims[(j+1)%b.n]...)
		}
	}
	return out, nil
}

// turnedBuilder sets the lines of the wall where the turned solid's mesh has them. That mesh cannot turn its lines, so it gets a
// few more where a mouth's end would lie close beside one.
func turnedBuilder(ctx context.Context, m boredshaft.Model, turned revolveplan.Payload, tol []float64) (*builder, error) {
	res, err := revolvetess.ResolveRevolve(ctx, turned)
	if err != nil {
		return nil, err
	}
	counts, err := revolveplan.PlanCounts(revolveplan.CountInput{Resolution: res, Chord: 0.9 * tol[0],
		Phi0: turned.Phi0, Phi1: turned.Phi1, Full: turned.Full})
	if err != nil {
		return nil, err
	}
	first := m.Local(turned.Xform.Apply(res.Basis.A3.Add(res.Basis.E0.Scale(mid(m.Radius)))))
	for n := max(counts.Angular, 8); n < counts.Angular+24; n++ {
		b := lined(m, tol, n, tessellation.ChordSagitta(m.Radius.Hi, 2*math.Pi, n))
		b.off = math.Atan2(first.Y, first.X)
		if _, near := b.ends(); !near {
			b.setLines()
			return b, nil
		}
	}
	return nil, declined("a mouth ends on a line of the turned solid")
}

// strip reads the wall's facets, two for each of its strips and in the order round the axis, and measures how far its corners
// lie from their true places.
func (b *builder) strip(wall [][3]int) error {
	b.kept = make([][][3]int, b.n)
	if len(wall) != 2*b.n {
		return declined("the wall is not one strip between two rims")
	}
	line := func(v int) int {
		p := b.Local(b.out.Verts[v])
		j := int(math.Round((math.Atan2(p.Y, p.X) - b.off) / b.step))
		return (j%b.n + b.n) % b.n
	}
	for i := range b.n {
		one, two, next := wall[2*i], wall[2*i+1], wall[(2*i+2)%len(wall)]
		if one[0] != two[0] || one[2] != two[1] || next[0] != two[2] || next[1] != one[2] {
			return declined("the wall is not one strip between two rims")
		}
		from, to := line(one[0]), line(two[2])
		if (to+1)%b.n == from {
			b.kept[to] = wall[2*i : 2*i+2]
		} else if (from+1)%b.n == to {
			b.kept[from] = wall[2*i : 2*i+2]
		} else {
			return declined("the wall's lines are not evenly spaced")
		}
		rims := []int{one[0], one[1]}
		if b.Local(b.out.Verts[rims[0]]).Z > b.Local(b.out.Verts[rims[1]]).Z {
			slices.Reverse(rims)
		}
		b.on[from] = rims
		for k, z := range [2]iv{{}, b.Height} {
			p := [3]iv{b.Radius.Mul(b.lines[from][0]), b.Radius.Mul(b.lines[from][1]), z}
			held, moved := b.World(p)
			b.at[rims[k]] = r3.NewVec(mid(p[0]), mid(p[1]), mid(p[2]))
			b.move = max(b.move, up(moved+b.out.Verts[rims[k]].Sub(held).Len()))
		}
	}
	if !(b.move <= 0x1p-32*b.Radius.Lo) || slices.ContainsFunc(b.kept, func(k [][3]int) bool { return k == nil }) {
		return declined("the wall's lines are not where the solid's record has them")
	}
	return nil
}
