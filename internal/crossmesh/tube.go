package crossmesh

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// tubed tells the faces of a bored pipe apart. Its Facets are the outer wall, the two ends, the two walls of each bore,
// the one on the near side of the hollow first, and the hole's wall last.
type tubed struct {
	piece  func(*topo.Face) int // the bore wall a face is, or -1
	hollow float64              // the radius of the hole's face
	top    int                  // a corner of the outer rim at the far end
	hole   int                  // the entry in Facets of the hole's wall
}

func (t *tubed) face(verts []r3.Vec, f *topo.Face) int {
	switch s := f.Surface.(type) {
	case surfacegeom.Plane:
		o, n := s.Frame.Origin(), s.Frame.N()
		if math.Abs(verts[0].Sub(o).Dot(n)) < math.Abs(verts[t.top].Sub(o).Dot(n)) {
			return Start
		}
		return End
	case surfacegeom.Cylinder:
		if p := t.piece(f); p >= 0 {
			return FirstBore + p
		}
		if s.Radius.Base() != t.hollow {
			return Wall
		}
	}
	return t.hole
}

// BuildTube meshes a pipe with bores through its walls (agent-docs/bored-shaft-design.md §8). outer and inner are its two
// walls, piece and hollow as Mesh.Body reads them, and tol the chord tolerance of the pipe and then that of each bore.
//
// Each wall is meshed as a bored shaft's is, both with lines at the same angles, and the hole's facets are then turned
// round. A bore's wall runs from a mouth on one of them to a mouth on the other.
//
// The mesh's held check runs here, so that a mesh it would refuse later is refused while the Boolean can still take the
// body.
func BuildTube(ctx context.Context, outer, inner boredshaft.Model, piece func(*topo.Face) int, hollow float64,
	tol []float64) (*Mesh, error) {
	// The pipe's wall, the larger circle, asks at least as many lines as the hole's.
	n, sag, err := chords(outer.Radius.Hi, 0.9*tol[0], 8)
	if err != nil {
		return nil, err
	}
	m, inSag, err := chords(inner.Radius.Hi, 0.9*tol[0], n)
	if err != nil {
		return nil, err
	}
	if m != n {
		return nil, declined("the pipe's two walls take different lines")
	}
	o, in := lined(outer, tol, n, sag), lined(inner, tol, n, inSag)
	o.turnLines(in)
	in.store, in.wall = o.store, len(o.out.Facets)
	o.out.Facets = append(o.out.Facets, nil)
	o.rimCorners()
	in.rimCorners()
	o.out.Rims = 2 * (o.n + in.n)
	o.out.tube = &tubed{piece: piece, hollow: hollow, top: o.n, hole: in.wall}
	if err := annuli(o, in); err != nil {
		return nil, err
	}

	budget := proofbound.NewWorkBudget(ctx)
	for i, c := range outer.Cuts {
		for side := range sides {
			if stops(c, side) {
				continue // the bore ends in the hollow, short of this wall
			}
			// The rail farther along the bore's axis comes first: the outer mouth on the far side, the inner one on the near.
			ends, face := rails{{b: o, cut: c}, {b: in, cut: inner.Cuts[i]}}, FirstBore+2*i+1
			if side == 1 {
				ends = rails{{b: in, cut: inner.Cuts[i], side: 1}, {b: o, cut: c, side: 1}}
				face--
			}
			at, err := o.stations(ends, tol[i+1])
			if err != nil {
				return nil, err
			}
			ring, err := mouths(ends, at, [2]bool{})
			if err != nil {
				return nil, err
			}
			if err := o.ruled(budget, face, ends, at, ring); err != nil {
				return nil, err
			}
		}
	}

	for j := range in.n {
		if err := in.cell(ctx, j); err != nil {
			return nil, err
		}
	}
	for i := range o.out.Facets[in.wall] {
		slices.Reverse(o.out.Facets[in.wall][i][:])
	}
	if err := in.slivers(budget); err != nil {
		return nil, err
	}
	mesh, err := o.walls(ctx, budget)
	if err != nil {
		return nil, err
	}
	if err := mesh.Check(ctx); err != nil {
		if ctx.Err() != nil {
			return nil, ctx.Err()
		}
		return nil, declined("the facets are not proven apart")
	}
	mesh.checked = true
	return mesh, nil
}

// annuli adds the flat ends, a strip of two facets between each two neighbouring lines.
//
// The two rims have their corners at the same angles, so the hole's lies inside the pipe's. Every facet must still turn the
// way its end does, which fails where the wall is as thin as the corners' move: the mesh is then left to the Boolean.
func annuli(o, in *builder) error {
	at := func(w *builder, line int) [2]int { return [2]int{w.on[line%w.n][0], w.on[line%w.n][1]} }
	for j := range o.n {
		a, b, c, d := at(o, j), at(o, j+1), at(in, j), at(in, j+1)
		// a, b and c of each run counterclockwise seen from the far end.
		for _, f := range [2][3][2]int{{a, b, c}, {b, d, c}} {
			if !o.turns(f[0], f[1], f[2]) {
				return declined("the rims of a flat end come too near each other")
			}
			o.tri(Start, f[2][0], f[1][0], f[0][0], r3.Vec{}, 0, [3]float64{})
			o.tri(End, f[0][1], f[1][1], f[2][1], r3.Vec{}, 0, [3]float64{})
		}
	}
	return nil
}

// turns reports whether the facets a, b and c of both flat ends run counterclockwise seen from the far end by more than
// the corners' move and the rounding can undo.
func (b *builder) turns(a, c, d [2]int) bool {
	for end := range 2 {
		p, u, v := b.at[a[end]], b.at[c[end]], b.at[d[end]]
		longest := max(u.Sub(p).Len(), v.Sub(u).Len(), p.Sub(v).Len())
		slack := 2*b.move + 1e-12*p.Len()
		if !(u.Sub(p).Cross(v.Sub(p)).Z > 4*slack*longest+16*slack*slack) {
			return false
		}
	}
	return true
}
