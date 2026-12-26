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
// Each wall is meshed as a bored shaft's is, with lines of its own, and the hole's facets are then turned round. A bore's
// wall runs from a mouth on one of them to a mouth on the other.
func BuildTube(ctx context.Context, outer, inner boredshaft.Model, piece func(*topo.Face) int, hollow float64,
	tol []float64) (*Mesh, error) {
	o, err := newBuilder(outer, tol)
	if err != nil {
		return nil, err
	}
	in, err := newBuilder(inner, tol)
	if err != nil {
		return nil, err
	}
	in.store, in.wall = o.store, len(o.out.Facets)
	o.out.Facets = append(o.out.Facets, nil)
	o.rimCorners()
	in.rimCorners()
	o.out.Rims = 2 * (o.n + in.n)
	o.out.tube = &tubed{piece: piece, hollow: hollow, top: o.n, hole: in.wall}
	annuli(o, in)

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
	return o.walls(ctx, budget)
}

// annuli adds the flat ends, a strip of facets from one rim to the other that takes its next corner from whichever rim
// has the next one in angle.
func annuli(o, in *builder) {
	angle := func(b *builder, j int) float64 { return b.off + float64(j)*b.step }
	corner := func(b *builder, j, end int) int { return b.on[j%b.n][end] }
	// first is the hole's line nearest in angle to the pipe's first one.
	first := int(math.Round((o.off - in.off) / in.step))
	first = (first%in.n + in.n) % in.n
	turn := math.Remainder(angle(in, first)-angle(o, 0), 2*math.Pi) - (angle(in, first) - angle(o, 0))
	for j, k := 0, 0; j < o.n || k < in.n; {
		// a, b and c run counterclockwise seen from the far end.
		var a, b, c [2]int // each corner at the near end and at the far one
		at := func(w *builder, line int) [2]int { return [2]int{corner(w, line, 0), corner(w, line, 1)} }
		a, c = at(o, j), at(in, first+k)
		if k == in.n || j < o.n && angle(o, j+1) < angle(in, first+k+1)+turn {
			b, j = at(o, j+1), j+1
		} else {
			b, k = at(in, first+k+1), k+1
		}
		o.tri(Start, c[0], b[0], a[0], r3.Vec{}, 0, [3]float64{})
		o.tri(End, a[1], b[1], c[1], r3.Vec{}, 0, [3]float64{})
	}
}
