package compositemesh

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/keptmesh"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// places collects where the spans' errors lie (agent-docs/tessellation-design.md §2.1) and which facets hold which part
// of their area slack (§10.2), on the composite mesh's facets. The composite body is the spans laid end to end, so a
// point on which it and its mesh differ is one on which some span and that span's mesh differ, or one the station welds
// swept.
type places struct {
	cells []topo.ErrorCell
	rest  float64
	runs  []topo.SlackRun
}

// add takes one span's record. at holds the composite facet of each facet of piece, -1 for a dropped cap's, vertex the
// composite vertex of each vertex of piece, and swept the volume the span's welds moved.
func (p *places) add(piece *topo.Mesh, at, vertex []int, swept float64) {
	if e := piece.Located.Of(piece.Vertices, piece.Triangles, piece.VolSymDiff); e != nil {
		p.cells = append(p.cells, e.Cells...)
		p.rest = proofbound.AbsSumUpper(p.rest, e.Rest, swept)
	} else {
		// A span with no error keeps its cell too, so the count does not turn on how its placement rounds.
		box := topo.BoxOf(piece.Vertices...).Grown(piece.Bound)
		p.cells = append(p.cells, topo.ErrorCell{Box: box, Volume: piece.VolSymDiff})
		p.rest = proofbound.AbsSumUpper(p.rest, swept)
	}
	for _, run := range piece.Runs.Stated(piece.Triangles, piece.AreaSlack) {
		p.addRun(run, at, vertex)
	}
}

// addRun restates run on the composite facets. A group whose facets are not all kept, or not kept together, is left
// out: its share then belongs to no facet, and every reading charges it.
func (p *places) addRun(run topo.SlackRun, at, vertex []int) {
	var out topo.SlackRun
	flush := func() {
		if out.Count > 0 {
			p.runs = append(p.runs, out)
		}
		out.Count = 0
	}
	for g := range run.Count {
		t := run.First + g*run.Size
		first, whole := at[t], true
		for k := range run.Size {
			whole = whole && at[t+k] >= 0 && at[t+k] == first+k
		}
		if !whole {
			flush()
			continue
		}
		if out.Count > 0 && first == out.First+out.Count*out.Size {
			out.Count++
			continue
		}
		flush()
		out = run
		out.First, out.Count = first, 1
		if run.Along {
			for k := range 2 {
				out.Low[k], out.High[k] = vertex[run.Low[k]], vertex[run.High[k]]
				if out.Low[k] < 0 || out.High[k] < 0 {
					out.Count = 0
				}
			}
		}
	}
	flush()
}

// located is the composite mesh's error record, nil where the cells pass the ceiling. It serves only the operation that
// reads this mesh (topo.LocatedError.Here): the spans' cells and the rest, added up again through a later record, could
// exceed the mesh's one figure, and the rest would reach past the mesh's box.
func (p *places) located(m *topo.Mesh) *topo.LocatedError {
	e := topo.NewLocatedError(m.Vertices, m.Triangles, m.VolSymDiff, p.cells, p.rest)
	if e != nil {
		e.Here = true
	}
	return e
}

// moved restates source, the record of a mesh placed by from, for mesh, that mesh placed by to. move is that move and
// volume the source's total. It is nil where the record cannot be carried.
//
// The exact map L = to·from⁻¹ carries the source's mesh and body along together, so it carries each part of the error
// from its cell to the cell's image. What the vertices' shift sweeps beyond that is in the total, and joins Rest.
func moved(ctx context.Context, source *topo.LocatedError, mesh *topo.Mesh, from, to r3.Transform,
	move keptmesh.Move, volume float64) *topo.LocatedError {
	least := proof.FloatRat(volume)
	back, err := from.Inverse()
	if err != nil || least == nil {
		return nil
	}
	point := func(p r3.Vec) r3.Vec { return to.Apply(back.ApplyDir(p.Sub(from.Translation()))) }
	// |det L| is at most this (keptmesh.Move.SymDiff).
	factor := proofbound.AbsSumUpper(1, proofbound.ProductUpper(8, move.Stretch))
	e, err := source.Image(proofbound.NewWorkBudget(ctx), mesh.Vertices, mesh.Triangles, mesh.VolSymDiff,
		point, func(b topo.Box) float64 { return pointMiss(b, from.Translation(), to.Translation(), move.Stretch) }, factor, least)
	if err != nil {
		return nil
	}
	return e
}

// pointMiss bounds how far moved's point lands from the exact image under to·from⁻¹ for every point p of b. out and in
// are the translations of from and to, and stretch is at least the sum of the two defects keptmesh.Move charges.
//
// Let A and B be the linear parts and r = p − out, no longer than R, the sum of the magnitudes. AᵀA = I + E with
// |E| ≤ stretch and ≤ 1/2, so the transpose the inverse holds differs from A⁻¹ by |E·A⁻¹| ≤ 2·stretch, which costs
// 2·stretch·R. B makes that at most 4·stretch·R. The rest is rounding: of r, of Aᵀ·r, which B again at most doubles,
// and of the last map. Each is a few float operations on terms of at most 4·R and |in| in all, far under 2⁻⁴⁰ of them.
func pointMiss(b topo.Box, out, in r3.Vec, stretch float64) float64 {
	reach := proofbound.AbsSumUpper(max(-b.Lo.X, b.Hi.X), max(-b.Lo.Y, b.Hi.Y), max(-b.Lo.Z, b.Hi.Z), out.X, out.Y, out.Z)
	return proofbound.AbsSumUpper(proofbound.ProductUpper(proofbound.ProductUpper(4, stretch), reach),
		proofbound.ProductUpper(0x1p-40, proofbound.AbsSumUpper(proofbound.ProductUpper(4, reach), in.X, in.Y, in.Z)))
}
