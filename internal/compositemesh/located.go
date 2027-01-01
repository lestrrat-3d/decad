package compositemesh

import (
	"context"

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
		if piece.VolSymDiff > 0 {
			box := topo.BoxOf(piece.Vertices...).Grown(piece.Bound)
			p.cells = append(p.cells, topo.ErrorCell{Box: box, Volume: piece.VolSymDiff})
		}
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

// located is the composite mesh's error record, nil where the cells pass the ceiling.
func (p *places) located(m *topo.Mesh) *topo.LocatedError {
	return topo.NewLocatedError(m.Vertices, m.Triangles, m.VolSymDiff, p.cells, p.rest)
}

// moved restates source, the record of a mesh placed by from, for mesh, that mesh placed by to. off is how far a vertex
// of either may lie from its exact place, factor the most the move scales a volume and volume the source's total. It is
// nil where the record cannot be carried.
func moved(ctx context.Context, source *topo.LocatedError, mesh *topo.Mesh, from, to r3.Transform,
	off, factor, volume float64) *topo.LocatedError {
	relative, err := from.Inverse()
	if err == nil {
		relative, err = relative.Then(to)
	}
	if err != nil {
		return nil
	}
	least := proof.FloatRat(volume)
	if least == nil {
		return nil
	}
	e, err := source.Image(proofbound.NewWorkBudget(ctx), mesh.Vertices, mesh.Triangles, mesh.VolSymDiff,
		relative.Apply, func(b topo.Box) float64 {
			return proofbound.AbsSumUpper(off, topo.MapMiss(b, relative.Translation(), 1))
		}, factor, least)
	if err != nil {
		return nil
	}
	return e
}
