package cutshape

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// BlendEdges removes straight subdivisions of the same cylinder from a blend
// query on a rounded slab cut. When the query picks only subdivisions, keep
// the original edges so replay cannot choose a material edge by itself.
func BlendEdges(body *topo.Body, picked []*topo.Edge) []*topo.Edge {
	rec, ok := body.ReadPayload().(breprecord.Payload)
	if !ok || !rec.SlabCut || rec.SectionDelta() == 0 {
		return picked
	}
	walls := make(map[string]breprecord.Face)
	for _, f := range rec.Faces {
		if f.WallCarrier.Radius > 0 {
			walls[f.Role] = f
		}
	}
	wall := func(f *topo.Face) (breprecord.Face, bool) {
		for _, origin := range f.Origins {
			if rec, ok := walls[origin.Role]; ok && origin.Producer == body.Origin.Producer {
				return rec, true
			}
		}
		return breprecord.Face{}, false
	}
	subdivision := func(edge *topo.Edge) bool {
		if _, line := edge.Curve.(surfacegeom.Line3); !line || len(edge.Faces) != 2 {
			return false
		}
		a, aok := wall(edge.Faces[0])
		b, bok := wall(edge.Faces[1])
		if !aok || !bok || a.Frame != b.Frame || a.Sweep != b.Sweep || a.WallCarrier != b.WallCarrier {
			return false
		}
		p, pok := a.Wall.(sectionrecord.ArcSeg)
		q, qok := b.Wall.(sectionrecord.ArcSeg)
		return pok && qok && (p.TEnd > p.TStart) == (q.TEnd > q.TStart) &&
			(p.Start == q.End || p.End == q.Start)
	}
	work := slices.DeleteFunc(slices.Clone(picked), subdivision)
	if len(work) == 0 {
		return picked
	}
	return work
}
