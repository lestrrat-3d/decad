package brepmodify

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/saddlecanal"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

func (s exteriorSources) exteriorRim(ctx context.Context, mesh *topo.Mesh, bottom float64) (
	[]saddlecanal.ExteriorOutlinePoint, error,
) {
	type edge struct{ end, label int }
	labels := make(map[*topo.Face]int, len(s.base.faces))
	for i, f := range s.base.faces {
		labels[f] = i
	}
	next := make(map[int]edge)
	start := -1
	for i, t := range mesh.Triangles {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		f := mesh.Source[i]
		if _, wall := s.base.walls[f]; !wall {
			continue
		}
		for j, a := range t {
			b := t[(j+1)%3]
			if mesh.Vertices[a].Z != bottom || mesh.Vertices[b].Z != bottom {
				continue
			}
			if _, found := next[a]; found {
				return nil, exteriorProofRefusal("the certified bottom outline branches")
			}
			next[a] = edge{end: b, label: labels[f]}
			if start < 0 || a < start {
				start = a
			}
		}
	}
	if start < 0 {
		return nil, exteriorProofRefusal("the certified bottom outline is empty")
	}
	rim := make([]saddlecanal.ExteriorOutlinePoint, 0, len(next))
	for cursor := start; ; {
		e, found := next[cursor]
		if !found || len(rim) >= len(next) {
			return nil, exteriorProofRefusal("the certified bottom outline is open")
		}
		rim = append(rim, saddlecanal.ExteriorOutlinePoint{Position: mesh.Vertices[cursor], Wall: e.label})
		cursor = e.end
		if cursor == start {
			break
		}
	}
	if len(rim) != len(next) {
		return nil, exteriorProofRefusal("the certified bottom outline has multiple walks")
	}
	return rim, nil
}

func (s exteriorSources) proveExteriorRim(mesh *topo.Mesh, spec saddlecanal.ExteriorShellSpec, lo, hi r3.Vec) error {
	rim := make([]saddlecanal.ExteriorRimChord, len(spec.BaseRim))
	for i, p := range spec.BaseRim {
		f := s.base.faces[p.Wall]
		bound, ok := mesh.FaceBound[f]
		walk, wall := s.base.walls[f]
		if !wall || !ok {
			return exteriorProofRefusal("a base rim chord cannot be paired with its certified wall")
		}
		rim[i] = saddlecanal.ExteriorRimChord{
			A: p.Position, B: spec.BaseRim[(i+1)%len(spec.BaseRim)].Position, Walk: walk, Bound: bound,
		}
	}
	o := s.base.prism.Frame.Origin()
	arcs := [2]int{s.base.walls[s.baseWalls[0]], s.base.walls[s.baseWalls[1]]}
	return spec.Chart.ProveExteriorWallWalks(s.base.prism.Profile.Outer,
		sectionrecord.Point2{U: o.X, V: o.Y}, arcs, rim, lo, hi)
}
