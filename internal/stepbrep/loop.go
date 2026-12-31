package stepbrep

import (
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
)

// walkedEdge is one edge of a loop in the direction the loop walks it. points run
// from where the edge begins to where it ends, both included. A circular edge
// carries its circle and its signed sweep about circle.f.z in the walk direction;
// a line has a nil circle and no sweep.
type walkedEdge struct {
	id int
	// from and to are the VERTEX_POINTs the walk begins and ends at, 0 where the edge names none.
	from, to int
	points   []r3.Vec
	circle   *circleGeom
	sweep    float64
}

// loopEdges reads a FACE_OUTER_BOUND or FACE_BOUND whose loop is an EDGE_LOOP into
// its edges in walk order. A VERTEX_LOOP or a POLY_LOOP has no edges to walk and is
// decaderr.ErrUnsupported.
func (r *reader) loopEdges(boundValue stepread.Value) ([]walkedEdge, error) {
	bound, err := r.entity(boundValue, "bound")
	if err != nil {
		return nil, err
	}
	if (bound.Name != faceOuterBound && bound.Name != "FACE_BOUND") || len(bound.Params) < 3 {
		return nil, fmt.Errorf("%w: #%d is not a face bound", ErrMalformed, bound.ID)
	}
	loop, err := r.entity(bound.Params[1], "loop")
	if err != nil {
		return nil, err
	}
	if loop.Name != "EDGE_LOOP" {
		return nil, fmt.Errorf("%w: #%d is a %s, and only an EDGE_LOOP is walked edge by edge", decaderr.ErrUnsupported, loop.ID, loop.Name)
	}
	if len(loop.Params) < 2 {
		return nil, fmt.Errorf("%w: #%d has no edges", ErrMalformed, loop.ID)
	}
	refs, _ := loop.Params[1].(stepread.List)
	out := make([]walkedEdge, 0, len(refs))
	for _, ev := range refs {
		oe, err := r.entity(ev, "oriented edge")
		if err != nil {
			return nil, err
		}
		if oe.Name != "ORIENTED_EDGE" || len(oe.Params) < 5 {
			return nil, fmt.Errorf("%w: #%d is not an ORIENTED_EDGE", ErrMalformed, oe.ID)
		}
		edge, err := r.entity(oe.Params[3], "edge")
		if err != nil {
			return nil, err
		}
		s, err := r.edgeSampling(edge)
		if err != nil {
			return nil, err
		}
		if err := r.charge(len(s.points) - 1); err != nil {
			return nil, err
		}
		w := walkedEdge{id: edge.ID, points: s.points, circle: s.circle, sweep: s.sweep}
		w.from, w.to = edgeVertices(edge)
		if orientation, _ := oe.Params[4].(stepread.Enum); orientation == "F" {
			w = w.reversed()
		}
		out = append(out, w)
	}
	if orientation, _ := bound.Params[2].(stepread.Enum); orientation == "F" {
		slices.Reverse(out)
		for i := range out {
			out[i] = out[i].reversed()
		}
	}
	return out, nil
}

// edgeVertices is the entity ids of an EDGE_CURVE's start and end vertex.
func edgeVertices(edge stepread.Entity) (int, int) {
	from, _ := edge.Params[1].(stepread.Ref)
	to, _ := edge.Params[2].(stepread.Ref)
	return int(from), int(to)
}

// reversed is the edge walked the other way.
func (e walkedEdge) reversed() walkedEdge {
	points := slices.Clone(e.points)
	slices.Reverse(points)
	return walkedEdge{id: e.id, from: e.to, to: e.from, points: points, circle: e.circle, sweep: -e.sweep}
}
