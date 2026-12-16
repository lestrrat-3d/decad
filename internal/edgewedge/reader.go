package edgewedge

import (
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Reader reads the wedges of many edges of one body. It walks each planar face and measures each of its loops once, where Of does both again for
// every edge. The answers are Of's own. A Reader holds good while no face, loop, curve, vertex or bound of the body changes; IsConvex flags may.
// The zero value is ready for use.
type Reader struct {
	faces map[*topo.Face]map[*topo.Edge]edgeUse
	areas map[*topo.Loop]loopMeasure
}

// edgeUse is how a face uses an edge: the last loop and direction that holds it, and how often the face does.
type edgeUse struct {
	loop    *topo.Loop
	forward bool
	uses    int
}

// loopMeasure is loopArea's answer.
type loopMeasure struct {
	area  r3.Vec
	bound float64
	ok    bool
}

// Of is the package's Of, read through r.
func (r *Reader) Of(e *topo.Edge) Wedge { return wedgeOf(r, e) }

// use returns f's use of e. A nil Reader looks for e alone.
func (r *Reader) use(f *topo.Face, e *topo.Edge) edgeUse {
	if r == nil {
		var u edgeUse
		for _, l := range f.Loops {
			for _, ce := range l.CoEdges {
				if ce.Edge == e {
					u = edgeUse{loop: l, forward: ce.Forward, uses: u.uses + 1}
				}
			}
		}
		return u
	}
	uses, ok := r.faces[f]
	if !ok {
		uses = map[*topo.Edge]edgeUse{}
		for _, l := range f.Loops {
			for _, ce := range l.CoEdges {
				uses[ce.Edge] = edgeUse{loop: l, forward: ce.Forward, uses: uses[ce.Edge].uses + 1}
			}
		}
		if r.faces == nil {
			r.faces = map[*topo.Face]map[*topo.Edge]edgeUse{}
		}
		r.faces[f] = uses
	}
	return uses[e]
}

// area is loopArea of l.
func (r *Reader) area(l *topo.Loop) (r3.Vec, float64, bool) {
	if r == nil {
		return loopArea(l)
	}
	m, ok := r.areas[l]
	if !ok {
		m.area, m.bound, m.ok = loopArea(l)
		if r.areas == nil {
			r.areas = map[*topo.Loop]loopMeasure{}
		}
		r.areas[l] = m
	}
	return m.area, m.bound, m.ok
}
