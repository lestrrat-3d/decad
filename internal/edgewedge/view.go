package edgewedge

import (
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/selectorquery"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// View is the edge view the root selector resolves against: the node facts
// selectorquery.EdgeNode exposes, plus the wedge reading. It lives here, not
// in selectorquery, because the reading calls topobuild.NormalAt and
// topobuild already imports selectorquery.
type View struct {
	selectorquery.EdgeNode
	// Reader, where set, is shared by the views of one body's edges.
	Reader *Reader
}

// Convex is the convexity a caller reads, behind Edge.IsConvex and the Convex
// and Concave selectors: the walked-boundary flag the builders stamp, except
// that an edge whose material wedge is reflex is never convex. The walk gives a
// boss root or a notch floor the sense of the wall or loop it runs along, which
// says nothing about the material there. An edge whose wedge is undecided keeps
// the walked flag, and so does a salient edge, so a hole's rim stays concave.
func Convex(e *topo.Edge) bool { return convex(nil, e) }

// convex is Convex with each face loop read through r.
func convex(r *Reader, e *topo.Edge) bool {
	return e.Convex && (plainPrism(e) || heldSalient(r, e) || wedgeOf(r, e) != Reflex)
}

// plainPrism reports an edge of one extruded profile. On such a solid a cap rim
// is never reflex and a line where two walls meet already reads the material
// turn, so the flag is never convex on a reflex edge. The wedge is not read there:
// it costs far more than the flag on a large outline.
func plainPrism(e *topo.Edge) bool {
	if len(e.Faces) == 0 || e.Faces[0].Body == nil {
		return false
	}
	_, ok := e.Faces[0].Body.ReadPayload().(prismrecord.Payload)
	return ok
}

// SelectorConvex is Convex of the viewed edge.
func (v View) SelectorConvex() bool { return convex(v.Reader, v.Edge) }

// SelectorConcave reports an edge that is decided and not convex.
func (v View) SelectorConcave() bool {
	return !v.ConvexityUndecided && !v.Tangent && !convex(v.Reader, v.Edge)
}

// SelectorWedge reports whether the edge's wedge is decided, and whether a
// decided wedge is reflex.
func (v View) SelectorWedge() (bool, bool) {
	switch wedgeOf(v.Reader, v.Edge) {
	case Reflex:
		return true, true
	case Salient:
		return true, false
	default:
		return false, false
	}
}
