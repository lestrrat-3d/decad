package topo

import "github.com/lestrrat-3d/decad/internal/surfacegeom"

// TrueCylinder states the cylinder that the true patch of a face lies on, for a retained Cylinder tag that a rebuilt radius
// rounds: a wall of a stacked BRep takes its tag's radius from its first vertex, while the circle it was drawn with is
// Cylinder's. Tag is the tag it was stated for. A face whose tag has changed since has no use for it (Of), so a reader never
// pairs it with another surface. It is immutable, and groups and faces may share one.
type TrueCylinder struct {
	Tag, Cylinder surfacegeom.Cylinder
}

// Of returns the cylinder t states for a face of surface s, and whether it states one. A nil t states none.
func (t *TrueCylinder) Of(s surfacegeom.Surface) (surfacegeom.Cylinder, bool) {
	if t == nil || s != surfacegeom.Surface(t.Tag) {
		return surfacegeom.Cylinder{}, false
	}
	return t.Cylinder, true
}
