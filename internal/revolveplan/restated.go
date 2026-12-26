package revolveplan

import (
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/r3"
)

// Under is rp, a full solid Revolve, written under the placement to (agent-docs/coplanar-contact-design.md §29.9). Its
// meridian and axis keep their plane coordinates and only the plane is restated. Its origin, its two axes and, up to sign,
// the direction square to them stay exactly where they were, so the body is the same solid: a full turn takes in the same
// points either way round. The new origin may need OriginRest. ok is false for another Revolve, or where that does not hold exactly.
func (rp Payload) Under(to r3.Transform) (Payload, bool) {
	if !rp.Full || rp.SurfaceResult {
		return Payload{}, false
	}
	frame, rest, ok := prismplacement.Restated(prismplacement.Operand{Frame: rp.Frame, Xform: rp.Xform}, rp.OriginRest, to)
	if !ok {
		return Payload{}, false
	}
	rp.Frame, rp.OriginRest, rp.Xform, rp.AxisVec = frame, rest, to, r3.Vec{}
	return rp, true
}
