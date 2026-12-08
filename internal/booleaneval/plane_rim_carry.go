package booleaneval

import (
	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/topo"
)

// movedCopyMesher marks an OperandMesher that stands a moved copy of an operand's mesh in for the operand (the
// radial-inset disk and the station rebuild). The result's facets then descend from facets of the copy, not of the
// operand face that states a PlaneRim, so no claim carries.
type movedCopyMesher interface {
	movesOperand()
}

func (*stationMesher) movesOperand()     {}
func (*radialInsetMesher) movesOperand() {}

// movesOperand reports whether meshes hands out a moved copy of an operand.
func movesOperand(meshes OperandMesher) bool {
	_, moved := meshes.(movedCopyMesher)
	return moved
}

// planeRimCarried reports whether the faces of owner may pass their PlaneRim to a result group: a placed operand's
// faces lie on the float image of its record, which the unplaced claim does not state (retention §3.6).
func planeRimCarried(owner *topo.Body) bool {
	return owner.Payload.Transform() == r3.Identity()
}
