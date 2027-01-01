package brepbandmesh

import (
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// emitBoxBevel fans each bevel of a chamfered box from one corner
// (agent-docs/modify-design.md Part G §4.3d). A bevel is flat and convex and
// its corners are the record's own, so its triangles are the bevel itself and
// add no chord term to any bound.
func emitBoxBevel(bp breprecord.Payload, mesh *topo.Mesh, faceOfRole func(string) (*topo.Face, error),
	addVertex func([3]float64, proofbound.WalkEndBound) int) error {
	if bp.BoxBevel == nil {
		return nil
	}
	for _, patch := range bp.BoxBevel.Patches() {
		face, err := faceOfRole(patch.Role)
		if err != nil {
			return err
		}
		at := make([]int, len(patch.Points))
		for i, p := range patch.Points {
			at[i] = addVertex(p, proofbound.WalkEndBound{})
		}
		for i := 1; i+1 < len(at); i++ {
			topobuild.AddTriangle(mesh, [3]int{at[0], at[i], at[i+1]}, face)
		}
	}
	return nil
}
