package booleaneval

import (
	"slices"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// lowerOf returns body's lower figures (facetedrecord.Payload.LowerBound) where bm is the mesh that states them.
func lowerOf(body *topo.Body, bm *meshbool.BoolMesh) []float64 {
	if body == nil {
		return nil
	}
	fp, ok := body.Payload.(facetedrecord.Payload)
	if !ok {
		return nil
	}
	near := fp.LowerBound()
	if near == nil || !slices.Equal(fp.Verts, bm.Verts) || !slices.Equal(fp.VertexBound, bm.VertexBound) {
		return nil
	}
	return near
}

// readLower gives a put-off check the operand's lower figures as its bounds. Nothing the check computes is stated.
func readLower(body *topo.Body, bm *meshbool.BoolMesh) {
	if near := lowerOf(body, bm); near != nil {
		bm.SetVertexBounds(near)
	}
}

// carryLower gives an operation the operand's lower figures beside its bounds.
func carryLower(body *topo.Body, bm *meshbool.BoolMesh) {
	if near := lowerOf(body, bm); near != nil {
		bm.SetVertexNear(near)
	}
}
