package booleaneval

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

type areaTraceKey struct{}

// AreaTrace holds what one mesh Boolean read its area from, for a caller that reads the area of several Booleans at
// once from the solids they started from. Set is false where the Boolean read none: a shifted retry, an operand that
// does not stand at its own place, or an exact route that built no mesh.
type AreaTrace struct {
	Set bool
	// MeshA and MeshB are the operands' prepared meshes, with BoundA and BoundB the bound of each facet. SlackA is the
	// area slack of the first operand's mesh.
	MeshA, MeshB   *meshbool.BoolMesh
	BoundA, BoundB []float64
	SlackA         float64
	// Result is the held result. Src names the operand face each of its facets comes from: MeshA.Src and MeshB.Src
	// use the same numbers.
	Result heldmass.Held
	Src    []int
	// Round bounds the area the rounding of Result dropped or changed, and Move how far it took any point.
	Round, Move float64
}

// WithAreaTrace asks the next mesh Boolean under ctx to fill trace.
func WithAreaTrace(ctx context.Context, trace *AreaTrace) context.Context {
	return context.WithValue(ctx, areaTraceKey{}, trace)
}

// traceArea fills the trace ctx asks for, if any.
func traceArea(ctx context.Context, ma, mb *topo.Mesh, bmA, bmB *meshbool.BoolMesh, stitched *meshbool.StitchedMesh) {
	out, _ := ctx.Value(areaTraceKey{}).(*AreaTrace)
	if out == nil {
		return
	}
	*out = AreaTrace{Set: true, MeshA: bmA, MeshB: bmB, BoundA: wholeBounds(ma, bmA), BoundB: wholeBounds(mb, bmB),
		SlackA: ma.AreaSlack, Result: heldmass.Held{Verts: stitched.Verts, Tris: stitched.Tris}, Src: stitched.Src,
		Round: proofbound.AbsSumUpper(stitched.RoundingAreaBound(), stitched.MoveArea), Move: stitched.Move}
}
