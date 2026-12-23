package brepmodify

import (
	"context"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/verifiedmesh"
)

// Hooks are the root-owned parts of a modify op: the Boolean dispatch the
// cutter routes run, the operand mesher and typed-error mapping of the mesh
// pipeline, and the public names refusals print.
type Hooks struct {
	// Mesher meshes each Boolean operand at the pair's chord tolerance.
	Mesher booleaneval.OperandMesher
	// Verified gives builders a body's mesh at VerifyAll.
	Verified verifiedmesh.Mesher
	// AsBooleanError maps an evaluator error to the public typed BooleanError.
	AsBooleanError func(meshbool.OperationKind, error) error
	// Boolean runs the full Boolean dispatch over a and b under env's
	// producer identity, without touching the document.
	Boolean func(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body) (*topo.Body, error)
	// MeshSolid makes a solid body of a closed, outward-wound triangle mesh held exactly, every vertex within bound of
	// the surface the mesh stands for, under env's producer identity and without touching the document. rims names the record of each triangle that
	// states one (MeshRims); a plane group carries a record only when every triangle of it has the same one.
	MeshSolid func(ctx context.Context, env topo.Env, verts []r3.Vec, tris [][3]int, bound float64,
		rims MeshRims) (*topo.Body, error)
	// CurveName names a curve in the public API's vocabulary.
	CurveName func(surfacegeom.Curve) string
	// GapReach is the gap tolerance of env's document in millimetres (agent-docs/gap-tolerance-design.md), zero for
	// an exact-only document or one whose option is invalid. A nil GapReach reads zero.
	GapReach func(env topo.Env) float64
	// ChainTol is the chain tolerance of env's document in millimetres, which Boolean allows a held facet. A nil
	// ChainTol reads zero.
	ChainTol func(env topo.Env) float64
}

// Result is a modify op's body and the number of consecutive producer
// identities it was evaluated under, from the environment's on. The caller
// commits the body and advances the document past the whole span; a span of
// zero is one identity.
type Result struct {
	Body *topo.Body
	Span int
}
