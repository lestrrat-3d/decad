package decad

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/brepmodify"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file is the root's side of agent-docs/modify-design.md Part B's receiver
// dispatch: the commit of a modify op's result and the hooks the node-level
// routes of internal/brepmodify call back into root through.

// publicCurveName names a curve as the public API does, for the refusal that
// prints it.
func publicCurveName(c surfacegeom.Curve) string { return fmt.Sprintf("%T", publicCurve(c)) }

// commitModifyResult commits a modify op's result in place of its receiver,
// after the receiver's liveness and the context are read once more at the
// commit edge (modify §13's atomic commit).
func commitModifyResult(ctx context.Context, kind OperationKind, b, body *Body) (*Body, error) {
	if err := documentHandle(b.n.Doc).requireLive(b); err != nil {
		return nil, err
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	d := documentHandle(b.n.Doc)
	if err := d.commitOperationIn(ctx, nil, kind,
		[]OperationInput{{Body: b, Role: operationRoleSource, Use: InputConsumed}}, body, b); err != nil {
		return nil, err
	}
	return body, nil
}

// commitResult commits a modify op's result in place of its receiver. A result
// evaluated under several producer identities advances the document past all
// of them; the node routes that build one have already read the context. The faces
// of a Fillet or Chamfer keep the names b's faces inherited.
func commitResult(ctx context.Context, kind OperationKind, b *Body, r brepmodify.Result) (*Body, error) {
	if kind == OperationFillet || kind == OperationChamfer {
		if err := boolupstream.AttachBlended(ctx, r.Body, bodyNode(b)); err != nil {
			return nil, err
		}
	}
	body := bodyHandle(r.Body)
	if r.Span > 1 {
		d := documentHandle(b.n.Doc)
		if err := d.commitOperationSpanIn(ctx, nil, kind,
			[]OperationInput{{Body: b, Role: operationRoleSource, Use: InputConsumed}}, body, producerID(r.Span), b); err != nil {
			return nil, err
		}
		return body, nil
	}
	return commitModifyResult(ctx, kind, b, body)
}

// modifyHooks are the root-owned parts of Fillet and Chamfer: the Boolean
// dispatch and mesh pipeline their cutter routes run, and the public names
// their refusals print.
func modifyHooks() brepmodify.Hooks {
	return brepmodify.Hooks{
		Mesher:         pairMeshes{},
		Verified:       verifyAllMesher{},
		AsBooleanError: asBooleanError,
		Boolean: func(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body) (*topo.Body, error) {
			out, err := booleanBody(ctx, op, operandHandle(a), operandHandle(b), env.Ref)
			return bodyNode(out), err
		},
		MeshSolid: func(ctx context.Context, env topo.Env, verts []r3.Vec, tris [][3]int, bound float64,
			rims brepmodify.MeshRims) (*topo.Body, error) {
			m, err := NewMeshBody(ctx, verts, tris)
			if err != nil {
				return nil, err
			}
			// The cutter's crossing audit is left to Document.Verify.
			out, err := solidFromMeshBodyAtWithContactAudit(ctx, documentHandle(env.Doc), m, env.Ref, false, bound,
				false, nil, rims)
			if err != nil {
				return nil, err
			}
			node := bodyNode(out)
			held, faces := m.Vertices(), m.Triangles()
			node.HeldChecks = append(node.HeldChecks, topo.NewHeldCheck(func(ctx context.Context) error {
				return auditMeshContacts(ctx, held, faces)
			}))
			return node, nil
		},
		CurveName: publicCurveName,
		ChainTol: func(env topo.Env) float64 {
			if d := documentHandle(env.Doc); d != nil {
				return d.chainTol
			}
			return 0
		},
		GapReach: func(env topo.Env) float64 {
			d := documentHandle(env.Doc)
			if d == nil || d.gapErr != nil {
				return 0
			}
			return d.gapReach
		},
	}
}
