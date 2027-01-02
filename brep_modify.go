package decad

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/brepmodify"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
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

// blended is the result of a fillet or chamfer of the selected edges, and refs the reference face of each edge of an
// asymmetric chamfer. committed is set instead where the route committed it.
type blended struct {
	brepmodify.Result
	edges     []*Edge
	refs      map[*topo.Edge]*topo.Face
	committed *Body
	// recipe, where set, builds the mesh result the exact body of an exact route stands for.
	recipe func(context.Context) (*Body, error)
}

// blendPick is what a fillet or chamfer takes of a shape. refs is nil where the operation still has to resolve them.
type blendPick struct {
	edges EdgeSelector
	refs  map[*topo.Edge]*topo.Face
}

// blendFunc blends the edges of the shape b that on selects. It commits nothing where recipe is true.
type blendFunc func(ctx context.Context, b *Body, on blendPick, recipe bool) (blended, error)

// commitBlend commits what blend makes of b, and gives it the recipe of the same blend on b's mesh where b has one.
func commitBlend(ctx context.Context, kind OperationKind, b *Body, on blendPick, blend blendFunc) (*Body, error) {
	ref := documentHandle(b.n.Doc).producerAt(ctx)
	res, err := blend(ctx, b, on, false)
	if err != nil || res.committed != nil {
		return res.committed, err
	}
	if res.recipe != nil {
		out := bodyHandle(res.Body)
		out.spare = &cutShape{values: ctx, build: res.recipe, turned: b.turned() && !isFaceted(out)}
	} else if out := bodyHandle(res.Body); b.spare != nil {
		b.keepMeshImage(ctx, out, ref, func(ctx context.Context, mesh *Body) (*Body, error) {
			r, err := blend(ctx, mesh, on, true)
			if err != nil {
				return nil, err
			}
			// A result of several identities would hold ones that later operations have by now, and a shift, other
			// edges or other reference faces make another solid than the record.
			if r.Span > 1 || r.Body.Origin != out.n.Origin || !boolchain.WarningsMoveNoGeometry(r.Body) || !sameSelection(b, mesh, res, r) {
				return nil, ErrUnsupported
			}
			return bodyHandle(r.Body), nil
		})
	}
	return commitResult(ctx, kind, b, res.Result)
}

// sameSelection reports whether x of a and y of b, blends of two shapes of one solid, took the same edges with the same
// reference faces: each edge lies where exactly one edge of the other shape does, and that one was taken too.
func sameSelection(a, b *Body, x, y blended) bool {
	allA, allB, taken := edgeNodes(a.Edges()), edgeNodes(b.Edges()), edgeNodes(y.edges)
	for _, e := range edgeNodes(x.edges) {
		o := edgeMate(e, allB)
		if o == nil || edgeMate(o, allA) != e || !slices.Contains(taken, o) || x.refs != nil && !sameSide(e, o, x.refs[e], y.refs[o]) {
			return false
		}
	}
	return len(x.edges) == len(y.edges) && len(x.refs) == len(y.refs)
}

// edgeMate is the one of all that lies where e does, or nil where none or several do.
func edgeMate(e *topo.Edge, all []*topo.Edge) *topo.Edge {
	var at *topo.Edge
	for _, o := range all {
		if edgesCoincide(e, o) {
			if at != nil {
				return nil
			}
			at = o
		}
	}
	return at
}

// sameSide reports whether f of e and g of o, two edges at one place, are the same one of the two faces that meet there. It
// is false where the surfaces do not tell the two apart.
func sameSide(e, o *topo.Edge, f, g *topo.Face) bool {
	rest := func(e *topo.Edge, f *topo.Face) *topo.Face {
		if i := slices.Index(e.Faces, f); i >= 0 && len(e.Faces) == 2 {
			return e.Faces[1-i]
		}
		return nil
	}
	alike := func(p, q *topo.Face) bool {
		switch s := p.Surface.(type) {
		case surfacegeom.Plane:
			r, ok := q.Surface.(surfacegeom.Plane)
			return ok && parallel(s.Frame.N(), r.Frame.N())
		case surfacegeom.Cylinder:
			r, ok := q.Surface.(surfacegeom.Cylinder)
			return ok && parallel(s.Axis, r.Axis)
		}
		return false
	}
	f2, g2 := rest(e, f), rest(o, g)
	return f2 != nil && g2 != nil && alike(f, g) && alike(f2, g2) && !alike(f, g2) && !alike(f2, g)
}

// pickedEdges is a selection already made.
type pickedEdges struct {
	EdgeSelector
	edges []*Edge
}

func (p pickedEdges) SelectEdges(*Body) ([]*Edge, error) { return p.edges, nil }

// pickAt picks the straight edges of to that lie where edges do, in the same order, with the faces on the sides that refs
// names. ok is false where one of them is no such edge or is not there exactly once.
func pickAt(q *EdgeQuery, edges []*Edge, refs map[*topo.Edge]*topo.Face, to *topo.Body) (blendPick, bool) {
	straight := func(e *topo.Edge) bool {
		_, line := e.Curve.(surfacegeom.Line3)
		return line && e.Start != nil && e.End != nil
	}
	var all []*topo.Edge
	for _, e := range topobuild.Edges(to) {
		if straight(e) {
			all = append(all, e)
		}
	}
	picked := pickedEdges{EdgeSelector: q, edges: make([]*Edge, len(edges))}
	out := blendPick{}
	if refs != nil {
		out.refs = make(map[*topo.Edge]*topo.Face, len(refs))
	}
	for i, e := range edgeNodes(edges) {
		if !straight(e) {
			return blendPick{}, false
		}
		at := edgeMate(e, all)
		if at == nil {
			return blendPick{}, false
		}
		picked.edges[i] = edgeHandle(at)
		if refs == nil {
			continue
		}
		for _, f := range at.Faces {
			if sameSide(e, at, refs[e], f) {
				out.refs[at] = f
			}
		}
		if out.refs[at] == nil {
			return blendPick{}, false
		}
	}
	out.edges = picked
	return out, true
}

// parallel reports whether two unit directions agree up to sign and rounding.
func parallel(a, b r3.Vec) bool { return a.Cross(b).Len() <= 0x1p-20 }

// edgesCoincide reports whether two straight or two circular edges lie at one place within the bounds of their vertices.
// Those bounds say nothing of a circle's plane, so the held axes must be equal up to sign.
func edgesCoincide(a, b *topo.Edge) bool {
	slack := 0x1p-40*(1+a.Start.Position.Len()) + max(a.Start.Bound.Base(), a.End.Bound.Base()) + max(b.Start.Bound.Base(), b.End.Bound.Base())
	near := func(p, q r3.Vec) bool { return p.Sub(q).Len() <= slack }
	switch c := a.Curve.(type) {
	case surfacegeom.Line3:
		_, ok := b.Curve.(surfacegeom.Line3)
		p, q, r, s := a.Start.Position, a.End.Position, b.Start.Position, b.End.Position
		return ok && (near(p, r) && near(q, s) || near(p, s) && near(q, r))
	case surfacegeom.Circle3:
		o, ok := b.Curve.(surfacegeom.Circle3)
		r := c.Radius.Base()
		return ok && near(c.Center, o.Center) && math.Abs(r-o.Radius.Base()) <= slack && (c.Axis == o.Axis || c.Axis == o.Axis.Scale(-1))
	}
	return false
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
