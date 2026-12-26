package decad

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/opcommand"
	"github.com/lestrrat-3d/decad/internal/stitchrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// This file is Unstitch of agent-docs/surface-design.md §6.5: the inverse of
// stitch.go's Stitch, splitting a body back into one single-face sheet body
// per face. Its evaluator is internal/stitchrecord's BuildUnstitchFace.
// Document.commitOperationManyFacesIn (document.go) publishes the N results
// and complete face map atomically with input retirement.

// Unstitch returns the command that builds one single-face sheet body per face of
// b, in [Body.Faces] order, retiring b
// (agent-docs/surface-design.md §6.5). Each result carries that face's own
// surface, loops and readings, and every edge of every result is free: a
// fresh Face, Edge and Vertex set is minted for each result rather than
// reusing b's own topology, so the retired b stays
// readable and unmodified for any caller still holding it.
//
// Where b is a solid built as a straight prism, a stacked prism or a cap blend,
// with flat faces and straight edges, each sheet comes out with its outer loop
// counter-clockwise seen from outside b and its holes clockwise, whichever way
// b's loop ran. The proof answers for the whole body or for none of it. A cap
// blend of a Loft is one of these only where the Loft states no departure from
// its held faces: its sides are straight and both sections are drawn on the X
// and Y directions about an origin on the Z axis. Every other body's faces keep
// their direction.
//
// It admits an analytic body, solid or sheet — the asymmetry with [Stitch],
// which takes sheets only (Table R row R17), is deliberate: Unstitch is how
// a caller gets sheets to work with in the first place. A Faceted body — a
// mesh boolean's result — is [ErrUnsupported] (R11): its faces are chord
// polygons with no analytic identity, and returning thousands of facet
// sheets would be a shape nobody asked for. A nil b or a b with no
// evaluator payload is [ErrDegenerate] (R12); a b owned by a
// different document is [ErrForeignBody] (R13); a retired b is
// [ErrRetiredBody] (R14). A failed call leaves the document and
// b unchanged: every result is built before any is registered, and
// Document.commitOperationManyFacesIn registers them and retires b in one atomic step.
// A nil ctx given to Do is [ErrDegenerate].
func Unstitch(b *Body) *UnstitchCommand {
	c := &UnstitchCommand{b: b}
	if b == nil {
		c.state.Record("body", errUnstitchNoPayload)
	}
	return c
}

// errUnstitchNoPayload is the refusal of a nil body and of a body with no evaluator payload.
var errUnstitchNoPayload = fmt.Errorf(`%w: Unstitch requires a body with an evaluator payload`, ErrDegenerate)

// UnstitchCommand splits a body into one sheet per face. Build it with [Unstitch].
type UnstitchCommand struct {
	state opcommand.State // consumed flag and first recorded fault
	b     *Body           // stored as given
}

// Do splits the body and retires it, or returns the error of the first gate that refuses. A second call returns
// [ErrConsumed].
//
//go:noinline
func (c *UnstitchCommand) Do(ctx context.Context) ([]*Body, error) {
	return runCommand(ctx, &c.state, OperationUnstitch, c.run)
}

func (c *UnstitchCommand) run(ctx context.Context) ([]*Body, error) {
	return unstitch(ctx, c.b)
}

// unstitch is Unstitch's implementation. ctx is not nil, and the errors it returns carry no operation tag
// (agent-docs/command-api-design.md §11).
func unstitch(ctx context.Context, b *Body) ([]*Body, error) {
	if b == nil || b.n.Doc == nil || ownNode(b).ReadPayload() == nil {
		return nil, errUnstitchNoPayload
	}
	d := documentHandle(b.n.Doc)
	if err := d.requireLive(b); err != nil {
		return nil, err
	}
	if err := readOperands(ctx, &b); err != nil {
		return nil, err
	}
	if _, ok := bodyNode(b).ReadPayload().(facetedPayload); ok {
		return nil, fmt.Errorf(`%w: Unstitch does not accept a Faceted body (agent-docs/surface-design.md Table R row R11)`, ErrUnsupported)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}

	faces := b.operand().Faces()
	// The loops the sheets run back are settled once, for all faces together: by
	// proof for a solid's flat faces, by construction for a mirrored sheet.
	settle := stitchrecord.MirroredWalls
	if bodyNode(b).Solid {
		settle = stitchrecord.ProveBodyWalk
	}
	turns, _, err := settle(ctx, bodyNode(b), len(faces), func(i int) *topo.Face { return faceNode(faces[i]) })
	if err != nil {
		return nil, err
	}
	base := d.producerAt(ctx)
	held := topo.HeldBox(bodyNode(b))
	results := make([]*Body, len(faces))
	for i, f := range faces {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		assertUnstitchFaceOwners(faceNode(f), r3.Identity())
		body, err := bodyResult(stitchrecord.BuildUnstitchFace(ctx, envOf(documentNode(d), base+producerID(i)), faceNode(f), held, r3.Identity(), turns[faceNode(f)]))
		if err != nil {
			return nil, err
		}
		results[i] = body
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	successors := make(map[*Face]FaceHistory, len(faces))
	for i, input := range faces {
		outFaces := results[i].Faces()
		if len(outFaces) != 1 {
			return nil, fmt.Errorf("%w: Unstitch output does not contain exactly one source face", ErrBooleanFailed)
		}
		successors[input] = FaceHistory{coverage: HistoryComplete, faces: outFaces}
	}
	if err := d.commitOperationManyFacesIn(ctx, nil, OperationUnstitch,
		[]OperationInput{{Body: b, Role: operationRoleSource, Use: InputConsumed}}, results, successors, producerID(len(results)), b); err != nil {
		return nil, err
	}
	return results, nil
}

// assertUnstitchFaceOwners maps every edge and vertex node of srcFace that
// Unstitch's face copy reads back to its root handle, in the copy's order, so
// a node whose Owner is not its handle fails the mapping's assertion as it
// always has. It checks nothing when the copy refuses first (a placed face
// with a nonzero normalBound) and stops where the build would dereference a
// nil face, loop, edge or vertex, leaving that panic to
// stitchrecord.BuildUnstitchFace.
func assertUnstitchFaceOwners(srcFace *topo.Face, xform r3.Transform) {
	if srcFace == nil {
		return
	}
	for _, l := range srcFace.Loops {
		if l == nil {
			return
		}
		for _, ce := range l.CoEdges {
			if ce.Edge == nil || ce.Edge.Start == nil || ce.Edge.End == nil {
				return
			}
		}
	}
	if xform != r3.Identity() && srcFace.NormalBound != 0 {
		return
	}
	for _, l := range srcFace.Loops {
		for _, ce := range l.CoEdges {
			edgeHandle(ce.Edge)
			vertexHandle(ce.Edge.Start)
			vertexHandle(ce.Edge.End)
		}
	}
}
