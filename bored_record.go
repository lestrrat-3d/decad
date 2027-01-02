package decad

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/crossprism"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file chooses what a Boolean reads of a bore whose tool ran past both ends
// (agent-docs/coplanar-contact-design.md §29.18), and of the common part of two crossing extrusions
// (agent-docs/cross-extrusion-design.md §7). It is in root to read the private mesh of the body.

// readsPairMesh reports that every later operation on n, a body's own record, answers as on the mesh Boolean of its pair.
func readsPairMesh(n *topo.Body) bool {
	_, crossed := n.ReadPayload().(crossprism.Payload)
	return crossed || revolvebore.Overrun(n)
}

// readBored puts in place of each such body the mesh Boolean of its pair, so the operation answers as on that mesh.
// Where the mesh is refused the record stands. It returns only a context error.
func readBored(ctx context.Context, bodies ...**Body) error {
	for _, b := range bodies {
		if (*b).spare == nil || !readsPairMesh(ownNode(*b)) {
			continue
		}
		mesh, err := (*b).shapeOf(ctx, (*b).spare)
		if err != nil {
			return err
		}
		*b = mesh
	}
	return nil
}

// boredRecordCut is the Cut of b from a where it reads a's record (revolvebore.ReadsRecord), which spares a's mesh.
// It is nil for any other Boolean, and where that Cut refuses or states a refusal: the caller then reads the mesh.
// The only error is ctx's.
func boredRecordCut(ctx context.Context, d *Document, op meshbool.OperationKind, a, b *Body,
	cfg booleanConfig) (*Body, error) {
	if op != meshbool.OpCut || cfg != (booleanConfig{}) || onMeshes(ctx) || !revolvebore.ReadsRecord(ownNode(a), ownNode(b)) {
		return nil, ctx.Err()
	}
	trial, keep := topo.WithTrialChecks(ctx)
	body, built := builtBoolean(trial, op, [2]*Body{a, b}, d.producerAt(ctx), booleanConfig{boredRecord: true})
	if err := ctx.Err(); err != nil || !built || statesRefusal(body, a, b) {
		return nil, err
	}
	keep()
	return body, nil
}

// statesRefusal reports that out added a check that already states its refusal.
func statesRefusal(out, a, b *Body) bool {
	inherited := inheritedChecks(a, b)
	for _, c := range bodyNode(out).UnrunChecks() {
		if _, ok := inherited[c]; !ok && c.Refusal() != nil {
			return true
		}
	}
	return false
}
