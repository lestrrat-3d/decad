package decad

import (
	"context"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad/internal/booleandispatch"
	"github.com/lestrrat-3d/decad/internal/conedprism"
	"github.com/lestrrat-3d/decad/internal/cutshape"
	"github.com/lestrrat-3d/decad/internal/selectorquery"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file resolves a selector for an operation that reads another shape of the body than the one the caller sees
// (agent-docs/prism-boolean-design.md Part G §3 "Selectors and the shape an operation reads"). It is in root because a
// selector reads the public handles.

// pocketMesh is the kept mesh Boolean of b, where b's shape answers every query or cutshape.MeshSelected(b), and nil
// otherwise or where that Boolean is refused. It needs b's private recipe.
func pocketMesh(b *Body) *Body {
	if b == nil || b.cutOf != nil || b.spare == nil ||
		b.spare.selects != booleandispatch.SelectAll && !cutshape.MeshSelected(ownNode(b)) {
		return nil
	}
	return selectorMesh(b)
}

// bendEdgeMesh is the kept mesh Boolean of b for q where b's shape answers the queries that name convexity and q is one
// (agent-docs/coplanar-contact-design.md §29.16), and nil otherwise or where that Boolean is refused.
func bendEdgeMesh(q *EdgeQuery, b *Body) *Body {
	if b == nil || b.cutOf != nil || b.spare == nil || b.spare.selects != booleandispatch.SelectBends || !q.namesBends() {
		return nil
	}
	return selectorMesh(b)
}

// conedEdgeMesh is the kept mesh Boolean of b for q where b is flat sides that cones cut and q reads circles or lengths, and nil
// otherwise or where that Boolean is refused (agent-docs/coned-prism-design.md §7). It needs b's private recipe.
func conedEdgeMesh(q *EdgeQuery, b *Body) *Body {
	if b == nil || b.cutOf != nil || b.spare == nil || !q.readsCurves() || !conedprism.Holds(ownNode(b)) {
		return nil
	}
	return selectorMesh(b)
}

// selectorMesh builds the kept mesh Boolean of b. A caller of a selector has no context, so the build runs with the values
// of the call that made b.
func selectorMesh(b *Body) *Body {
	mesh, err := b.shapeOf(context.WithoutCancel(b.spare.values), b.spare)
	if err != nil || mesh == b {
		return nil
	}
	return mesh
}

// namesBends reports a predicate of q that names an edge's convexity.
func (q *EdgeQuery) namesBends() bool {
	return slices.ContainsFunc(q.branches, func(branch []EdgePredicate) bool {
		return slices.ContainsFunc(branch, func(p EdgePredicate) bool {
			return p.kind == selectorquery.ConvexKind || p.kind == selectorquery.ConcaveKind
		})
	})
}

// pocketEdges answers q on the record of a blind pocket with the edges that stand for what it picks on the mesh Boolean,
// whose rims and ends a query can name (agent-docs/coplanar-contact-design.md §29.15). A query of circles or lengths on
// flat sides that cones cut is answered the same way (agent-docs/coned-prism-design.md §7). It reports false where the
// mesh gives no answer, and the query then reads b's own topology.
func pocketEdges(q *EdgeQuery, b *Body) ([]*Edge, bool) {
	mesh := pocketMesh(b)
	if mesh == nil {
		mesh = conedEdgeMesh(q, b)
	}
	if mesh == nil {
		mesh = bendEdgeMesh(q, b)
	}
	if mesh == nil {
		return nil, false
	}
	found, err := q.selectEdgesOn(mesh)
	if err != nil {
		return nil, false
	}
	nodes, ok := cutshape.PocketEdges(ownNode(mesh), ownNode(b), edgeNodes(found))
	if !ok {
		return nil, false
	}
	at := make(map[*topo.Edge]*Edge, len(nodes))
	for _, e := range b.Edges() {
		at[edgeNode(e)] = e
	}
	out := make([]*Edge, len(nodes))
	for i, n := range nodes {
		out[i] = at[n]
	}
	return out, true
}

// readsCurves reports whether an answer of q depends on what an edge's curve is known to be.
func (q *EdgeQuery) readsCurves() bool {
	return slices.ContainsFunc(q.branches, func(preds []EdgePredicate) bool {
		return slices.ContainsFunc(preds, func(p EdgePredicate) bool {
			return p.kind == selectorquery.CircularKind || p.kind == selectorquery.LongerThanKind
		})
	})
}

// pocketFaces is pocketEdges for faces.
func pocketFaces(q *FaceQuery, b *Body) ([]*Face, bool) {
	mesh := pocketMesh(b)
	if mesh == nil {
		return nil, false
	}
	found, err := q.selectFacesOn(mesh)
	if err != nil {
		return nil, false
	}
	nodes, ok := cutshape.PocketFaces(ownNode(mesh), ownNode(b), faceNodes(found))
	if !ok {
		return nil, false
	}
	at := make(map[*topo.Face]*Face, len(nodes))
	for _, f := range b.Faces() {
		at[faceNode(f)] = f
	}
	out := make([]*Face, len(nodes))
	for i, n := range nodes {
		out[i] = at[n]
	}
	return out, true
}

// selectEdges resolves sel for an operation on b, and returns edges of the shape that the operation reads (operand). The
// caller names edges of the body as it is seen, whose vertices and wedges the other shape can hold differently. So sel is
// resolved on both. Where all edges it picks on the seen shape have proven mates, those are the answer, with any edges sel
// finds beside them between faces that share none on the seen shape. Where some have none, what sel finds on the operand is
// the answer, unless a proven mate shows that it is another selection. Without either there is no answer.
func selectEdges(sel EdgeSelector, b *Body) ([]*Edge, error) {
	return selectEdgesOnShape(sel, b, false)
}

// selectEdgesOnShape resolves public handles before proving the selected edges on the operand.
func selectEdgesOnShape(sel EdgeSelector, b *Body, blend bool) ([]*Edge, error) {
	own, shape := b.whole(), b.operand()
	found, err := sel.SelectEdges(shape)
	if own == shape {
		return found, err
	}
	seen, seenErr := sel.SelectEdges(own)
	if seenErr != nil {
		if err == nil {
			return found, nil
		}
		return nil, seenErr
	}
	picked := edgeNodes(seen)
	// Only a lone direction predicate can omit slot subdivisions. Other queries may name a seam.
	if query, ok := sel.(*EdgeQuery); blend && ok && query.card.Kind == selectorquery.CardNone &&
		len(query.branches) == 1 && len(query.branches[0]) == 1 && query.branches[0][0].kind == selectorquery.ParallelToKind {
		picked = cutshape.BlendEdges(ownNode(own), picked)
	}
	mates := cutshape.NewEdgeMates(ownNode(own), ownNode(shape))
	taken, proven := mates.Of(picked)
	switch {
	case err == nil && proven && mates.OnlyAdds(edgeNodes(found), taken),
		err == nil && !proven && mates.Allow(picked, edgeNodes(found)) && mates.Covers(picked, edgeNodes(found)):
		return found, nil
	case !proven:
		return nil, fmt.Errorf(`%w: this operation reads the body as a mesh, and a selected edge has no proven counterpart there`, ErrUnsupported)
	}
	out := make([]*Edge, 0, len(taken))
	for _, e := range shape.Edges() {
		if taken[edgeNode(e)] {
			out = append(out, e)
		}
	}
	return out, nil
}

// askPocketBlend puts a blend of a blind pocket record on its kept mesh Boolean first, which decides every chamfer and
// fillet of it; the record is tried only where that refuses (agent-docs/coplanar-contact-design.md §29.15). A corner
// union's record is read the same way (prism-boolean-design Part G §3 "Corner union"), and so are flat sides that cones
// cut, whose own mesh splits the rims of a blend (agent-docs/coned-prism-design.md §7).
func askPocketBlend(ctx context.Context, b *Body) error {
	if b == nil || b.spare == nil || onMeshes(ctx) || !topo.MayAskMeshRecipe(ctx) {
		return nil
	}
	if node := ownNode(b); !b.spare.blendFirst && !cutshape.Pocket(node) && !conedprism.Holds(node) {
		return nil
	}
	return errAsksMeshes
}

// askMatchedMeshBlend prefers a notch's retained mesh when the query picks the
// same edges there. It reads the private recipe and runs before readOperands.
func askMatchedMeshBlend(ctx context.Context, b *Body, q *EdgeQuery) error {
	if b.spare == nil || !b.spare.blendOnMesh || onMeshes(ctx) || !topo.MayAskMeshRecipe(ctx) {
		return nil
	}
	seen, ok := blendProbeEdges(q, b) //nolint:contextcheck // A selector takes no context, so its mesh builds under that of the call that made the body.
	if !ok {
		return nil
	}
	mesh, err := b.shapeOf(ctx, b.spare)
	if err != nil || mesh == b {
		return err
	}
	found, ok := blendProbeEdges(q, mesh) //nolint:contextcheck // A selector takes no context, so its mesh builds under that of the call that made the body.
	if !ok || len(seen) != len(found) {
		return nil
	}
	mates := cutshape.NewEdgeMates(ownNode(b), ownNode(mesh))
	for _, edge := range seen {
		if match, ok := mates.Of([]*topo.Edge{edge}); !ok || len(match) != 1 {
			return nil
		}
	}
	match, _ := mates.Of(seen)
	if len(match) == len(found) && mates.OnlyAdds(found, match) {
		return errAsksMeshes
	}
	return nil
}

// blendProbeEdges is optional: the ordinary blend resolves and reports a missed selection.
func blendProbeEdges(q *EdgeQuery, b *Body) ([]*topo.Edge, bool) {
	edges, err := q.SelectEdges(b)
	return edgeNodes(edges), err == nil && len(edges) != 0
}

// selectBlendEdges is selectEdges for a blend of b. A recipe repeats the blend on a mesh for a later operation, which reads
// the record where the recipe is refused. The record keeps more names, so a recipe takes only what sel finds on the mesh
// itself, and is refused where that leaves out an edge sel names on the body as it is seen.
func selectBlendEdges(sel EdgeSelector, b *Body, recipe bool) ([]*Edge, error) {
	if !recipe {
		return selectEdgesOnShape(sel, b, true)
	}
	own, shape := b.whole(), b.operand()
	found, err := sel.SelectEdges(shape)
	// pickAt makes a pickedEdges edge for edge on the shape the recipe reads, so it leaves none out and names no edge of
	// the record.
	if _, made := sel.(pickedEdges); err != nil || own == shape || made {
		return found, err
	}
	seen, err := sel.SelectEdges(own)
	if err != nil {
		return found, nil //nolint:nilerr // a selection the record cannot resolve names no edge the mesh could leave out
	}
	mates := cutshape.NewEdgeMates(ownNode(own), ownNode(shape))
	if !mates.Covers(edgeNodes(seen), edgeNodes(found)) {
		return nil, fmt.Errorf(`%w: this operation reads the body as a mesh, and a selected edge has no counterpart there`, ErrUnsupported)
	}
	return found, nil
}

// selectBlendFaces is selectBlendEdges for faces.
func selectBlendFaces(sel FaceSelector, b *Body, recipe bool) ([]*Face, error) {
	if !recipe {
		return selectFaces(sel, b)
	}
	own, shape := b.whole(), b.operand()
	found, err := sel.SelectFaces(shape)
	if err != nil || own == shape {
		return found, err
	}
	seen, err := sel.SelectFaces(own)
	if err != nil {
		return found, nil //nolint:nilerr // a selection the record cannot resolve names no face the mesh could leave out
	}
	mates := cutshape.FaceMates(ownNode(own), ownNode(shape))
	if !cutshape.AllowFaces(mates, faceNodes(seen), faceNodes(found)) || !cutshape.CoversFaces(mates, faceNodes(seen), faceNodes(found)) {
		return nil, fmt.Errorf(`%w: this operation reads the body as a mesh, and a selected face has no counterpart there`, ErrUnsupported)
	}
	return found, nil
}

// selectSeenEdges resolves sel on b as the caller sees it, for an operation on b's own record. It leaves the other shape
// unbuilt.
func selectSeenEdges(sel EdgeSelector, b *Body) ([]*Edge, error) { return sel.SelectEdges(b.whole()) }

// selectSeenFaces is selectSeenEdges for faces.
func selectSeenFaces(sel FaceSelector, b *Body) ([]*Face, error) { return sel.SelectFaces(b.whole()) }

// selectFaces is selectEdges for faces.
func selectFaces(sel FaceSelector, b *Body) ([]*Face, error) {
	return selectFacesOf(sel, b, b.operand())
}

// selectFacesOf is selectFaces for an operation that reads shape, a shape of b. The mate of a face has its origins.
func selectFacesOf(sel FaceSelector, b, shape *Body) ([]*Face, error) {
	own := b.whole()
	found, err := sel.SelectFaces(shape)
	if own == shape {
		return found, err
	}
	seen, seenErr := sel.SelectFaces(own)
	if seenErr != nil {
		if err == nil {
			return found, nil
		}
		return nil, seenErr
	}
	mates := cutshape.FaceMates(ownNode(own), ownNode(shape))
	picked := faceNodes(seen)
	taken := make(map[*topo.Face]bool, len(picked))
	for _, f := range picked {
		if mates[f] != nil {
			taken[mates[f]] = true
		}
	}
	if len(taken) < len(picked) {
		if err == nil && cutshape.AllowFaces(mates, picked, faceNodes(found)) &&
			cutshape.CoversFaces(mates, picked, faceNodes(found)) {
			return found, nil
		}
		return nil, fmt.Errorf(`%w: this operation reads the body as a mesh, and a selected face has no counterpart there`, ErrUnsupported)
	}
	out := make([]*Face, 0, len(taken))
	for _, f := range shape.Faces() {
		if taken[faceNode(f)] {
			out = append(out, f)
		}
	}
	return out, nil
}
