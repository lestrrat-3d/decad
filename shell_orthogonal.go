package decad

import (
	"context"
	"errors"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/brepmodify"
	"github.com/lestrrat-3d/decad/internal/extent"
	"github.com/lestrrat-3d/decad/internal/gridshell"
	"github.com/lestrrat-3d/decad/internal/modifyoption"
	"github.com/lestrrat-3d/decad/internal/orthoshell"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// shellOrthogonal shells a faceted solid every one of whose faces squares to a world axis, such as a
// mesh solid made by SolidFromMesh (agent-docs/orthogonal-design.md). An inward shell of a Boolean
// result goes to internal/gridshell first, and one it leaves is built as a mesh solid's. The cavity is the solid eroded by a cube of side 2t,
// computed on a grid of the solid's coordinates and those coordinates ± t, where only the faces that are not
// removed ask for a wall; the
// result is the body cut by that cavity, made a mesh solid. ok is false when the route does not
// apply, and the caller takes the receiver's own route: the receiver is not a faceted body, it
// holds a vertex with a bound, or a triangle is not square to an axis.
func shellOrthogonal(ctx context.Context, d *Document, b *Body, call brepmodify.ShellCall) (result *Body, ok bool, err error) {
	payload, isFaceted := bodyNode(b).ReadPayload().(facetedPayload)
	if !isFaceted || len(payload.Tris) == 0 {
		return nil, false, nil
	}
	for _, beta := range payload.VertexBound {
		if beta != 0 {
			return nil, false, nil
		}
	}
	removed := make([]bool, len(payload.Tris))
	if !call.NoOpenings {
		removed = faceTriangles(b, payload, call.Removed)
	}
	if call.Inward && gridshell.Applies(payload) {
		// A Boolean result shells through its exact sections. One they refuse keeps the grid's walls.
		node, built, err := gridshell.Shell(ctx, envOf(b.n.Doc, documentHandle(b.n.Doc).producerID(ctx)), payload, removed, call)
		if err != nil {
			return nil, true, err
		}
		if built {
			out, err := commitModifyResult(ctx, OperationShell, b, bodyHandle(node))
			return out, true, err
		}
	}
	if out, ok, err := roundMeshBox(ctx, d, b, payload.Verts, payload.Tris, removed, call); ok || err != nil {
		if err != nil {
			return nil, true, err
		}
		placed, err := commitModifyResult(ctx, OperationShell, b, out)
		return placed, true, err
	}
	return shellOrthogonalOnce(ctx, d, b, payload, removed, call.Tmm, !call.Inward)
}

// roundMeshBox builds the rounded outward shell of a mesh solid that is a box,
// uncommitted.
func roundMeshBox(ctx context.Context, d *Document, b *Body, verts []r3.Vec, tris [][3]int, removed []bool,
	call brepmodify.ShellCall) (*Body, bool, error) {
	lo, hi, faces, ok := orthoshell.Box(verts, tris, removed)
	if call.Inward || !ok {
		return nil, false, nil
	}
	frame, err := r3.NewFrame(r3.Vec{}, r3.NewVec(1, 0, 0), r3.NewVec(0, 1, 0))
	if err != nil {
		return nil, false, err
	}
	node, ok, err := brepmodify.RoundBox(ctx, envOf(b.n.Doc, d.producerID(ctx)), brepmodify.Box{
		Frame: frame, Xform: r3.Identity(), Lo: lo, Hi: hi, Removed: faces,
	}, call)
	if err != nil || !ok {
		return nil, ok, err
	}
	return bodyHandle(node), true, nil
}

// shellOrthogonalCentered is shellOrthogonal for the Centered sense: the wall is half the thickness
// either side of the surface (orthoshell.CenteredWalls). ok is false on the same terms.
func shellOrthogonalCentered(ctx context.Context, d *Document, b *Body, call brepmodify.ShellCall) (*Body, bool, error) {
	payload, isFaceted := bodyNode(b).ReadPayload().(facetedPayload)
	if !isFaceted || len(payload.Tris) == 0 {
		return nil, false, nil
	}
	for _, beta := range payload.VertexBound {
		if beta != 0 {
			return nil, false, nil
		}
	}
	removed := make([]bool, len(payload.Tris))
	if !call.NoOpenings {
		removed = faceTriangles(b, payload, call.Removed)
	}
	wallVerts, wallTris, err := orthoshell.CenteredWalls(payload.Verts, payload.Tris, removed, call.Tmm)
	sharp := orthoshell.SharpCorner(payload.Verts, payload.Tris, removed)
	return commitShellWalls(ctx, d, b, nil, wallVerts, wallTris, sharp, err)
}

// shellOrthogonalOnce builds the walls of thickness t as a mesh and makes them the body that replaces b.
func shellOrthogonalOnce(ctx context.Context, d *Document, b *Body, payload facetedPayload, removed []bool, t float64, outward bool) (*Body, bool, error) {
	wallVerts, wallTris, err := orthoshell.Walls(payload.Verts, payload.Tris, removed, t, outward)
	sharp := !outward && orthoshell.SharpCorner(payload.Verts, payload.Tris, removed)
	return commitShellWalls(ctx, d, b, nil, wallVerts, wallTris, sharp, err)
}

// commitShellWalls makes the walls the orthoshell built, placed by moves, the body that replaces b, or maps its
// refusal. sharp marks a body whose inner corners are sharp where the true wall is rounded.
func commitShellWalls(ctx context.Context, d *Document, b *Body, moves []r3.Transform, wallVerts []r3.Vec,
	wallTris [][3]int, sharp bool, err error) (*Body, bool, error) {
	switch {
	case errors.Is(err, orthoshell.ErrNotOrthogonal):
		return nil, false, nil
	case errors.Is(err, orthoshell.ErrDegenerate):
		return nil, true, fmt.Errorf("%w: %s", ErrDegenerate, err)
	case errors.Is(err, orthoshell.ErrUnsupported):
		return nil, true, fmt.Errorf("%w: %s", ErrUnsupported, err)
	case err != nil:
		return nil, true, err
	}
	mesh, err := NewMeshBody(ctx, wallVerts, wallTris)
	if err != nil {
		return nil, true, err
	}
	walls, err := solidFromMeshBody(ctx, d, mesh)
	if err != nil {
		if cerr := ctx.Err(); cerr != nil {
			return nil, true, cerr
		}
		return nil, true, fmt.Errorf("%w: the shell's walls are not a solid the evaluator can prove: %s", ErrUnsupported, err)
	}
	out, err := commitShellMoved(ctx, d, b, walls, moves, sharp)
	return out, true, err
}

// commitShellMoved places result by each of moves in turn and makes it the body that replaces b. sharp is
// commitShellWalls'; a placement does not keep the mark, so it is set on the placed body.
func commitShellMoved(ctx context.Context, d *Document, b, result *Body, moves []r3.Transform,
	sharp bool) (*Body, error) {
	round := bodyNode(result).RoundOuter
	for _, m := range moves {
		placed, err := placeBodyPayload(ctx, result, d, d.producerID(ctx), m, false)
		if err != nil {
			return nil, err
		}
		result = placed
	}
	bodyNode(result).SharpWall = sharp
	bodyNode(result).RoundOuter = round
	return commitModifyResult(ctx, OperationShell, b, result)
}

// shellUnmoved shells a moved faceted solid through the exact mesh it was moved from, and places the walls by the
// same moves. It is tried where the body's own route refuses. centered takes the Centered walls. ok is false
// where the body records no such mesh, or one that route leaves too.
func shellUnmoved(ctx context.Context, d *Document, b *Body, call brepmodify.ShellCall, centered bool) (*Body, bool, error) {
	payload, isFaceted := bodyNode(b).ReadPayload().(facetedPayload)
	if !isFaceted {
		return nil, false, nil
	}
	held := payload.UnmovedRecord()
	if held == nil || len(held.Source.Tris) != len(payload.Tris) {
		return nil, false, nil
	}
	source := *held.Source
	removed := make([]bool, len(payload.Tris))
	if !call.NoOpenings {
		removed = faceTriangles(b, payload, call.Removed)
	}
	if centered {
		wallVerts, wallTris, err := orthoshell.CenteredWalls(source.Verts, source.Tris, removed, call.Tmm)
		sharp := orthoshell.SharpCorner(source.Verts, source.Tris, removed)
		return commitShellWalls(ctx, d, b, held.Motions, wallVerts, wallTris, sharp, err)
	}
	if call.Inward && gridshell.Applies(source) {
		node, built, err := gridshell.Shell(ctx, envOf(b.n.Doc, d.producerID(ctx)), source, removed, call)
		if err != nil {
			return nil, true, err
		}
		if built {
			out, err := commitShellMoved(ctx, d, b, bodyHandle(node), held.Motions, false)
			return out, true, err
		}
	}
	if out, ok, err := roundMeshBox(ctx, d, b, source.Verts, source.Tris, removed, call); ok || err != nil {
		if err != nil {
			return nil, true, err
		}
		placed, err := commitShellMoved(ctx, d, b, out, held.Motions, false)
		return placed, true, err
	}
	wallVerts, wallTris, err := orthoshell.Walls(source.Verts, source.Tris, removed, call.Tmm, !call.Inward)
	sharp := call.Inward && orthoshell.SharpCorner(source.Verts, source.Tris, removed)
	return commitShellWalls(ctx, d, b, held.Motions, wallVerts, wallTris, sharp, err)
}

// shellOrthogonalPerDirection is shellOrthogonal for walls whose thickness depends on the direction they face
// (FaceThickness): the cavity is the solid eroded by the box that reaches each direction's own thickness.
func shellOrthogonalPerDirection(ctx context.Context, d *Document, b *Body, call brepmodify.ShellCall,
	faces []modifyoption.FaceThickness, sense ShellSense) (*Body, bool, error) {
	if sense != Inward {
		return nil, true, fmt.Errorf(`%w: FaceThickness takes an Inward shell`, ErrDegenerate)
	}
	tNeg := [3]float64{call.Tmm, call.Tmm, call.Tmm}
	tPos := tNeg
	for _, f := range faces {
		if f.Axis < 0 || f.Axis > 2 {
			return nil, true, fmt.Errorf(`%w: FaceThickness names a direction that is not a world axis direction`, ErrDegenerate)
		}
		mm, _, err := extent.MagnitudeInBounded(f.T, units.Length, units.Millimeter, "the face thickness")
		if err != nil {
			return nil, true, err
		}
		if mm == 0 {
			return nil, true, fmt.Errorf(`%w: a zero face thickness leaves no wall`, ErrDegenerate)
		}
		if f.Sign < 0 {
			tNeg[f.Axis] = mm
		} else {
			tPos[f.Axis] = mm
		}
	}
	payload, isFaceted := bodyNode(b).ReadPayload().(facetedPayload)
	if !isFaceted || len(payload.Tris) == 0 {
		return nil, false, nil
	}
	for _, beta := range payload.VertexBound {
		if beta != 0 {
			return nil, false, nil
		}
	}
	removed := make([]bool, len(payload.Tris))
	if !call.NoOpenings {
		removed = faceTriangles(b, payload, call.Removed)
	}
	wallVerts, wallTris, err := orthoshell.WallsPerDirection(payload.Verts, payload.Tris, removed, tNeg, tPos)
	sharp := orthoshell.SharpCorner(payload.Verts, payload.Tris, removed)
	return commitShellWalls(ctx, d, b, nil, wallVerts, wallTris, sharp, err)
}

// faceTriangles marks the facets of payload that belong to the given faces of b.
func faceTriangles(b *Body, payload facetedPayload, faces []*topo.Face) []bool {
	gone := map[*topo.Face]bool{}
	for _, f := range faces {
		gone[f] = true
	}
	var all []*topo.Face
	for _, l := range bodyNode(b).ReadLumps() {
		for _, sh := range l.Shells {
			all = append(all, sh.Faces...)
		}
	}
	marked := make([]bool, len(payload.Tris))
	for i, f := range payload.FaceOf {
		if f >= 0 && f < len(all) && gone[all[f]] {
			marked[i] = true
		}
	}
	return marked
}
