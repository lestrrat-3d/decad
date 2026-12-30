package export

import (
	"context"
	"errors"
	"fmt"
	"slices"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/step"
	"github.com/lestrrat-3d/step/ap214"
)

// errPatchUnoriented reports a patch face whose STEP walk the shared edges
// do not decide: no neighbour reaches it, or two neighbours disagree.
var errPatchUnoriented = errors.New("a patch face's walk is not decided by its neighbours")

// isWalkedPatch reports whether a face is written by the edge-use rule
// (patchWalks): a cone or sphere face bounded by one loop, a torus face
// bounded by one loop of three edges (isHornPatch), or a pipe bend, whose two
// tube circles do not say which side of them the face lies on.
func isWalkedPatch(face *decad.Face) bool {
	loops := face.Loops()
	switch surface := face.Surface().(type) {
	case decad.Cone, decad.Sphere:
		return len(loops) == 1
	case decad.Torus:
		_, bend := statedBendRims(loops, surface)
		return bend || len(loops) == 1 && isHornPatch(loops[0])
	}
	return false
}

// ownWalkReversed is whether a face that is not a walked patch writes its
// loops against their source walk, as its own writer decides (a plane's loops
// are planeLoopsReversed's): a partial
// cylinder wall by its (θ, z) area (partialWallSense), a torus patch by its
// (θ, φ) area (torusPatchReversed), a full cylinder wall by
// orientFullCylinderWall during admission, a full cone wall by the same rule (orientFullWall), and a full torus wall
// by orientWholeTorus.
func ownWalkReversed(face *decad.Face, cylinder cylinderWallOrientation) (bool, error) {
	loops := face.Loops()
	switch surface := face.Surface().(type) {
	case decad.Cylinder:
		if len(loops) != 1 {
			return cylinder.reverse, nil
		}
		reference, ok := radialAbout(surface.Origin, surface.Axis, loops[0].CoEdges()[0].Start().Position().Value)
		if !ok {
			return false, fmt.Errorf("%w: cylinder has no radial reference", decad.ErrDegenerate)
		}
		_, reverse, err := partialWallSense(face, surface, loops[0], reference)
		return reverse, err
	case decad.Cone:
		wall, _, err := orientFullWall(face, surface.Origin, surface.Axis)
		return wall.reverse, err
	case decad.Torus:
		if len(loops) != 1 {
			reverse, agree, err := orientWholeTorus(face, surface)
			if err == nil && !agree {
				err = fmt.Errorf("%w: a torus wall's circles run one way round", errPatchUnoriented)
			}
			return reverse, err
		}
		major, _, ok := torusRadii(surface)
		if !ok {
			return false, fmt.Errorf("%w: torus has no positive radii", decad.ErrDegenerate)
		}
		sameSense, err := torusFaceSense(face, surface, major, loops[0].CoEdges()[0].Start().Position().Value)
		if err != nil {
			return false, err
		}
		return torusPatchReversed(surface, major, loops[0], sameSense)
	}
	return false, nil
}

// patchWalks decides the STEP walk of every walked patch (isWalkedPatch) by
// the edge uses it shares (decideWalks), never by a parameter-plane area,
// which a cone's or horn torus's apex vertex leaves undefined and a sphere
// has no seam-free chart for. Every other face's walk is its own writer's (ownWalkReversed).
// The result maps each patch to whether its loop is written against its
// source walk; it is empty, and no other face's walk is computed, when the
// body has no patch.
func patchWalks(ctx context.Context, body *decad.Body, cylinders map[*decad.Face]cylinderWallOrientation) (map[*decad.Face]bool, error) {
	// flipped, when given, turns each loop's uses on its own.
	steps := func(face *decad.Face, flipped []bool) []walkStep[*decad.Edge] {
		var out []walkStep[*decad.Edge]
		for i, loop := range face.Loops() {
			for _, ce := range loop.CoEdges() {
				out = append(out, walkStep[*decad.Edge]{edge: ce.Edge(), forward: ce.IsForward() != (flipped != nil && flipped[i])})
			}
		}
		return out
	}
	var fixed []walkFace[*decad.Face, *decad.Edge]
	var pending []walkFace[*decad.Face, *decad.Edge]
	// Whole torus walls are decided by their neighbours too, unless the body has nothing else.
	torusOnly := !slices.ContainsFunc(body.Faces(), func(f *decad.Face) bool { return !isWholeTorusWall(f) })
	for _, face := range body.Faces() {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		if isWalkedPatch(face) || !torusOnly && isWholeTorusWall(face) {
			pending = append(pending, walkFace[*decad.Face, *decad.Edge]{face: face, steps: steps(face, nil)})
			continue
		}
		fixed = append(fixed, walkFace[*decad.Face, *decad.Edge]{face: face, steps: steps(face, nil)})
	}
	if len(pending) == 0 {
		return map[*decad.Face]bool{}, nil
	}
	for i := range fixed {
		// A plane's loops may turn apart (planeLoopsReversed), so its uses are stated as written.
		if _, ok := fixed[i].face.Surface().(decad.Plane); ok {
			reversed, err := planeLoopsReversed(fixed[i].face)
			if err != nil {
				return nil, err
			}
			fixed[i].steps = steps(fixed[i].face, reversed)
			continue
		}
		reverse, err := ownWalkReversed(fixed[i].face, cylinders[fixed[i].face])
		if err != nil {
			return nil, err
		}
		fixed[i].reverse = reverse
	}
	return decideWalks(fixed, pending)
}

// walkStep is one directed use of an edge by a face's loops: forward when it
// runs along the edge's own direction.
type walkStep[E comparable] struct {
	edge    E
	forward bool
}

// walkFace is a face's edge uses and, once decided, whether they are written
// reversed.
type walkFace[F, E comparable] struct {
	face    F
	steps   []walkStep[E]
	reverse bool
}

// decideWalks decides each pending face's walk from the edges it shares with
// faces already decided, starting from fixed. A closed shell uses each edge
// once in each direction, so a pending face is walked so that every edge it
// shares with a decided face runs opposite to that face's use; the decided set
// grows until no face is pending. A pending face that no decided face reaches,
// or one whose shared edges ask for both walks, is errPatchUnoriented: the
// check only refuses, and every shared edge of a decided face is compared,
// never only the first.
func decideWalks[F, E comparable](fixed, pending []walkFace[F, E]) (map[F]bool, error) {
	// uses holds, for each edge, the face that first walked it and whether
	// that walk, as written, runs along the edge's own direction.
	type use struct {
		face    F
		forward bool
	}
	uses := make(map[E]use)
	record := func(f walkFace[F, E]) {
		for _, st := range f.steps {
			if _, ok := uses[st.edge]; !ok {
				uses[st.edge] = use{face: f.face, forward: st.forward != f.reverse}
			}
		}
	}
	for _, f := range fixed {
		record(f)
	}
	walks := make(map[F]bool, len(pending))
	for len(pending) > 0 {
		var next []walkFace[F, E]
		for _, f := range pending {
			decided, reverse := false, false
			for _, st := range f.steps {
				u, ok := uses[st.edge]
				if !ok || u.face == f.face {
					continue
				}
				// This face's use must oppose u: st.forward != reverse == !u.forward.
				want := st.forward == u.forward
				if decided && want != reverse {
					return nil, fmt.Errorf("%w: its shared edges ask for both walks", errPatchUnoriented)
				}
				decided, reverse = true, want
			}
			if !decided {
				next = append(next, f)
				continue
			}
			f.reverse = reverse
			walks[f.face] = reverse
			record(f)
		}
		if len(next) == len(pending) {
			return nil, fmt.Errorf("%w: no decided face shares an edge with it", errPatchUnoriented)
		}
		pending = next
	}
	return walks, nil
}

// addWalkedLoopFace writes a patch face of one loop on surface: the loop is
// walked as patchWalks decided, so it runs opposite to every neighbour's use
// of a shared edge, and the face sense is the face's outward normal against
// the surface's own.
func (b *analyticSTEPBuilder) addWalkedLoopFace(
	ctx context.Context, face *decad.Face, surface step.Reference, sameSense bool,
) (step.Reference, error) {
	reverse, ok := b.walks[face]
	if !ok {
		return 0, fmt.Errorf("%w: a patch face has no decided walk", decad.ErrUnsupported)
	}
	coedges := face.Loops()[0].CoEdges()
	oriented := make([]step.Reference, 0, len(coedges))
	for i := range coedges {
		if err := ctx.Err(); err != nil {
			return 0, err
		}
		ce := coedges[i]
		if reverse {
			ce = coedges[len(coedges)-1-i]
		}
		edge, err := b.addEdge(ce.Edge())
		if err != nil {
			return 0, err
		}
		oriented = append(oriented, b.Add(ap214.OrientedEdge("", edge, ce.IsForward() != reverse)))
	}
	bound := b.Add(ap214.FaceOuterBound("", b.Add(ap214.EdgeLoop("", oriented...)), true))
	return b.Add(ap214.AdvancedFace("", surface, sameSense, bound)), nil
}

// loopVerticesExact reports whether every vertex a loop walks is Exact. It
// only refuses: a patch vertex whose position carries a bound is not proven
// to lie on the arcs, generators and surface the file states through it, so
// the body takes the faceted writer.
func loopVerticesExact(loop *decad.Loop) bool {
	for _, ce := range loop.CoEdges() {
		if ce.Start().Position().Exactness != decad.Exact {
			return false
		}
	}
	return true
}

// arcInItsPlane reports whether both of an arc edge's vertices lie in the
// plane through the arc's Center normal to its Axis, by an exactly zero dot
// product. It only refuses: an arc record whose Axis does not hold its own
// vertices states a circle the edge does not run on.
func arcInItsPlane(edge *decad.Edge, arc decad.Arc3) bool {
	return edge.Start().Position().Value.Sub(arc.Center).Dot(arc.Axis) == 0 &&
		edge.End().Position().Value.Sub(arc.Center).Dot(arc.Axis) == 0
}
