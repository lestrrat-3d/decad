package brepmodify

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/joinedwall"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/prismboolean"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// shellViewBlend is a Fillet or Chamfer of a brep body whose record carries a
// stacked shell's rounded cavity (breprecord.Payload BossShell or PocketShell;
// agent-docs/modify-design.md Part B §2.1). The record has no exact route for
// any modify, so the body is restated as its faceted view (booleaneval.View):
// its own tessellation, with each face's exact surface kept as a retained tag.
// The selected edges map to the view's edges, and blend runs the retained edge
// blend (agent-docs/modify-design.md Part E) on the view, whose strip
// check reads every other facet of the view, the cavity walls included, as an
// obstacle.
//
// matched is false when b's record carries no shell cavity, or when some
// selected edge maps to no single edge of the view, or when blend does not
// recognize the mapped selection; the caller then keeps its own refusal.
// refs, when non-nil, maps each selected edge to its reference face of b, and
// blend receives the image of each on the view.
func shellViewBlend(ctx context.Context, env topo.Env, hooks Hooks, b *topo.Body, edges []*topo.Edge,
	refs map[*topo.Edge]*topo.Face, blend viewBlendFunc,
) (*topo.Body, bool, error) {
	bp, ok := b.Payload.(breprecord.Payload)
	if !ok || (bp.BossShell == nil && bp.PocketShell == nil) || len(edges) == 0 {
		return nil, false, nil
	}
	return retainedViewBlend(ctx, env, hooks, b, edges, refs, nil, nil, nil, joinedwall.Walls{}, blend)
}

// sidePocketViewBlend is shellViewBlend for a record carrying a side pocket's
// rounded cavity (breprecord.Payload SidePocket) or the bevels of some of a
// box's edges (BoxBevel short of all twelve), or a side opened in several rectangles (OpenedSides). Such a record has
// exact routes for some selections, so
// this runs only after they refuse.
func sidePocketViewBlend(ctx context.Context, env topo.Env, hooks Hooks, b *topo.Body, edges []*topo.Edge,
	refs map[*topo.Edge]*topo.Face, blend viewBlendFunc,
) (*topo.Body, bool, error) {
	bp, ok := b.Payload.(breprecord.Payload)
	if !ok || (!bp.OpenedSides && bp.SidePocket == nil && (bp.BoxBevel == nil || bp.BoxBevel.Full())) || len(edges) == 0 {
		return nil, false, nil
	}
	return retainedViewBlend(ctx, env, hooks, b, edges, refs, nil, nil, nil, joinedwall.Walls{}, blend)
}

// viewBlendFunc runs the retained edge blend on a faceted view: view is the
// view body, fp its payload, and edges and refs the images of the selection
// and its reference faces on the view.
type viewBlendFunc func(view *topo.Body, fp facetedrecord.Payload, edges []*topo.Edge, refs map[*topo.Edge]*topo.Face) (*topo.Body, bool, error)

// retainedViewBlend restates b as its faceted view and runs blend on the
// images of edges and refs there. untag, when non-nil, lists the faces of b
// (by index in topobuild.Faces order) whose surface the view must not keep as
// a retained tag; their facets stay in the view as plain faceted obstacles.
// charge, when non-nil, maps a face of b (by the same index) to the axial
// displacement its retained Cylinder tag states (facetedrecord Group
// HasAxialDelta, AxialDelta); a charged face that is not a retained Cylinder
// group is untagged instead. tilt, when non-nil, maps an oblique planar wall of
// b (by the same index) to the tilt its retained Plane tag states
// (applyViewTilt); a face that is not such a group is untagged instead. circles
// restates and joins the walls whose operand circle is known (joinedwall.Walls);
// where it joins any, the vertices inside the view's cylinder walls go
// (joinedwall.DropInner).
// matched follows shellViewBlend's rule.
func retainedViewBlend(ctx context.Context, env topo.Env, hooks Hooks, b *topo.Body, edges []*topo.Edge,
	refs map[*topo.Edge]*topo.Face, untag map[int]struct{}, charge map[int]float64,
	tilt map[int]viewTilt, circles joinedwall.Walls, blend viewBlendFunc,
) (*topo.Body, bool, error) {
	// The faceted view is meshed, so a caller without a mesher has none.
	if hooks.Mesher == nil {
		return nil, false, nil
	}
	fp, audit, err := booleaneval.RefinedView(ctx, b, hooks.Mesher, prismboolean.BlendViewRefinement(b))
	if err != nil {
		return nil, true, viewBuildError{err}
	}
	src := fp.Src
	groups, joined, ok := circles.Apply(fp.Groups, src, 0)
	if !ok {
		return nil, false, nil
	}
	fp.Groups, fp.Src = groups, joined
	if circles.Joined != nil {
		var dropped bool
		if fp, src, dropped, err = joinedwall.DropInner(ctx, fp, src); err != nil {
			return nil, true, viewBuildError{err}
		}
		if dropped {
			if audit, err = facetproof.AuditFacetedMesh(ctx, fp.Verts, fp.Tris); err != nil {
				return nil, true, viewBuildError{err}
			}
		}
	}
	if len(untag) > 0 || len(charge) > 0 || len(tilt) > 0 {
		groups := slices.Clone(fp.Groups)
		for gi := range untag {
			if gi < 0 || gi >= len(groups) {
				return nil, false, nil
			}
			groups[gi] = untagged(groups[gi])
		}
		for gi, delta := range charge {
			if gi < 0 || gi >= len(groups) {
				return nil, false, nil
			}
			if _, isCyl := groups[gi].Surface.(surfacegeom.Cylinder); isCyl && groups[gi].Retained {
				groups[gi].AxialDelta = delta
				groups[gi].HasAxialDelta = true
				groups[gi].ViewCharge = true
				continue
			}
			groups[gi] = untagged(groups[gi])
		}
		if !applyViewTilt(groups, tilt) {
			return nil, false, nil
		}
		fp.Groups = groups
	}
	volF, volBound, volRat, err := booleaneval.VolumeReading(ctx, audit, fp.VolSymDiff)
	if err != nil {
		return nil, true, viewBuildError{err}
	}
	volume := measurement.Measurement{Value: units.CubicMillimeters(volF),
		Exactness: measurement.ExactnessOf(volBound), Bound: units.CubicMillimeters(volBound)}
	view, err := facetedrecord.BuildWithProof(ctx, env, fp, audit, volume, volRat)
	if err != nil {
		return nil, true, viewBuildError{err}
	}
	// The view holds another mesh or other tags of the same solid, so b's
	// readings are its own.
	if err := heldmass.Tighter(view, heldmass.Of(b)); err != nil {
		return nil, true, viewBuildError{err}
	}
	fp, ok = view.Payload.(facetedrecord.Payload)
	if !ok {
		return nil, false, nil
	}
	faceMap, ok := viewFaces(b, view, fp, circles)
	if !ok {
		return nil, false, nil
	}
	mapped := make([]*topo.Edge, len(edges))
	var viewRefs map[*topo.Edge]*topo.Face
	if refs != nil {
		viewRefs = make(map[*topo.Edge]*topo.Face, len(edges))
	}
	for i, e := range edges {
		ve, ok := viewEdge(view, faceMap, e)
		if !ok {
			ve, ok = joinedRim(circles, b, view, fp, src, edges, e)
		}
		if !ok {
			return nil, false, nil
		}
		mapped[i] = ve
		if refs == nil {
			continue
		}
		ref, ok := viewFace(faceMap, ve, refs[e])
		if !ok {
			return nil, false, nil
		}
		viewRefs[ve] = ref
	}
	return blend(view, fp, uniqueEdges(mapped), viewRefs)
}

// viewBuildError marks a refusal raised while building the faceted view,
// before any blend read the selection. It reads and unwraps as the refusal it
// carries.
type viewBuildError struct{ err error }

func (e viewBuildError) Error() string { return e.err.Error() }
func (e viewBuildError) Unwrap() error { return e.err }

// viewFaces maps each face of b to the faces of its view that the face's own
// group built (facetedrecord.Payload FaceOf and Src). The view's groups are b's
// faces in topobuild.Faces order (booleaneval.View), and every face circles
// joined into one group has that group's images. ok is false when the
// view's facets name a group or face outside the two bodies.
func viewFaces(b, view *topo.Body, fp facetedrecord.Payload, circles joinedwall.Walls) (map[*topo.Face][]*topo.Face, bool) {
	source := topobuild.Faces(b)
	built := topobuild.Faces(view)
	if len(fp.FaceOf) != len(fp.Src) {
		return nil, false
	}
	out := make(map[*topo.Face][]*topo.Face, len(source))
	seen := make(map[*topo.Face]struct{}, len(built))
	for i, fi := range fp.FaceOf {
		g := fp.Src[i]
		if g < 0 || g >= len(source) || fi < 0 || fi >= len(built) {
			return nil, false
		}
		f := built[fi]
		if _, ok := seen[f]; ok {
			continue
		}
		seen[f] = struct{}{}
		out[source[g]] = append(out[source[g]], f)
	}
	for i, g := range circles.Joined {
		if i != g {
			out[source[i]] = out[source[g]]
		}
	}
	return out, true
}

// viewEdge is the one edge of view between the images of e's two faces with
// the same end positions or the same full circle. A full circle's seam vertex
// may move along the circle during tessellation.
func viewEdge(view *topo.Body, faceMap map[*topo.Face][]*topo.Face, e *topo.Edge) (*topo.Edge, bool) {
	if len(e.Faces) != 2 || e.Start == nil || e.End == nil {
		return nil, false
	}
	imageA, imageB := faceSet(faceMap[e.Faces[0]]), faceSet(faceMap[e.Faces[1]])
	var found *topo.Edge
	for _, ve := range topobuild.Edges(view) {
		if len(ve.Faces) != 2 || ve.Start == nil || ve.End == nil {
			continue
		}
		_, a0 := imageA[ve.Faces[0]]
		_, b1 := imageB[ve.Faces[1]]
		_, a1 := imageA[ve.Faces[1]]
		_, b0 := imageB[ve.Faces[0]]
		if between := (a0 && b1) || (a1 && b0); !between {
			continue
		}
		s, t := ve.Start.Position, ve.End.Position
		same := s == e.Start.Position && t == e.End.Position
		swapped := s == e.End.Position && t == e.Start.Position
		if !same && !swapped && !sameFullCircle(e, ve) {
			continue
		}
		if found != nil {
			return nil, false
		}
		found = ve
	}
	return found, found != nil
}

func sameFullCircle(a, b *topo.Edge) bool {
	x, okA := a.Curve.(surfacegeom.Circle3)
	y, okB := b.Curve.(surfacegeom.Circle3)
	return okA && okB && a.Start == a.End && b.Start == b.End &&
		x.Center == y.Center && x.Radius == y.Radius &&
		(x.Axis == y.Axis || x.Axis == y.Axis.Scale(-1))
}

// viewFace is the face of the view edge ve that is an image of ref.
func viewFace(faceMap map[*topo.Face][]*topo.Face, ve *topo.Edge, ref *topo.Face) (*topo.Face, bool) {
	if ref == nil {
		return nil, false
	}
	images := faceSet(faceMap[ref])
	for _, f := range ve.Faces {
		if _, ok := images[f]; ok {
			return f, true
		}
	}
	return nil, false
}

func faceSet(faces []*topo.Face) map[*topo.Face]struct{} {
	out := make(map[*topo.Face]struct{}, len(faces))
	for _, f := range faces {
		out[f] = struct{}{}
	}
	return out
}
