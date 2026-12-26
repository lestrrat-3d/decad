package retainedblend

import (
	"context"
	"errors"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file reads the planes and cylinder walls whose tags a move, a mirror or a turned operand left rounded
// (agent-docs/modify-design.md Part E §6.1, "Moved planes and walls"). Such a tag states TagDeparture, which no route
// reads. blendMoved restates each as a displaced one, whose AxialDelta every route charges, blends that view of the body,
// and gives the kept faces their own statements back.

// maxMovedTilt is the largest turn of a true plane from its tag that this reading takes. A move leaves about 1e-15.
const maxMovedTilt = 1e-9

// blendAny runs blend on b as it stands, and where that declines, on b with its moved tags restated.
func blendAny(ctx context.Context, env topo.Env, b *topo.Body, fp facetedrecord.Payload, edges []*topo.Edge,
	spec blendSpec, delta float64, op string) (*topo.Body, bool, error) {
	out, recognized, err := blend(ctx, env, b, fp, edges, spec, delta, op)
	if len(edges) == 0 || !b.Solid || ctx.Err() != nil || recognized && !errors.Is(err, decaderr.ErrUnsupported) {
		return out, recognized, err
	}
	moved, handled, movedErr := blendMoved(ctx, env, b, fp, edges, spec, delta, op)
	if handled && (movedErr == nil || !errors.Is(movedErr, decaderr.ErrUnsupported)) {
		return moved, true, movedErr
	}
	return out, recognized, err
}

// blendMoved runs blend where the selected edges touch a tag that a move rounded. handled is false when they touch none,
// when a touched tag has no such reading, or when no route recognizes an edge.
func blendMoved(ctx context.Context, env topo.Env, b *topo.Body, fp facetedrecord.Payload, edges []*topo.Edge,
	spec blendSpec, delta float64, op string) (*topo.Body, bool, error) {
	if !touchesMoved(b, edges) {
		return nil, false, nil
	}
	groups, ok := movedGroups(b, fp)
	if !ok {
		return nil, false, nil
	}
	kept := fp.Groups
	view, err := restate(ctx, env, b, fp, groups)
	if err != nil {
		return nil, ctx.Err() != nil, ctx.Err()
	}
	mapped, faceTo, ok := sameEdges(b, view, edges)
	viewFP, isMesh := view.Payload.(facetedrecord.Payload)
	if !ok || !isMesh {
		return nil, false, nil
	}
	if spec.asym != nil {
		refs := make(map[*topo.Edge]*topo.Face, len(edges))
		for i, e := range edges {
			refs[mapped[i]] = faceTo[spec.asym.refs[e]]
		}
		spec.asym = &asymSpec{refs: refs, other: spec.asym.other}
	}
	// Its proofs name the faces of b.
	spec.tangent = nil
	out, recognized, err := blend(ctx, env, view, viewFP, mapped, spec, delta, op)
	if err != nil || !recognized {
		return nil, recognized, err
	}
	built, isMesh := out.Payload.(facetedrecord.Payload)
	if !isMesh || len(built.Groups) < len(kept) {
		return nil, true, fmt.Errorf("%w: the blended body lost its payload", decaderr.ErrBooleanFailed)
	}
	next := slices.Clone(built.Groups)
	for i, g := range kept {
		next[i].NormalBound, next[i].AxialDelta, next[i].HasAxialDelta, next[i].ViewCharge =
			g.NormalBound, g.AxialDelta, g.HasAxialDelta, g.ViewCharge
	}
	for i := len(kept); i < len(next); i++ {
		next[i] = turnedStrip(next[i], i, built)
	}
	out, err = restate(ctx, env, out, built, next)
	return out, true, err
}

// touchesMoved reports whether a face beside an edge, or at one of its ends, has a tag that states a departure.
func touchesMoved(b *topo.Body, edges []*topo.Edge) bool {
	moved := func(e *topo.Edge) bool {
		return slices.ContainsFunc(e.Faces, func(f *topo.Face) bool { return f != nil && f.RetainedTag && f.TagDeparture != 0 })
	}
	if slices.ContainsFunc(edges, moved) {
		return true
	}
	ends := map[*topo.Vertex]struct{}{}
	for _, e := range edges {
		ends[e.Start], ends[e.End] = struct{}{}, struct{}{}
	}
	delete(ends, nil)
	return slices.ContainsFunc(topobuild.Edges(b), func(e *topo.Edge) bool {
		_, start := ends[e.Start]
		_, end := ends[e.End]
		return (start || end) && moved(e)
	})
}

// movedGroups is fp's groups with each departed Plane and Cylinder tag restated as a displaced one. A tag with no such
// reading stays as it is, and its own refusal stands. ok is false when none is restated.
func movedGroups(b *topo.Body, fp facetedrecord.Payload) ([]facetedrecord.Group, bool) {
	groups := slices.Clone(fp.Groups)
	faces := topobuild.Faces(b)
	type reading struct {
		delta float64
		truth *topo.TruePlane
	}
	read := make(map[int]reading)
	for t, fi := range fp.FaceOf {
		gi := fp.Src[t]
		if _, done := read[gi]; done || fi < 0 || fi >= len(faces) {
			continue
		}
		if d, truth, ok := movedDelta(faces[fi], fp.Verts); ok {
			read[gi] = reading{d, truth}
		}
	}
	for gi, r := range read {
		g := &groups[gi]
		_, cylinder := g.Surface.(surfacegeom.Cylinder)
		g.NormalBound, g.AxialDelta, g.HasAxialDelta, g.ViewCharge = 0, r.delta, true, cylinder
		// The plane stays what these corners fixed, whatever corners the blend gives the face.
		if r.truth != nil {
			g.TruePlane = r.truth
		}
	}
	return groups, len(read) > 0
}

// movedDelta bounds how far the true surface of f lies from its departed tag near any of verts: the displacement the
// routes charge, and for a plane the statement it was read from. ok is false for a face whose tag states no departure or
// has no such bound.
func movedDelta(f *topo.Face, verts []r3.Vec) (float64, *topo.TruePlane, bool) {
	if !f.RetainedTag || !(f.TagDeparture > 0) || f.Denoted != nil || f.ExtentDelta != 0 || f.InsetPlane {
		return 0, nil, false
	}
	stated, ok := faceDelta(f)
	if !ok {
		return 0, nil, false
	}
	switch tag := f.Surface.(type) {
	case surfacegeom.Plane:
		// Every departure of a retained plane keeps the true face planar, so its corners fix the true plane.
		truth := f.TruePlane
		if truth.Unproven() {
			return 0, nil, false
		}
		if !truth.Names(tag) {
			if stated != 0 {
				return 0, nil, false
			}
			truth = facetedrecord.FaceTruePlane(tag, f)
		}
		if truth.Exact() {
			return 0, truth, true
		}
		corners, through := truth.Corners()
		if !through {
			return 0, nil, false
		}
		off, tilt, ok := planeGap(tag, corners)
		if !ok || !(tilt <= maxMovedTilt) {
			return 0, nil, false
		}
		reach := 0.0
		for _, v := range verts {
			reach = max(reach, v.Sub(corners[0].At).Len())
		}
		// A blend's own points lie within its body's size of the held corners.
		return proofbound.AbsSumUpper(off, proofbound.ProductUpper(tilt, 3*reach)), truth, true
	case surfacegeom.Cylinder:
		// The departure holds at least HeldNormalTerm of twice the displacement (facetedrecord.PlacedTagDeparture,
		// departedStrip), which is four times it over the radius.
		radius, err := tag.Radius.In(units.Millimeter)
		if err != nil || !(radius > 0) || !(f.TagDeparture <= maxMovedTilt) {
			return 0, nil, false
		}
		return proofbound.AbsSumUpper(stated, proofbound.ProductUpper(f.TagDeparture, radius/4)), nil, true
	}
	return 0, nil, false
}

// planeGap bounds the plane through a point of each corner's ball against tag: how far it lies off tag at the corners,
// and how far it turns from tag. With e_i the distance of corner i from tag plus its bound and g_i the reciprocal of the
// triangle's height over side i, the plane rises by at most Σ e_i·g_i per unit. Its points stand beside the corners by up
// to their bounds, which at most doubles that while Σ bound_i·g_i stays below a half.
func planeGap(tag surfacegeom.Plane, corners [3]topo.TrueCorner) (float64, float64, bool) {
	n, ok := tag.Frame.N().Normalize()
	if !ok {
		return 0, 0, false
	}
	o := tag.Frame.Origin()
	area := math.Abs(corners[1].At.Sub(corners[0].At).Cross(corners[2].At.Sub(corners[0].At)).Dot(n))
	off, rise, beside := 0.0, 0.0, 0.0
	for i, c := range corners {
		e := proofbound.AbsSumUpper(math.Abs(n.Dot(c.At.Sub(o))), c.Bound, 16*ulp*(1+c.At.Len()+o.Len()))
		g := corners[(i+1)%3].At.Sub(corners[(i+2)%3].At).Len() / area
		off = max(off, e)
		rise = proofbound.AbsSumUpper(rise, proofbound.ProductUpper(e, g))
		beside = proofbound.AbsSumUpper(beside, proofbound.ProductUpper(c.Bound, g))
	}
	if !(area > 0) || !(beside <= 0.5) || proofbound.IsNonFinite(rise) {
		return 0, 0, false
	}
	// The last factor covers the rounding of area and g.
	return 2 * off, 2 * rise * (1 + 1e-9), true
}

// turnedStrip is the group gi a route built, stated for true planes that may turn from their tags. A curved tag states
// its departure already. A plane's displacement holds at each held vertex, so the three farthest apart bound its turn, and
// it keeps them as its true plane. A plane with no such bound keeps no tag.
func turnedStrip(g facetedrecord.Group, gi int, fp facetedrecord.Payload) facetedrecord.Group {
	tag, plane := g.Surface.(surfacegeom.Plane)
	if !plane || !g.Retained || !g.HasAxialDelta || g.AxialDelta == 0 {
		return g
	}
	n, o := tag.Frame.N(), tag.Frame.Origin()
	var held []topo.TrueCorner
	for t, tri := range fp.Tris {
		if fp.Src[t] != gi {
			continue
		}
		for _, v := range tri {
			at := fp.Verts[v]
			held = append(held, topo.TrueCorner{At: at,
				Bound: proofbound.AbsSumUpper(math.Abs(n.Dot(at.Sub(o))), g.AxialDelta, 16*ulp*(1+at.Len()+o.Len()))})
		}
	}
	corners, ok := facetedrecord.CornersApart(held)
	if ok {
		if _, tilt, bounded := planeGap(tag, corners); bounded && tilt < 1 {
			g.NormalBound, g.TruePlane = tilt, topo.TruePlaneThrough(tag, corners)
			return g
		}
	}
	g.Surface, g.Retained, g.Reversed, g.AxialDelta, g.HasAxialDelta = nil, false, false, 0, false
	return g
}

// restate rebuilds body, whose payload is fp, with other tags of the same solid. Its mesh and readings stay.
func restate(ctx context.Context, env topo.Env, body *topo.Body, fp facetedrecord.Payload,
	groups []facetedrecord.Group) (*topo.Body, error) {
	oldGeom, err := groupGeom(ctx, faceIndexOf(body), fp, true)
	if err != nil {
		return nil, err
	}
	fp.Groups = groups
	out, err := buildCharged(ctx, env, fp, oldGeom)
	if err != nil {
		return nil, err
	}
	// Only tags changed, so out is the same solid and body's readings hold.
	if err := heldmass.Tighter(out, heldmass.Of(body)); err != nil {
		return nil, err
	}
	return out, nil
}

// sameEdges maps edges of b to view, a body of the same mesh and groups, and every face of b with them. ok is false when
// the two list their edges differently.
func sameEdges(b, view *topo.Body, edges []*topo.Edge) ([]*topo.Edge, map[*topo.Face]*topo.Face, bool) {
	here, there := topobuild.Edges(b), topobuild.Edges(view)
	facesHere, facesThere := topobuild.Faces(b), topobuild.Faces(view)
	if len(here) != len(there) || len(facesHere) != len(facesThere) {
		return nil, nil, false
	}
	faceTo := make(map[*topo.Face]*topo.Face, len(facesHere))
	for i, f := range facesHere {
		faceTo[f] = facesThere[i]
	}
	at := func(v *topo.Vertex) r3.Vec {
		if v == nil {
			return r3.NewVec(math.Inf(1), 0, 0)
		}
		return v.Position
	}
	out := make([]*topo.Edge, len(edges))
	for i, e := range edges {
		k := slices.Index(here, e)
		if k < 0 || at(e.Start) != at(there[k].Start) || at(e.End) != at(there[k].End) || len(e.Faces) != len(there[k].Faces) {
			return nil, nil, false
		}
		for j, f := range e.Faces {
			if faceTo[f] != there[k].Faces[j] {
				return nil, nil, false
			}
		}
		out[i] = there[k]
	}
	return out, faceTo, true
}
