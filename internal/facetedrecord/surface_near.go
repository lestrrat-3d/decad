package facetedrecord

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// SettledNear is body's faceted payload for an operation that edits one region of the held mesh: its VertexBound takes in
// the surface patches that near admits, which it reads on their first use. A payload that does not place the patches itself
// reads them all, and every vertex takes the largest. Where they have no bound the payload stays as it is: the result
// inherits the check, and is unproven with it.
func SettledNear(ctx context.Context, body *topo.Body, near func(topo.SurfacePatch) bool) (Payload, bool, error) {
	fp, ok, _, err := settledNear(ctx, body, near)
	return fp, ok, err
}

// SettledWhole is SettledNear over every patch of body. whole reports that the payload's VertexBound then bounds every vertex
// of the held mesh with no patch left to read, which is false where a patch has no bound and where a check does not list
// all its edges, whether it lists any or none.
func SettledWhole(ctx context.Context, body *topo.Body) (fp Payload, whole bool, err error) {
	fp, _, whole, err = settledNear(ctx, body, func(topo.SurfacePatch) bool { return true })
	return fp, whole && !topo.PartialSurface(body.SurfaceChecks()), err
}

func settledNear(ctx context.Context, body *topo.Body, near func(topo.SurfacePatch) bool) (_ Payload, ok, whole bool, _ error) {
	fp, ok := body.Payload.(Payload)
	if !ok || len(fp.VertexBound) != len(fp.Verts) {
		return fp, ok, false, nil
	}
	checks := body.SurfaceChecks()
	if len(checks) == 0 {
		return fp, true, true, nil
	}
	if slices.ContainsFunc(checks, func(c *topo.HeldCheck) bool { return !slices.Contains(fp.HeldChecks, c) }) {
		most, err := body.SurfaceBound(ctx)
		if err != nil {
			return fp, true, false, ctx.Err()
		}
		raised := slices.Clone(fp.VertexBound)
		for v := range raised {
			raised[v] = max(raised[v], most)
		}
		return fp.withVertexBound(raised, most), true, true, nil
	}
	edges := topo.SurfaceEdges(checks)
	want := make([]bool, len(edges))
	for i, e := range edges {
		want[i] = near(e)
	}
	if !slices.Contains(want, true) {
		return fp, true, !slices.Contains(want, false), nil
	}
	// A loose patch is too wide to work on, so it leaves the edit as one without a bound does.
	patches, _, err := topo.SurfacePatchesOf(topo.WithoutLoose(ctx), checks, want)
	if err != nil {
		return fp, true, false, ctx.Err()
	}
	bm, err := meshbool.PrepContext(ctx, fp.Verts, fp.Tris, fp.Src)
	if err != nil {
		return fp, true, false, err
	}
	bm.SetVertexBounds(fp.VertexBound)
	if err := bm.ApplyPatches(ctx, patches); err != nil {
		return fp, true, false, err
	}
	raised, most := slices.Clone(fp.VertexBound), 0.0
	for t, tri := range fp.Tris {
		// The facet's own bound is no larger than its corners' unless a patch raised it.
		if by := bm.FacetBound[t]; by > max(fp.VertexBound[tri[0]], fp.VertexBound[tri[1]], fp.VertexBound[tri[2]]) {
			most = max(most, by)
			for _, v := range tri {
				raised[v] = max(raised[v], by)
			}
		}
	}
	return fp.withVertexBound(raised, most), true, !slices.Contains(want, false), nil
}

// withVertexBound is fp with the larger bounds raised, of which most is the largest.
func (fp Payload) withVertexBound(raised []float64, most float64) Payload {
	boundary := fp.BoundaryBound()
	fp.VertexBound, fp.MeshBound = raised, max(fp.MeshBound, most)
	fp.BindBoundary(max(boundary, most))
	fp.BindLateBoundary(nil)
	return fp
}

// InBox admits the patches that may reach into the box lo–hi.
func InBox(lo, hi r3.Vec) func(topo.SurfacePatch) bool {
	return func(p topo.SurfacePatch) bool {
		// The largest coordinate's share covers the rounding of the sums.
		r := p.Radius + 1e-12*max(math.Abs(p.A.X), math.Abs(p.A.Y), math.Abs(p.A.Z), math.Abs(p.B.X), math.Abs(p.B.Y), math.Abs(p.B.Z))
		return !(max(p.A.X, p.B.X)+r < lo.X || min(p.A.X, p.B.X)-r > hi.X ||
			max(p.A.Y, p.B.Y)+r < lo.Y || min(p.A.Y, p.B.Y)-r > hi.Y ||
			max(p.A.Z, p.B.Z)+r < lo.Z || min(p.A.Z, p.B.Z)-r > hi.Z)
	}
}

const (
	// blendReach times its size is how far from its edge a blend works, unless the edge is sharper than blendSharp.
	blendReach = 8
	// blendSharp is the cosine between two faces' normals past which a fillet meets them farther out: its contacts lie
	// size·tan(φ/2) from the edge for an angle φ between the normals, 7 sizes at this cosine.
	blendSharp = -0.96
)

// NearBlend admits the patches that may reach the material a blend of size along edges works on.
func NearBlend(body *topo.Body, edges []*topo.Edge, size float64) func(topo.SurfacePatch) bool {
	all := func(topo.SurfacePatch) bool { return true }
	fp, ok := body.Payload.(Payload)
	if !ok || len(fp.FaceOf) != len(fp.Tris) || !(size > 0) {
		return all
	}
	beside, index := map[int]struct{}{}, 0
	for _, l := range body.Lumps {
		for _, s := range l.Shells {
			for _, f := range s.Faces {
				if slices.ContainsFunc(f.Loops, func(loop *topo.Loop) bool {
					return slices.ContainsFunc(loop.CoEdges, func(ce topo.CoEdge) bool { return slices.Contains(edges, ce.Edge) })
				}) {
					beside[index] = struct{}{}
				}
				index++
			}
		}
	}
	// The held chains between two of those faces hold those of the edges.
	owner := map[[2]int]int{}
	for t, tri := range fp.Tris {
		if _, ok := beside[fp.FaceOf[t]]; ok {
			for k := range 3 {
				owner[[2]int{tri[k], tri[(k+1)%3]}] = t
			}
		}
	}
	normal := func(t int) (r3.Vec, bool) {
		tri := fp.Tris[t]
		return fp.Verts[tri[1]].Sub(fp.Verts[tri[0]]).Cross(fp.Verts[tri[2]].Sub(fp.Verts[tri[0]])).Normalize()
	}
	var boxes []func(topo.SurfacePatch) bool
	for side, t := range owner {
		other, ok := owner[[2]int{side[1], side[0]}]
		if side[0] > side[1] || !ok || fp.FaceOf[t] == fp.FaceOf[other] {
			continue
		}
		n, ok1 := normal(t)
		m, ok2 := normal(other)
		if !ok1 || !ok2 || n.Dot(m) < blendSharp {
			return all
		}
		a, b := fp.Verts[side[0]], fp.Verts[side[1]]
		by := proofbound.ProductUpper(blendReach, size)
		grow := r3.Vec{X: by, Y: by, Z: by}
		boxes = append(boxes, InBox(r3.Vec{X: min(a.X, b.X), Y: min(a.Y, b.Y), Z: min(a.Z, b.Z)}.Sub(grow),
			r3.Vec{X: max(a.X, b.X), Y: max(a.Y, b.Y), Z: max(a.Z, b.Z)}.Add(grow)))
	}
	if len(boxes) == 0 {
		return all
	}
	return func(p topo.SurfacePatch) bool {
		return slices.ContainsFunc(boxes, func(in func(topo.SurfacePatch) bool) bool { return in(p) })
	}
}
