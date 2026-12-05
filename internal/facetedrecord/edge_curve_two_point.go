package facetedrecord

import (
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/capplane"
	"github.com/lestrrat-3d/decad/internal/facetedtopology"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stitchflux"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// twoPointRim proves the sweep of one held chord on an exact horizontal cap.
// The endpoint seams bound the true corners and the rim tube excludes a long
// sweep (faceted-source-retention-design §10.1).
func twoPointRim(ctx context.Context, e *facetedtopology.Edge, plan facetedtopology.Result, faces []*topo.Face,
	verts []r3.Vec, tris [][3]int, facetFace []int, beta []float64) (surfacegeom.Curve, bool) {
	if len(e.Vertices) != 2 || e.Vertices[0] == e.Vertices[1] {
		return nil, false
	}
	// Each candidate scans the retained cap and seam graph. Keep the retry
	// bounded; larger bodies retain the existing faceted curve.
	if len(plan.Edges) > 1024 || len(tris) > 65536 || len(plan.Edges)*len(tris) > 2_000_000 {
		return nil, false
	}
	pi, wi := e.Faces[0], e.Faces[1]
	pl, ok := faces[pi].Surface.(surfacegeom.Plane)
	if !ok {
		pi, wi = wi, pi
		pl, ok = faces[pi].Surface.(surfacegeom.Plane)
		if !ok {
			return nil, false
		}
	}
	cyl, ok := faces[wi].Surface.(surfacegeom.Cylinder)
	if !ok || (pl.Frame.N() != (r3.Vec{Z: 1}) && pl.Frame.N() != (r3.Vec{Z: -1})) ||
		(cyl.Axis != (r3.Vec{Z: 1}) && cyl.Axis != (r3.Vec{Z: -1})) {
		return nil, false
	}
	if faces[pi].ExtentDelta != 0 || (faces[pi].HasAxialDelta && faces[pi].AxialDelta != 0) ||
		(faces[wi].HasAxialDelta && faces[wi].AxialDelta != 0) {
		return nil, false
	}
	capPlane, ok := capplane.OfFace(faces[pi])
	if !ok || !capPlane.HoldsFrame(pl.Frame) {
		return nil, false
	}
	for i, t := range tris {
		if i%256 == 0 && ctx.Err() != nil {
			return nil, false
		}
		if facetFace[i] == pi && (!capPlane.Holds(verts[t[0]]) || !capPlane.Holds(verts[t[1]]) || !capPlane.Holds(verts[t[2]])) {
			return nil, false
		}
	}
	a, b := e.Vertices[0], e.Vertices[1]
	held := []r3.Vec{verts[a], verts[b]}
	bounds := []float64{beta[a], beta[b]}
	curve, ok := RetainedEdgeCurve(faces[pi], faces[wi], held, bounds, true)
	if !ok {
		return nil, false
	}
	circle, ok := curve.(surfacegeom.Circle3)
	if !ok || !proofbound.FiniteVec(circle.Center) || circle.Center.X != cyl.Origin.X || circle.Center.Y != cyl.Origin.Y ||
		circle.Center.Z != pl.Frame.Origin().Z {
		return nil, false
	}
	radius, ok := millimeters(circle.Radius)
	exactRadius, exact := stitchflux.RatMillimetres(cyl.Radius)
	if !ok || !exact || exactRadius.Cmp(new(big.Rat).SetFloat64(radius)) != 0 {
		return nil, false
	}
	r0 := rimCornerRadius(ctx, a, pi, wi, plan.Edges, verts, beta, pl.Frame.Origin().Z)
	r1 := rimCornerRadius(ctx, b, pi, wi, plan.Edges, verts, beta, pl.Frame.Origin().Z)
	if math.IsInf(r0, 0) || math.IsInf(r1, 0) {
		return nil, false
	}
	w := max(r0, r1)
	if !(w >= 0) || math.IsInf(w, 0) || !oppositeOutsideTube(circle.Center, radius, held, w) {
		return nil, false
	}
	u, ok := perpendicular(circle.Axis)
	if !ok {
		return nil, false
	}
	v := circle.Axis.Cross(u)
	theta := make([]float64, 2)
	for i, p := range held {
		d := p.Sub(circle.Center)
		theta[i] = math.Atan2(d.Dot(v), d.Dot(u))
	}
	scale := max(1, math.Abs(circle.Center.X), math.Abs(circle.Center.Y), math.Abs(circle.Center.Z), radius)
	sign, ok := sweepSignWithWitness(theta, max(r0, r1), radius, 64*edgeEps*scale)
	if !ok {
		return nil, false
	}
	return surfacegeom.Arc3{Center: circle.Center, Axis: circle.Axis.Scale(sign), Radius: circle.Radius}, true
}

// oppositeOutsideTube proves that both x-extreme points of the circle lie
// outside the segment's axis-aligned tube. Exact rational comparisons avoid
// rounding an extreme toward the tube.
func oppositeOutsideTube(c r3.Vec, radius float64, held []r3.Vec, w float64) bool {
	rat := func(x float64) *big.Rat { return new(big.Rat).SetFloat64(x) }
	centre, r, width := rat(c.X), rat(radius), rat(w)
	lo := new(big.Rat).Sub(rat(min(held[0].X, held[1].X)), width)
	hi := new(big.Rat).Add(rat(max(held[0].X, held[1].X)), width)
	return new(big.Rat).Sub(centre, r).Cmp(lo) < 0 && new(big.Rat).Add(centre, r).Cmp(hi) > 0
}

// rimCornerRadius implements the seam bound of flush-contact §4.3 for a
// horizontal cap. Every seam vertex other than the corner must clear the cap
// by its largest bound; otherwise this reader declines.
func rimCornerRadius(ctx context.Context, vertex, plane, wall int, edges []*facetedtopology.Edge, verts []r3.Vec,
	beta []float64, z float64) float64 {
	third := -1
	for i, e := range edges {
		if i%256 == 0 && ctx.Err() != nil {
			return math.Inf(1)
		}
		if e.Faces[0] != plane && e.Faces[1] != plane {
			continue
		}
		if e.Vertices[0] != vertex && e.Vertices[len(e.Vertices)-1] != vertex {
			continue
		}
		other := e.Faces[0]
		if other == plane {
			other = e.Faces[1]
		}
		if other == wall {
			continue
		}
		if third != -1 && third != other {
			return math.Inf(1)
		}
		third = other
	}
	if third < 0 {
		return math.Inf(1)
	}
	var seam []*facetedtopology.Edge
	w := 0.0
	for i, e := range edges {
		if i%256 == 0 && ctx.Err() != nil {
			return math.Inf(1)
		}
		if (e.Faces[0] != wall || e.Faces[1] != third) && (e.Faces[1] != wall || e.Faces[0] != third) {
			continue
		}
		seam = append(seam, e)
		for _, vi := range e.Vertices {
			w = max(w, beta[vi])
		}
	}
	w = proofbound.AbsSumUpper(w, proofbound.ProductUpper(w, 1e-9))
	if len(seam) == 0 || math.IsInf(w, 0) || math.IsNaN(w) {
		return math.Inf(1)
	}
	ratio, touches, side, steps := 0.0, false, 0, 0
	for _, e := range seam {
		for k, vi := range e.Vertices {
			steps++
			if steps%256 == 0 && ctx.Err() != nil {
				return math.Inf(1)
			}
			if vi != vertex {
				h := math.Nextafter(math.Abs(verts[vi].Z-z), 0)
				if !(h > w) {
					return math.Inf(1)
				}
				thisSide := 1
				if verts[vi].Z < z {
					thisSide = -1
				}
				if side != 0 && side != thisSide {
					return math.Inf(1)
				}
				side = thisSide
				continue
			}
			for _, j := range []int{k - 1, k + 1} {
				if j < 0 || j >= len(e.Vertices) {
					continue
				}
				touches = true
				p := verts[e.Vertices[j]]
				d := p.Sub(verts[vertex])
				mx := math.Nextafter(max(math.Abs(d.X), math.Abs(d.Y), math.Abs(d.Z)), math.Inf(1))
				length := proofbound.ProductUpper(math.Nextafter(math.Sqrt(3), math.Inf(1)), mx)
				h := math.Nextafter(math.Abs(p.Z-z), 0)
				if !(h > 0) {
					return math.Inf(1)
				}
				ratio = max(ratio, proofbound.DivUpper(length, h))
			}
		}
	}
	if !touches || math.IsInf(ratio, 0) {
		return math.Inf(1)
	}
	return proofbound.ProductUpper(w, proofbound.AbsSumUpper(1, ratio))
}
