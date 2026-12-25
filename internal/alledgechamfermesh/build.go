// Package alledgechamfermesh builds the all-edge Chamfer mesh over topology nodes.
package alledgechamfermesh

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stationbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/triangulation"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Build tiles every planar face from its own exact corner vertices and chords
// each unchanged circular bore once for its two rims and its wall. The only
// denoted-to-held volume difference is the bores' chord slivers plus the
// certified station-position displacement. A record without a bore has
// neither, and its mesh is the polyhedron of its exact corners. ctx and body
// must be non-nil.
func Build(ctx context.Context, body *topo.Body, p breprecord.AllEdgeChamferPayload,
	chord float64, verifyBoundary, verifyAll bool) (*topo.Mesh, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	geometry, _, err := p.PlacedGeometry()
	if err != nil {
		return nil, err
	}
	p = geometry
	faces := topobuild.Faces(body)
	planes := 18
	if len(faces) != planes+len(p.Bores) {
		return nil, fmt.Errorf(`%w: the all-edge chamfer has no 18 planes and its bores`, decaderr.ErrUnsupported)
	}
	mesh := new(topo.Mesh)
	index := map[r3.Vec]int{}
	var store []float64
	add := func(v r3.Vec, bound float64) int {
		if i, ok := index[v]; ok {
			store[i] = math.Max(store[i], bound)
			return i
		}
		index[v] = len(mesh.Vertices)
		mesh.Vertices = append(mesh.Vertices, v)
		store = append(store, bound)
		return len(mesh.Vertices) - 1
	}
	// Each bore is chorded once; its stations serve both rims and the wall.
	ends := p.Box[p.BoreAxis]
	heightMeasure := proofbound.BoundedSub(proofbound.ExactScalar(ends[1]), proofbound.ExactScalar(ends[0]))
	height := proofbound.AbsSumUpper(heightMeasure.Value, heightMeasure.Bound)
	circles := make([][2][]int, len(p.Bores))
	trim := map[*topo.Face]float64{}
	var slack, slivers []float64
	for i, bore := range p.Bores {
		wall := faces[planes+i]
		loop := sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{sectionrecord.CircleSeg{
			Center: sectionrecord.Point2{U: bore.Center[0], V: bore.Center[1]},
			Radius: units.Millimeters(bore.Radius), CCW: true, TStart: 0, TEnd: 1,
		}}}
		samples, err := tessellation.ChordLoop(ctx, loop, chord, height, freeform.NewFreeformWork(), nil, 0,
			func(_ survey2d.SideWalk) (*topo.Face, error) { return wall, nil }, stationbound.ChordStationBound)
		if err != nil {
			return nil, err
		}
		if len(samples.Samples) < 3 {
			return nil, fmt.Errorf(`%w: the bore has too few stations`, decaderr.ErrUnsupported)
		}
		for side := range 2 {
			circles[i][side] = make([]int, len(samples.Samples))
			for k, sample := range samples.Samples {
				if err := ctx.Err(); err != nil {
					return nil, err
				}
				circles[i][side][k] = add(p.BorePoint(ends[side], sample.U, sample.V),
					proofbound.WalkEndBoundAllow(samples.BoundOf[k]))
			}
		}
		trim[wall] = samples.MaxSag
		for side := range 2 {
			pierced := faces[2*p.BoreAxis+side]
			trim[pierced] = math.Max(trim[pierced], samples.MaxSag)
		}
		slack = append(slack, samples.WallSlack, proofbound.ProductUpper(2, samples.CapSlack))
		slivers = append(slivers, proofbound.ProductUpper(height, samples.SegmentArea))
	}
	var pierced [2][][]int // each pierced face's outline and rims, as mesh vertices
	for fi, face := range faces[:planes] {
		plane, ok := face.Surface.(surfacegeom.Plane)
		if !ok || len(face.Loops) == 0 {
			return nil, fmt.Errorf(`%w: all-edge chamfer face %d is not planar`, decaderr.ErrUnsupported, fi)
		}
		var points []sectionrecord.Point2
		var meshIndices []int
		outer := make([]int, 0, len(face.Loops[0].CoEdges))
		for _, ce := range face.Loops[0].CoEdges {
			v := topobuild.CoEdgeStart(ce).Position
			local := plane.Frame.ToLocal(v)
			points = append(points, sectionrecord.Point2{U: local.X, V: local.Y})
			meshIndices = append(meshIndices, add(v, 0))
			outer = append(outer, len(points)-1)
		}
		loops := [][]int{outer}
		if fi/2 == p.BoreAxis && fi < 6 {
			pierced[fi%2] = append(pierced[fi%2], slices.Clone(meshIndices))
			for i := range circles {
				pierced[fi%2] = append(pierced[fi%2], circles[i][fi%2])
			}
		}
		for i := range circles {
			if fi/2 != p.BoreAxis || fi >= 6 {
				break
			}
			hole := make([]int, 0, len(circles[i][fi%2]))
			for _, meshIndex := range circles[i][fi%2] {
				local := plane.Frame.ToLocal(mesh.Vertices[meshIndex])
				points = append(points, sectionrecord.Point2{U: local.X, V: local.Y})
				meshIndices = append(meshIndices, meshIndex)
				hole = append(hole, len(points)-1)
			}
			if triangulation.SignedLoopArea(points, hole) > 0 {
				slices.Reverse(hole)
			}
			loops = append(loops, hole)
		}
		tris, err := triangulation.Triangulate(ctx, points, loops)
		if err != nil {
			return nil, err
		}
		for _, tri := range tris {
			topobuild.AddTriangle(mesh, [3]int{meshIndices[tri[0]], meshIndices[tri[1]], meshIndices[tri[2]]}, face)
		}
	}
	// The stations run counter-clockwise about the bore axis, so a wall
	// triangle that steps along the axis before the next station faces the axis.
	for b, circle := range circles {
		wall := faces[planes+b]
		for i := range circle[0] {
			j := (i + 1) % len(circle[0])
			lo0, lo1 := circle[0][i], circle[0][j]
			hi0, hi1 := circle[1][i], circle[1][j]
			topobuild.AddTriangle(mesh, [3]int{lo0, hi0, lo1}, wall)
			topobuild.AddTriangle(mesh, [3]int{lo1, hi0, hi1}, wall)
		}
	}
	if err := topobuild.RequireClosedMesh(mesh); err != nil {
		return nil, err
	}
	if err := tessellation.RequireVertexLinks(ctx, len(mesh.Vertices), mesh.Triangles); err != nil {
		return nil, err
	}
	anchor := r3.NewVec(p.Box[0][0], p.Box[1][0], p.Box[2][0])
	if tessellation.OrientationSign(mesh.Vertices, mesh.Triangles, anchor) <= 0 {
		return nil, fmt.Errorf(`%w: the all-edge chamfer mesh has no positive enclosed volume`, decaderr.ErrUnsupported)
	}
	if verifyBoundary {
		proven := p.Bored()
		for side := 0; side < 2 && proven; side++ {
			if proven, err = piercedFaceEmbedded(ctx, mesh, p, side, faces[2*p.BoreAxis+side], pierced[side]); err != nil {
				return nil, err
			}
		}
		// The exact 3D audit decides whatever the section proof does not, and words any refusal.
		if !proven {
			if err := loftmesh.LoftCrossingAudit(proofbound.NewWorkBudget(ctx), mesh.Vertices, mesh.Triangles); err != nil {
				return nil, err
			}
		}
	}
	bounds, err := tessellation.FaceBounds(mesh.Triangles, mesh.Source, trim, nil, store, 0)
	if err != nil {
		return nil, err
	}
	for face, bound := range bounds {
		topobuild.SetFaceBound(mesh, face, bound)
	}
	mesh.VertexBound = append([]float64(nil), store...)
	for i, tri := range mesh.Triangles {
		topobuild.SetFaceBound(mesh, mesh.Source[i], max(store[tri[0]], store[tri[1]], store[tri[2]]))
	}
	mesh.AreaSlack = proofbound.AbsSumUpper(append(slack,
		tessellation.StoreAreaAllow(mesh.Vertices, mesh.Triangles, store))...)
	if verifyAll {
		storeMax, err := tessellation.StoreMax(store)
		if err != nil {
			return nil, err
		}
		terms := append(slivers, proofbound.SweptVolumeAllow(storeMax,
			proofbound.PerturbedAreaUpper(mesh.Vertices, mesh.Triangles, storeMax)))
		total, err := tessellation.SymDiff(terms)
		if err != nil {
			return nil, err
		}
		mesh.VolSymDiff = total
		mesh.SymDiffOK = true
	}
	return mesh, nil
}
