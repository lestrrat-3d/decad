package stitchtess

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/loftrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stitchrecord"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// UnstitchPlanar triangulates one straight-edged planar unstitched face.
func UnstitchPlanar(ctx context.Context, body *topo.Body, verify bool, areaProof bool) (*topo.Mesh, error) {
	faces := topobuild.Faces(body)
	if body.Kind != topo.BodySheet || len(faces) != 1 || !stitchrecord.FaceIsTetrahedronEligible(faces[0]) || faces[0].HeldNormalBound != 0 {
		return nil, fmt.Errorf("%w: an unstitched face needs a planar straight-edged mesh", decaderr.ErrUnsupported)
	}
	vertices := topobuild.Vertices(body)
	mesh := &topo.Mesh{Vertices: make([]r3.Vec, len(vertices))}
	indices := make(map[*topo.Vertex]int, len(vertices))
	store := make([]float64, len(vertices))
	budget := proofbound.NewWorkBudget(ctx)
	for i, v := range vertices {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		mesh.Vertices[i], indices[v], store[i] = v.Position, i, v.Bound.Mag()
	}
	coord, err := tessellation.StoreMax(store)
	if err != nil {
		return nil, err
	}
	mesh.CoordBound = coord
	mesh.Triangles, mesh.Source, err = stitchrecord.TriangulateFaces(ctx, faces, indices)
	if err != nil {
		return nil, err
	}
	if faces[0].ChordAllow > 0 && topo.MoreThanATriangle(faces[0]) {
		if err := keepLoftTriangles(body, mesh); err != nil {
			return nil, err
		}
	}
	if err := tessellation.RequireCapBlendFacetAreas(mesh.Vertices, mesh.Triangles, "unstitch sheet"); err != nil {
		return nil, err
	}
	if err := topobuild.RequireSheetMesh(ctx, body, mesh); err != nil {
		return nil, err
	}
	if verify {
		if err := loftmesh.LoftCrossingAudit(budget, mesh.Vertices, mesh.Triangles); err != nil {
			return nil, topobuild.LiftAuditError(err)
		}
	}
	axial := map[*topo.Face]float64{faces[0]: faces[0].AxialDelta}
	bounds, err := tessellation.FaceBounds(mesh.Triangles, mesh.Source, nil, axial, store, 0)
	if err != nil {
		return nil, err
	}
	for f, bound := range bounds {
		// A face that chords a curve may lie that much farther from its triangles.
		bound = topo.ChordedFaceBound(bound, f.ChordAllow)
		topobuild.SetFaceBound(mesh, f, bound)
	}
	if areaProof {
		for _, tri := range mesh.Triangles {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			delta := proofbound.AbsSumUpper(math.Max(store[tri[0]], math.Max(store[tri[1]], store[tri[2]])), faces[0].AxialDelta)
			if delta > 0 {
				mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack,
					proofbound.PerturbedTriangleAreaAllow(mesh.Vertices[tri[0]], mesh.Vertices[tri[1]], mesh.Vertices[tri[2]], delta))
			}
		}
		if proofbound.IsNonFinite(mesh.AreaSlack) {
			return nil, fmt.Errorf("%w: an unstitched face has no finite area bound", decaderr.ErrUnsupported)
		}
	}
	return mesh, nil
}

// keepLoftTriangles replaces a chorded Loft face's triangles with the source Loft's own, moved by the piece's
// placement: the face's allowance is proven for those (agent-docs/surface-design.md §6.2).
func keepLoftTriangles(body *topo.Body, mesh *topo.Mesh) error {
	up, isPiece := body.Payload.(stitchrecord.UnstitchPayload)
	var lp loftrecord.Payload
	ok := isPiece
	if ok {
		lp, ok = up.Face.Body.Payload.(loftrecord.Payload)
	}
	face := topobuild.Faces(body)[0]
	missing := fmt.Errorf("%w: an unstitched face has lost its source triangles", decaderr.ErrUnsupported)
	if !ok {
		return missing
	}
	at := make(map[r3.Vec]int, len(mesh.Vertices))
	for i, p := range mesh.Vertices {
		at[p] = i
	}
	from := map[r3.Vec]int{}
	corners := 0
	for _, loop := range up.Face.Loops {
		for _, ce := range loop.CoEdges {
			p := topobuild.CoEdgeStart(ce).Position
			if i, found := at[up.Xform.Apply(p)]; found {
				from[p] = i
				corners++
			}
		}
	}
	var tris [][3]int
	for _, tri := range lp.Tris[lp.Walls:] {
		a, okA := from[lp.Verts[tri[0]]]
		b, okB := from[lp.Verts[tri[1]]]
		c, okC := from[lp.Verts[tri[2]]]
		if okA && okB && okC {
			tris = append(tris, [3]int{a, b, c})
		}
	}
	// n corners and h holes take n + 2h - 2 triangles.
	if corners != len(mesh.Vertices) || len(tris) != corners+2*(len(face.Loops)-1)-2 {
		return missing
	}
	areaVector := func(set [][3]int) r3.Vec {
		var sum r3.Vec
		for _, t := range set {
			sum = sum.Add(mesh.Vertices[t[1]].Sub(mesh.Vertices[t[0]]).Cross(mesh.Vertices[t[2]].Sub(mesh.Vertices[t[0]])))
		}
		return sum
	}
	if areaVector(tris).Dot(areaVector(mesh.Triangles)) < 0 {
		for i, t := range tris {
			tris[i] = [3]int{t[0], t[2], t[1]}
		}
	}
	mesh.Triangles = tris
	mesh.Source = slices.Repeat([]*topo.Face{face}, len(tris))
	return nil
}
