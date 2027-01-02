package draftrecord

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/triangulation"
	"github.com/lestrrat-3d/r3"
)

// This file meshes a draft body with parabolic corner edges
// (agent-docs/modify-design.md Part D §15): level rings at equal steps of the
// offset amount, each wall a strip between consecutive rings. Every vertex has
// a denoted station exactly on the surface, and β, its distance from that
// station, is measured over rational intervals. A facet of denoted stations of a cone whose vertices span an angle φ and radii Δr
// apart stands within r·φ²/8 + Δr·φ/4 of it, and a chord of a parabola over a
// parameter step h within |C|·h²/4 of it, C its square coefficient. A vertex's
// bound is its β plus the largest chord term of a face whose facets touch it,
// rounded outward, and a face's bound is the largest of its corners' bounds
// (agent-docs/faceted-vertex-bounds-design.md §2). The mesh states no
// occupied-volume proof, so mesh Booleans refuse it.

const conicMeshLimit = 1 << 20 // cells of one wall strip set

// TessellateConic meshes body, whose payload is cp, to within chord.
func TessellateConic(ctx context.Context, body *topo.Body, cp ConicPayload, chord float64) (*topo.Mesh, error) {
	family, d, tan, err := cp.analysis(ctx)
	if err != nil {
		return nil, err
	}
	dp := cp.draft
	rise, err := quo(ivQ(1, 1), tan)
	if err != nil {
		return nil, err
	}
	nearZ, _, farZ, _ := dp.Levels()
	dir := math.Copysign(1, farZ-nearZ)
	budget := proofbound.NewWorkBudget(ctx)

	// Refine until every wall's departure is within chord.
	levels, counts := 4, make([][]int, len(family.Loops))
	for li := range family.Loops {
		counts[li] = make([]int, len(family.Loops[li].Walks))
		for i := range counts[li] {
			counts[li][i] = 1
			if family.Loops[li].Walks[i].IsCircular() {
				counts[li][i] = 8
			}
		}
	}
	var bounds [][]float64 // per loop, per walk
	// The rest of chord is left for the stations' own displacement.
	target := chord * (63.0 / 64)
	for {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		over := false
		bounds = make([][]float64, len(family.Loops))
		cells := 0
		for li := range family.Loops {
			cl := &family.Loops[li]
			bounds[li] = make([]float64, len(cl.Walks))
			for i := range cl.Walks {
				w := &cl.Walks[i]
				steps, err := cl.Steps(w, d, rise, levels)
				if err != nil {
					return nil, conicError(err)
				}
				b := steps.Departure(counts[li][i])
				bounds[li][i] = b
				cells += levels * counts[li][i]
				if b <= target {
					continue
				}
				over = true
				if w.IsCircular() {
					counts[li][i] *= 2
				}
			}
		}
		if !over {
			break
		}
		levels *= 2
		if cells*4 > conicMeshLimit {
			return nil, fmt.Errorf(`%w: the requested tolerance needs more facets than this mesher writes for a drafted body with a parabolic edge`, decaderr.ErrUnsupported)
		}
	}

	mesh := new(topo.Mesh)
	byRole := map[string]*topo.Face{}
	for _, f := range topobuild.Faces(body) {
		for _, o := range f.Origins {
			byRole[o.Role] = f
		}
	}
	face := func(role string) (*topo.Face, error) {
		f, ok := byRole[role]
		if !ok {
			return nil, fmt.Errorf(`%w: the body carries no face for role %q`, decaderr.ErrDegenerate, role)
		}
		return f, nil
	}
	pl := prismrecord.Payload{Frame: dp.Frame, Xform: dp.Xform}
	var vertexBound []float64
	addVertex := func(p sectionrecord.Point2, z, moved float64) int {
		v := pl.Point(p.U, p.V, z)
		mesh.Vertices = append(mesh.Vertices, v)
		vertexBound = append(vertexBound, proofbound.AbsSumUpper(moved, pl.PointRound(p.U, p.V, z, v), dp.AxialDelta()))
		return len(mesh.Vertices) - 1
	}

	// rings[j][li] is loop li's vertex ring at level j, walk by walk; the cap
	// points are the first and last level's.
	rings := make([][][]int, levels+1)
	var capPts [2][]sectionrecord.Point2
	var capIdx [2][]int
	var capLoops [2][][]int
	for j := range rings {
		amount := part(d, j, levels)
		// The level's height is linear in the amount.
		denoted := add(ivF(nearZ), mul(sub(ivF(farZ), ivF(nearZ)), ivQ(int64(j), int64(levels))))
		z := floatOf(denoted)
		zMoved := errorOf(denoted)
		rings[j] = make([][]int, len(family.Loops))
		for li := range family.Loops {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			pts, moved, err := family.Loops[li].Ring(amount, counts[li])
			if err != nil {
				return nil, conicError(err)
			}
			var loopIdx []int
			for k, p := range pts {
				rings[j][li] = append(rings[j][li], addVertex(p, z, proofbound.AbsSumUpper(moved[k], zMoved)))
			}
			end := 0
			if j == levels {
				end = 1
			}
			if j == 0 || j == levels {
				for k, p := range pts {
					loopIdx = append(loopIdx, len(capPts[end]))
					capPts[end] = append(capPts[end], p)
					capIdx[end] = append(capIdx[end], rings[j][li][k])
				}
				capLoops[end] = append(capLoops[end], loopIdx)
			}
		}
	}

	chordOf := map[*topo.Face]float64{}
	// Walls, the lower level first.
	for j := range levels {
		lower, upper := rings[j], rings[j+1]
		if dir < 0 {
			lower, upper = upper, lower
		}
		for li := range family.Loops {
			base := 0
			n := len(lower[li])
			for i := range family.Loops[li].Walks {
				f, err := face(fmt.Sprintf("side(%d,%d)", li, family.Loops[li].Walks[i].Segs[0]))
				if err != nil {
					return nil, err
				}
				for k := range counts[li][i] {
					a, b := base+k, (base+k+1)%n
					topobuild.AddTriangle(mesh, [3]int{lower[li][a], lower[li][b], upper[li][b]}, f)
					topobuild.AddTriangle(mesh, [3]int{lower[li][a], upper[li][b], upper[li][a]}, f)
					if err := budget.Step(); err != nil {
						return nil, err
					}
				}
				base += counts[li][i]
				chordOf[f] = bounds[li][i]
			}
		}
	}

	// Caps.
	for end := range 2 {
		start := (end == 0) == dp.NearStart
		role := provenance.RoleCapEnd
		if start {
			role = provenance.RoleCapStart
		}
		f, err := face(role)
		if err != nil {
			return nil, err
		}
		tris, err := triangulation.Triangulate(ctx, capPts[end], capLoops[end])
		if err != nil {
			return nil, err
		}
		for _, tri := range tris {
			v := [3]int{capIdx[end][tri[0]], capIdx[end][tri[1]], capIdx[end][tri[2]]}
			if start {
				v[1], v[2] = v[2], v[1]
			}
			topobuild.AddTriangle(mesh, v, f)
		}
		sag := 0.0
		for li := range family.Loops {
			for i := range family.Loops[li].Walks {
				sag = math.Max(sag, bounds[li][i])
			}
		}
		chordOf[f] = sag
	}
	if pl.Reflected() {
		for i := range mesh.Triangles {
			mesh.Triangles[i][1], mesh.Triangles[i][2] = mesh.Triangles[i][2], mesh.Triangles[i][1]
		}
	}
	if err := tessellation.RequireClosedMesh(mesh.Triangles); err != nil {
		return nil, fmt.Errorf(`%w: this drafted body's cells do not close into a watertight boundary`, decaderr.ErrUnsupported)
	}
	if err := tessellation.RequireVertexLinks(ctx, len(mesh.Vertices), mesh.Triangles); err != nil {
		return nil, err
	}
	// A vertex's bound is its β plus the largest chord term of a face whose
	// facets touch it, so that every facet's true piece lies within the largest
	// of its three corners' bounds.
	chordAt := make([]float64, len(mesh.Vertices))
	for t, tri := range mesh.Triangles {
		for _, v := range tri {
			chordAt[v] = math.Max(chordAt[v], chordOf[mesh.Source[t]])
		}
	}
	for v, moved := range vertexBound {
		vertexBound[v] = proofbound.AbsSumUpper(chordAt[v], moved)
		if !(vertexBound[v] <= chord) {
			return nil, fmt.Errorf(`%w: the requested tolerance is finer than this mesher places a drafted body with a parabolic edge`, decaderr.ErrUnsupported)
		}
	}
	topobuild.SetVertexBounds(mesh, vertexBound)

	// The area slack is each face's facet area against its proven area.
	facets := map[*topo.Face]float64{}
	for t, tri := range mesh.Triangles {
		a, b, c := mesh.Vertices[tri[0]], mesh.Vertices[tri[1]], mesh.Vertices[tri[2]]
		facets[mesh.Source[t]] += triangleArea(a, b, c)
	}
	for _, f := range topobuild.Faces(body) {
		mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack,
			math.Abs(facets[f]-f.Area), f.AreaBound, proofbound.ProductUpper(1e-12, f.Area))
	}
	return mesh, nil
}

func triangleArea(a, b, c r3.Vec) float64 {
	return b.Sub(a).Cross(c.Sub(a)).Len() / 2
}

// part is j/n of the amount d.
func part(d iv, j, n int) iv { return mul(d, ivQ(int64(j), int64(n))) }
