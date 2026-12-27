package facetedrecord

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"

	"github.com/lestrrat-3d/decad/internal/facetedtopology"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// buildTopologyWithBudget chains the face-boundary mesh edges into topological
// Edges (split where the adjacent face pair or the exact hinge convexity
// changes) and builds each face's loops by walking the facet fans. Each
// Vertex reports its own held bound VertexBound[v], and each Edge the largest
// of its chain's vertices' bounds (agent-docs/faceted-vertex-bounds-design.md
// §4.2). Every vertex, edge and loop node comes from alloc.
func buildTopologyWithBudget(
	ctx context.Context,
	budget *proofbound.WorkBudget,
	alloc topo.Alloc,
	verts []r3.Vec,
	tris [][3]int,
	facetFace []*topo.Face,
	facePlanar map[*topo.Face]bool,
	vertexBound []float64,
	axialSectionJoin bool,
	auditedTwins [][]int,
	trims openFaces,
) error {
	if budget != nil && budget.Replay {
		return buildTopologyReplay(ctx, budget, alloc, verts, tris, facetFace, vertexBound, axialSectionJoin, trims)
	}
	faceID := make(map[*topo.Face]int, len(facePlanar))
	faces := make([]*topo.Face, 0, len(facePlanar))
	facetID := make([]int, len(facetFace))
	planarID := make(map[int]bool, len(facePlanar))
	for i, f := range facetFace {
		id, ok := faceID[f]
		if !ok {
			id = len(faces)
			faceID[f] = id
			faces = append(faces, f)
			planarID[id] = facePlanar[f]
		}
		facetID[i] = id
	}
	var plan facetedtopology.Result
	var err error
	if budget == nil {
		plan, err = facetedtopology.BuildWithAuditedTwins(ctx, verts, tris, facetID, planarID, vertexBound, auditedTwins)
	} else {
		plan, err = facetedtopology.BuildWithBudget(ctx, budget, verts, tris, facetID, planarID, vertexBound)
	}
	if err != nil {
		return err
	}
	vertexObj := make([]*topo.Vertex, len(verts))
	vertexOf := func(vi int) *topo.Vertex {
		if v := vertexObj[vi]; v != nil {
			return v
		}
		v := topobuild.NewVertex(alloc, topo.Vertex{Position: verts[vi], Bound: units.Millimeters(vertexBound[vi])})
		vertexObj[vi] = v
		return v
	}
	edgeObj := make(map[*facetedtopology.Edge]*topo.Edge, len(plan.Edges))
	// Chains with the same bound share one boxed FacetedCurve.
	var shared surfacegeom.Curve
	var sharedBits uint64
	for _, chain := range plan.Edges {
		if bits := math.Float64bits(chain.Bound); shared == nil || bits != sharedBits {
			shared, sharedBits = surfacegeom.FacetedCurve{Bound: units.Millimeters(chain.Bound)}, bits
		}
		curve, retained := shared, false
		if analytic, ok := retainedRimCurve(chain, faces, verts, vertexBound); ok {
			curve, retained = analytic, true
		} else if budget == nil {
			analytic, ok := twoPointRim(ctx, chain, plan, faces, verts, tris, facetID, vertexBound)
			if err := ctx.Err(); err != nil {
				return err
			}
			if ok {
				curve, retained = analytic, true
			}
		}
		node := topo.Edge{
			Convex:          chain.Convex,
			Length:          chain.Length,
			LengthBound:     chain.LengthBound,
			LengthUnbounded: chain.LengthUnbounded,
			Curve:           curve,
			RetainedCurve:   retained,
			ChainBound:      chain.Bound,
			Start:           vertexOf(chain.Vertices[0]),
			End:             vertexOf(chain.Vertices[len(chain.Vertices)-1]),
			Faces:           []*topo.Face{faces[chain.Faces[0]], faces[chain.Faces[1]]},
		}
		if err := trims.apply(&node); err != nil {
			return err
		}
		e := topobuild.NewEdge(alloc, node)
		if axialSectionJoin {
			e.SelectorDirection, e.SelectorDirectionProven =
				facetedtopology.AxialChainDirection(verts, chain.Vertices)
		}
		edgeObj[chain] = e
	}
	loopSets := plan.FaceLoops
	if budget != nil && budget.Replay {
		for fi, loops := range plan.ReplayFaceLoops {
			if len(loops) == 0 {
				continue
			}
			if fi >= len(faces) {
				return fmt.Errorf("%w: replay loop face absent", decaderr.ErrBooleanFailed)
			}
			f := faces[fi]
			for _, planned := range loops {
				loop := topobuild.NewLoop(alloc, topo.Loop{Outer: planned.Outer})
				for _, ce := range planned.Coedges {
					loop.CoEdges = append(loop.CoEdges, topo.CoEdge{Edge: edgeObj[ce.Edge], Forward: ce.Forward})
				}
				f.Loops = append(f.Loops, loop)
			}
		}
		return nil
	}
	for fi, loops := range loopSets {
		f := faces[fi]
		for _, planned := range loops {
			loop := topobuild.NewLoop(alloc, topo.Loop{Outer: planned.Outer})
			if budget == nil && len(planned.Coedges) > 0 {
				loop.CoEdges = make([]topo.CoEdge, 0, len(planned.Coedges))
			}
			for _, ce := range planned.Coedges {
				loop.CoEdges = append(loop.CoEdges, topo.CoEdge{Edge: edgeObj[ce.Edge], Forward: ce.Forward})
			}
			f.Loops = append(f.Loops, loop)
		}
	}
	return nil
}

// retainedRimCurve reads the analytic curve of a rim chain whose two faces
// both carry retained tags (RetainedEdgeCurve).
func retainedRimCurve(chain *facetedtopology.Edge, faces []*topo.Face, verts []r3.Vec,
	vertexBound []float64) (surfacegeom.Curve, bool) {
	a, b := faces[chain.Faces[0]], faces[chain.Faces[1]]
	if !a.RetainedTag || !b.RetainedTag {
		return nil, false
	}
	held := make([]r3.Vec, len(chain.Vertices))
	bounds := make([]float64, len(chain.Vertices))
	for i, vi := range chain.Vertices {
		held[i], bounds[i] = verts[vi], vertexBound[vi]
	}
	closed := chain.Vertices[0] == chain.Vertices[len(chain.Vertices)-1]
	return RetainedEdgeCurve(a, b, held, bounds, closed)
}

// openFaces reads Payload.OpenTrims for the topology builders.
type openFaces struct {
	records []OpenTrim
	// group is a face's source group, set where records has any.
	group func(*topo.Face) (int, error)
}

// apply gives an edge of an open pair what its published bounds add. The edge keeps its length, its curve and the
// bounds its chain proves, which the rest of the kernel reads.
func (o openFaces) apply(e *topo.Edge) error {
	if len(o.records) == 0 {
		return nil
	}
	a, err := o.group(e.Faces[0])
	if err != nil {
		return err
	}
	b, err := o.group(e.Faces[1])
	if err != nil {
		return err
	}
	want := OpenTrim{Faces: [2]int{min(a, b), max(a, b)}}
	i, ok := slices.BinarySearchFunc(o.records, want, compareOpenTrims)
	if !ok || e.LengthUnbounded {
		return nil
	}
	e.OpenLength, e.OpenCurve = o.records[i].Length, o.records[i].Curve
	return nil
}
