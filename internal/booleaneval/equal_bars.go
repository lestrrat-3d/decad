package booleaneval

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/boolshift"
	"github.com/lestrrat-3d/decad/internal/displacedface"
	"github.com/lestrrat-3d/decad/internal/equalbars"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// equalBarsChord is the share of the ordinary chord the mesh is built at. Its strips are not cut, so it holds about as many
// facets as the ordinary mesh, with tighter bounds.
const equalBarsChord = 0.25

// equalBars evaluates the union or the common part of two crossing round bars of one radius from a mesh of its own
// (agent-docs/equal-bars-design.md). It reports false for every other pair, which takes the ordinary steps.
func equalBars(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, meshes OperandMesher, chordScale float64) (Evaluation, bool, error) {
	if op == meshbool.OpCut || !leavesGates(ctx, nil, nil) || boolshift.EarlierMoveOf(ctx).Distance > 0 || a.Unproven() || b.Unproven() {
		return Evaluation{}, false, nil
	}
	if _, circular := meshes.(*circleWallMesher); circular || movesOperand(meshes) {
		return Evaluation{}, false, nil
	}
	p, ok := a.Payload.(prismrecord.Payload)
	q, ok2 := b.Payload.(prismrecord.Payload)
	if !ok || !ok2 {
		return Evaluation{}, false, nil
	}
	tol, dPair, err := booloperand.PairChord(ctx, a, b)
	if err != nil {
		return Evaluation{}, false, err
	}
	diameter := chordDiameter(ctx, op, a, b, dPair)
	chord := min(operandChord(ctx, a, tol*chordScale, diameter, chordScale), operandChord(ctx, b, tol*chordScale, diameter, chordScale))
	mesh, ok := equalbars.New(p, q, op == meshbool.OpIntersect, chord*equalBarsChord)
	if !ok {
		return Evaluation{}, false, ctx.Err()
	}
	payload := facetedrecord.Payload{Verts: mesh.Verts, VertexBound: mesh.Bound, Tris: mesh.Tris, Src: make([]int, len(mesh.Tris)),
		MeshBound: facetproof.FacetBoundMax(mesh.Tris, mesh.Bound), DPair: dPair, Xform: r3.Identity(), BooleanSimilaritySource: true,
		AreaSlack: mesh.Area, HeldChecks: []*topo.HeldCheck{equalBarsCheck(mesh)}}
	group := map[equalbars.Face]int{}
	targets := 0
	twins := &operandTwins{}
	for i, owner := range [2]*topo.Body{a, b} {
		twin, err := twins.of(ctx, i, owner)
		if err != nil {
			return Evaluation{}, false, err
		}
		placed, err := placedOperandDepartures(owner, twin, &topo.Mesh{Vertices: mesh.Verts, Triangles: mesh.Tris, VertexBound: mesh.Bound, Bound: payload.MeshBound})
		if err != nil {
			return Evaluation{}, false, err
		}
		walls, err := displacedface.Walls(proofbound.NewWorkBudget(ctx), owner)
		if err != nil {
			return Evaluation{}, false, err
		}
		for k, f := range topobuild.Faces(owner) {
			group[equalbars.Face{Bar: i, Part: partOf([2]prismrecord.Payload{p, q}[i], f)}] = len(payload.Groups)
			payload.Groups = append(payload.Groups, sourceGroup(owner, i, k, f, false, placed, walls, planeRimCarried(owner)))
		}
		if i == 0 {
			targets = len(payload.Groups)
		}
	}
	for t, face := range mesh.Src {
		if payload.Src[t], ok = group[face]; !ok {
			return Evaluation{}, false, nil
		}
	}
	// The volume the corners' rounding sweeps.
	area, err := proofbound.PerturbedAreaUpperContext(ctx, mesh.Verts, mesh.Tris, mesh.Round)
	if err != nil {
		return Evaluation{}, false, err
	}
	payload.VolSymDiff = proofbound.AbsSumUpper(mesh.Volume, proofbound.SweptVolumeAllow(mesh.Round, area))
	audit, err := facetproof.AuditFacetedMesh(ctx, payload.Verts, payload.Tris)
	if err != nil {
		return Evaluation{}, false, err
	}
	volume, bound, exact, err := VolumeReading(ctx, audit, payload.VolSymDiff)
	return Evaluation{Payload: payload, Volume: volume, VolumeBound: bound, VolumeRat: exact, Audit: audit, OperandAGroups: targets}, err == nil, err
}

// partOf is the face f of the round bar p.
func partOf(p prismrecord.Payload, f *topo.Face) equalbars.Part {
	plane, ok := f.Surface.(surfacegeom.Plane)
	if !ok {
		return equalbars.Wall
	}
	mid := p.Xform.Apply(p.Frame.Origin().Add(p.Frame.N().Scale(p.Z0 + (p.Z1-p.Z0)/2)))
	if plane.Frame.Origin().Sub(mid).Dot(p.Xform.ApplyDir(p.Frame.N())) < 0 {
		return equalbars.Low
	}
	return equalbars.High
}

// equalBarsCheck compares every facet with every other. The operation leaves it to Verify.
func equalBarsCheck(m equalbars.Mesh) *topo.HeldCheck {
	return topo.NewHeldCheck(func(ctx context.Context) error {
		h := meshbool.HeldRounding{Verts: m.Verts, Tris: m.Tris, Exact: make([]proof.Xpt, len(m.Verts)),
			Moved: make([]bool, len(m.Verts)), Movable: make([]bool, len(m.Verts))}
		for i, v := range m.Verts {
			h.Exact[i], h.Moved[i] = proof.XptOf(v), true
		}
		return meshbool.CheckHeldRounding(ctx, h, m.Bound, meshbool.DroppedFacets{})
	})
}
