package booleaneval

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/tiltedcut"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// TiltedCut cuts prism a by the one tilted face of the convex tool b that crosses it, without comparing the operands'
// facets (agent-docs/prism-boolean-design.md Part T). ok is false for every pair it does not take, and Evaluate then
// answers as it would have. A caller that already holds AdmitTiltedCut's plane for a and b passes it as admitted.
func TiltedCut(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, meshes OperandMesher, scale float64,
	admitted *tiltedcut.Plane) (Evaluation, bool, error) {
	if op != meshbool.OpCut && op != meshbool.OpIntersect {
		return Evaluation{}, false, nil
	}
	if admitted == nil {
		plane, ok := AdmitTiltedCut(a, b)
		if !ok {
			return Evaluation{}, false, nil
		}
		admitted = &plane
	}
	plane := *admitted
	tol, diameter, err := booloperand.PairChord(ctx, a, b)
	if err != nil {
		return Evaluation{}, false, ctx.Err()
	}
	tol *= scale
	chord, err := evaluationOperandChord(ctx, a, tol, chordDiameter(ctx, op, a, b, diameter), scale, spansTarget(a, b), nil)
	if err != nil {
		return Evaluation{}, false, ctx.Err()
	}
	ma, _, err := meshes.TessellateOperand(ctx, a, chord/plane.Stretch(a))
	if err != nil {
		return Evaluation{}, false, ctx.Err()
	}
	symA, err := meshbool.OperandSymDiff(ma.BoundaryOK, ma.SymDiffOK, ma.VolSymDiff)
	if err != nil {
		return Evaluation{}, false, ctx.Err()
	}
	bounds, err := topobuild.VertexBounds(ma)
	if err != nil {
		return Evaluation{}, false, err
	}
	outside := op == meshbool.OpCut
	mesh, ok, err := tiltedcut.Build(ctx, a, ma, bounds, plane, outside)
	if err != nil || !ok {
		return Evaluation{}, false, err
	}
	reading, ok, err := tiltedcut.Read(ctx, a, plane, outside)
	if err != nil || !ok {
		return Evaluation{}, false, err
	}
	groups, src, targets, err := tiltedGroups(ctx, a, b, plane.Face, mesh.Source, outside)
	if err != nil {
		return Evaluation{}, false, err
	}
	audit, err := facetproof.AuditFacetedMesh(ctx, mesh.Verts, mesh.Tris)
	if err != nil {
		return Evaluation{}, false, ctx.Err()
	}
	area, err := proofbound.PerturbedAreaUpperContext(ctx, mesh.Verts, mesh.Tris, mesh.Move)
	if err != nil {
		return Evaluation{}, false, err
	}
	swept := proofbound.SweptVolumeAllow(mesh.Move, area)
	payload := facetedrecord.Payload{
		Verts: mesh.Verts, VertexBound: mesh.Bound, Tris: mesh.Tris, Src: src, Groups: groups,
		MeshBound:  facetproof.FacetBoundMax(mesh.Tris, mesh.Bound),
		VolSymDiff: proofbound.AbsSumUpper(symA, swept),
		AreaSlack:  proofbound.AbsSumUpper(ma.AreaSlack, mesh.AreaSlack),
		DPair:      diameter, Xform: r3.Identity(), BooleanSimilaritySource: true,
	}
	payload.Summed = topo.NewSummedError(proofbound.AbsSumUpper(ma.SummedSymDiff(), swept), payload.VolSymDiff)
	// The plane is exact, so the piece occupies other points than the true one only where the target's mesh differs from the target.
	budget := proofbound.NewWorkBudget(ctx)
	box, err := heldBox(budget, ma)
	if err != nil {
		return Evaluation{}, false, err
	}
	if held := locatedError(a, ma, box); held != nil {
		cells, rest := recorded(held, a, ma, box)
		if err := budget.SpendWork(uint64(len(cells))); err != nil {
			return Evaluation{}, false, err
		}
		payload.Located = topo.NewLocatedError(payload.Verts, payload.Tris, payload.VolSymDiff, cells, proofbound.AbsSumUpper(rest, swept))
		// The piece lies in the target.
		if whole := enclosure(a, held, box); whole != nil && payload.Located != nil {
			payload.Located.Enclosing(whole.With(topo.BoxOf(payload.Verts...)))
		}
	}
	volume, bound, exact, err := VolumeReading(ctx, audit, payload.VolSymDiff)
	if err != nil {
		return Evaluation{}, false, ctx.Err()
	}
	return Evaluation{Payload: payload, Volume: volume, VolumeBound: bound, VolumeRat: exact, Audit: audit, OperandAGroups: targets,
		mass: func(context.Context) (*heldmass.Reading, error) {
			return &heldmass.Reading{Volume: reading.Volume, Centroid: reading.Centroid}, nil
		},
		area: &reading.Area,
	}, true, nil
}

// AdmitTiltedCut is the plane TiltedCut would cut a by, read from the records alone.
func AdmitTiltedCut(a, b *topo.Body) (tiltedcut.Plane, bool) {
	if !tiltedcut.Candidate(a, b) {
		return tiltedcut.Plane{}, false
	}
	plane, ok := tiltedcut.CrossingPlane(a, b)
	if !ok || !plane.Reaches(a) {
		return tiltedcut.Plane{}, false
	}
	return plane, true
}

// tiltedGroups reads the result's face groups: the faces of a that kept a facet, in their order, then the tool's face.
func tiltedGroups(ctx context.Context, a, b *topo.Body, cut *topo.Face, source []*topo.Face, flip bool) ([]facetedrecord.Group, []int, int, error) {
	kept := make(map[*topo.Face]int)
	for _, f := range source {
		if f != nil {
			kept[f] = 0
		}
	}
	all, err := TargetGroups(ctx, a, topobuild.Faces(a))
	if err != nil {
		return nil, nil, 0, err
	}
	groups := make([]facetedrecord.Group, 0, len(kept)+1)
	for i, f := range topobuild.Faces(a) {
		if _, ok := kept[f]; ok {
			kept[f] = len(groups)
			groups = append(groups, all[i])
		}
	}
	targets := len(groups)
	for i, f := range topobuild.Faces(b) {
		if f == cut {
			groups = append(groups, sourceGroup(b, 1, i, f, flip, placedDepartures{}, nil, planeRimCarried(b)))
		}
	}
	src := make([]int, len(source))
	for i, f := range source {
		src[i] = targets
		if f != nil {
			src[i] = kept[f]
		}
	}
	return groups, src, targets, nil
}
