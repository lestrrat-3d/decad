package decad

import (
	"context"
	"errors"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// prismScaleSource turns an authenticated line/circular prism into the
// certified faceted source consumed by ScaleMesh. The prism tessellator gives
// its shared-edge topology, source-face map and occupied-volume proof. A
// curved face becomes Faceted because this path has no scaled normal proof.
// The tessellator charges a section displacement to its boundary, area and
// occupied-volume bounds, and the similarity scales those.
//
// A prism with a section displacement and a valid carrier record takes
// roundScaleSource, as a displaced BRep does: its mesh charges the displacement.
// A displaced end level is charged the same way, and each cap keeps that charge
// times the factor.
func prismScaleSource(ctx context.Context, b *Body, prism prismPayload, factor float64) (facetedPayload, error) {
	fp, err := prismMeshSource(ctx, b, prism, factor)
	if err == nil && (prism.Z0Delta != 0 || prism.Z1Delta != 0) {
		facetedrecord.KeepLevelCharges(fp.Groups)
	}
	return fp, err
}

// prismMeshSource meshes the prism that prismScaleSource scales.
func prismMeshSource(ctx context.Context, b *Body, prism prismPayload, factor float64) (facetedPayload, error) {
	if prism.SectionDelta != 0 && !prism.SurfaceResult && prism.Xform.IsValid() {
		budget := proofbound.NewWorkBudget(ctx)
		if _, recorded, err := prismrecord.CarrierRecordOf(budget, bodyNode(b)); err != nil {
			return facetedPayload{}, err
		} else if recorded {
			return roundScaleSource(ctx, b, budget)
		}
	}
	curved, eligible := prismcells.ScaleSourceProfile(prism.Profile, prism.SectionDelta > 0)
	if prism.SurfaceResult || !prism.Xform.IsValid() || !eligible {
		return facetedPayload{}, fmt.Errorf("%w: scale needs a line/circular solid prism", ErrUnsupported)
	}
	if !curved {
		return certifiedScaleSource(ctx, b, 0.1)
	}
	// The source's curved-face displacement grows by factor, and a subsequent
	// similarity cannot refine this first held mesh, so hold the finest chord
	// that fits. A body too large for it under the chord limit takes the
	// coarser one, which reserves half of the 0.1 mm target for its chord and
	// half for construction rounding.
	fine := math.Nextafter(0.001/math.Max(1, factor), 0)
	coarse := math.Nextafter(0.05/math.Max(1, factor), 0)
	if fine <= 0 {
		return facetedPayload{}, fmt.Errorf("%w: the scale leaves no representable curved-source chord", ErrUnsupported)
	}
	fp, err := certifiedScaleSource(ctx, b, fine)
	if errors.Is(err, ErrUnsupported) {
		return certifiedScaleSource(ctx, b, coarse)
	}
	return fp, err
}

// revolveScaleSource admits a solid Revolve, complete or partial, only after
// its own tessellation proves both the boundary and occupied volume and an
// its own contact audit covers the held mesh. The similarity
// then carries those proofs through the same faceted path as a prism.
func revolveScaleSource(ctx context.Context, b *Body, source revolvePayload, factor float64) (facetedPayload, error) {
	// A meridian displaced by SectionDelta is admitted: the mesh below charges it on every face, on the area and on the
	// occupied volume.
	if source.SurfaceResult || !source.Xform.IsValid() {
		return facetedPayload{}, fmt.Errorf("%w: scale needs an exact solid Revolve", ErrUnsupported)
	}
	chord := math.Nextafter(0.05/math.Max(1, factor), 0)
	if chord <= 0 {
		return facetedPayload{}, fmt.Errorf("%w: the scale leaves no representable Revolve chord", ErrUnsupported)
	}
	// The source's VerifyAll tessellation already ran the facet-pair contact
	// audit on the held mesh, so no second audit is added here.
	return certifiedScaleSource(ctx, b, chord)
}

// fineRevolveImage is the image of a solid Revolve whose meridian has straight
// lines alone, from a mesh at the fine chord a curved prism takes first. The
// area bound follows the chord, and at the one revolveScaleSource takes it is
// beyond Verify's default tolerance at ordinary sizes. An error means only that
// the finer mesh does not serve, and the caller then takes the coarse one. A
// meridian with an arc is refused here: its wall is curved both ways, so the
// fine chord asks for far more facets and still leaves the area bound beyond
// that tolerance.
//
// far is the size of the coordinates the map works on. Their rounding can fold
// small facets that a coarse mesh keeps apart, which Verify alone would find
// (agent-docs/command-api-design.md §3.1). So the finer mesh serves only where
// that rounding is under a thousandth of its scaled chord.
func fineRevolveImage(ctx context.Context, b *Body, source revolvePayload, factor, far float64,
	image func(context.Context, facetedPayload) (*Body, error)) (*Body, error) {
	chord := math.Nextafter(0.001/math.Max(1, factor), 0)
	if source.SurfaceResult || !source.Xform.IsValid() || source.SectionDelta != 0 || chord <= 0 || !straightMeridian(source.Profile) {
		return nil, fmt.Errorf("%w: the finer chord takes an exact solid Revolve of straight lines", ErrUnsupported)
	}
	if !(far*0x1p-51 <= factor*chord*0x1p-10) {
		return nil, fmt.Errorf("%w: the anchor is too far away for the finer chord", ErrUnsupported)
	}
	ctx, keep := topo.WithTrialChecks(ctx)
	fp, err := certifiedScaleSource(ctx, b, chord)
	if err != nil {
		return nil, err
	}
	scaled, err := image(ctx, fp)
	if err != nil {
		return nil, err
	}
	keep()
	return scaled, nil
}

// straightMeridian reports whether every meridian segment is a line, whole or trimmed.
func straightMeridian(profile momentinput.Profile) bool {
	for _, loop := range append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...) {
		for _, segment := range loop.Segments {
			if _, line := segment.(sectionrecord.LineSeg); !line {
				return false
			}
		}
	}
	return true
}

// auditHeldScaleContact checks every held facet pair of a scale source for
// contact, so rounded tessellation coordinates cannot introduce an unproven
// contact before ScaleMesh moves them. It can only refuse.
func auditHeldScaleContact(ctx context.Context, fp facetedPayload) error {
	budget := proofbound.NewWorkBudget(ctx)
	data, err := revolvemesh.RequireRevolveFacetAreas(budget, fp.Verts, fp.Tris, 0)
	if err != nil {
		return err
	}
	return revolvemesh.RevolveContactAudit(budget, data, fp.Tris, 0)
}

// certifiedScaleSource transfers an authenticated source mesh to the
// similarity evaluator. Each facet group keeps its source face's surface as a
// mesh Boolean would (booleaneval.FaceGroups), its origins, and the roles it
// inherited from a Boolean as the group's Upstream (prism-boolean §11).
func certifiedScaleSource(ctx context.Context, b *Body, chord float64) (facetedPayload, error) {
	mesh, err := tessellateContext(ctx, b.operand(), units.Millimeters(chord), VerifyAll)
	if err != nil {
		return facetedPayload{}, err
	}
	if !mesh.n.BoundaryOK || !mesh.n.SymDiffOK || len(mesh.n.Vertices) == 0 || len(mesh.n.Triangles) == 0 {
		return facetedPayload{}, fmt.Errorf("%w: the source mesh has no complete similarity proof", ErrUnsupported)
	}
	budget := proofbound.NewWorkBudget(ctx)
	vertexBound, err := topobuild.VertexBoundsWithin(budget, &mesh.n)
	if err != nil {
		return facetedPayload{}, err
	}
	groups, faceID, err := facetedrecord.ScaleSourceGroups(budget, bodyNode(b))
	if err != nil {
		return facetedPayload{}, err
	}
	tagged, err := booleaneval.FaceGroups(ctx, bodyNode(b), &mesh.n)
	if err != nil {
		return facetedPayload{}, err
	}
	for i, face := range topobuild.Faces(bodyNode(b)) {
		// A face that states no tag here keeps the plain group.
		if tagged[i].Retained {
			groups[faceID[face]] = tagged[i]
		}
	}
	source, meshBound := make([]int, len(mesh.n.Triangles)), 0.0
	for t, tri := range mesh.n.Triangles {
		if err := budget.Step(); err != nil {
			return facetedPayload{}, err
		}
		id, ok := faceID[mesh.n.Source[t]]
		if !ok {
			return facetedPayload{}, fmt.Errorf("%w: a facet's source is not a face of the body", ErrBooleanFailed)
		}
		source[t] = id
		meshBound = max(meshBound, vertexBound[tri[0]], vertexBound[tri[1]], vertexBound[tri[2]])
	}
	lo, hi := mesh.n.Vertices[0], mesh.n.Vertices[0]
	for _, vertex := range mesh.n.Vertices[1:] {
		if err := budget.Step(); err != nil {
			return facetedPayload{}, err
		}
		lo = r3.NewVec(math.Min(lo.X, vertex.X), math.Min(lo.Y, vertex.Y), math.Min(lo.Z, vertex.Z))
		hi = r3.NewVec(math.Max(hi.X, vertex.X), math.Max(hi.Y, vertex.Y), math.Max(hi.Z, vertex.Z))
	}
	// The held box diagonal bounds every held pair. Each true boundary point
	// is within mesh.bound of the held boundary, so two such points add twice
	// that displacement to the centroid allowance's diameter.
	diameter := proofbound.AbsSumUpper(proofbound.DvLenUpper(proofbound.HeldDelta(hi, lo)),
		proofbound.ProductUpper(2, mesh.n.Bound))
	if proofbound.IsNonFinite(diameter) {
		return facetedPayload{}, fmt.Errorf("%w: the source has no finite diameter bound", ErrUnsupported)
	}
	return facetedPayload{
		SimilaritySource: true,
		ContactAudited:   true,
		Verts:            mesh.n.Vertices,
		VertexBound:      vertexBound,
		Tris:             mesh.n.Triangles,
		Src:              source,
		Groups:           groups,
		MeshBound:        meshBound,
		VolSymDiff:       mesh.n.VolSymDiff,
		Located:          mesh.n.Located,
		AreaSlack:        mesh.n.AreaSlack,
		DPair:            diameter,
		Xform:            r3.Identity(),
	}, nil
}
