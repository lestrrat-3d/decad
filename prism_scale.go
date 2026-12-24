package decad

import (
	"context"
	"errors"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// prismScaleSource turns an authenticated line/circular prism into the
// certified faceted source consumed by ScaleMesh. The prism tessellator gives
// its shared-edge topology, source-face map and occupied-volume proof. A
// curved face becomes Faceted because this path has no scaled normal proof.
func prismScaleSource(ctx context.Context, b *Body, prism prismPayload, factor float64) (facetedPayload, error) {
	curved, eligible := prismcells.ScaleSourceProfile(prism.Profile)
	if prism.SurfaceResult || prism.SectionDelta != 0 || prism.Z0Delta != 0 || prism.Z1Delta != 0 ||
		!prism.Xform.IsValid() || !eligible {
		return facetedPayload{}, fmt.Errorf("%w: scale needs an exact line/circular solid prism", ErrUnsupported)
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
	if source.SurfaceResult || !source.Xform.IsValid() || source.SectionDelta != 0 {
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
// similarity evaluator. Curved faces become Faceted; planar source tags and
// all face origins remain attached to their source facet groups, a face's
// inherited Boolean roles as the group's Upstream (prism-boolean §11).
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
	groups, faceID, err := scaleSourceGroups(budget, bodyNode(b))
	if err != nil {
		return facetedPayload{}, err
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
		AreaSlack:        mesh.n.AreaSlack,
		DPair:            diameter,
		Xform:            r3.Identity(),
	}, nil
}

// scaleSourceGroups makes one facet group of each face of body, in face order, and
// the index that finds it. Each lump, shell, face and role read charges budget
// one step.
func scaleSourceGroups(budget *proofbound.WorkBudget, body *topo.Body) ([]facetGroup, map[*topo.Face]int, error) {
	var groups []facetGroup
	faceID := map[*topo.Face]int{}
	roles := func(refs []provenance.Ref) ([]provenance.Ref, error) {
		var out []provenance.Ref
		for _, ref := range refs {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			out = append(out, ref)
		}
		return out, nil
	}
	for _, lump := range body.ReadLumps() {
		if err := budget.Step(); err != nil {
			return nil, nil, err
		}
		for _, shell := range lump.Shells {
			if err := budget.Step(); err != nil {
				return nil, nil, err
			}
			for _, face := range shell.Faces {
				if err := budget.Step(); err != nil {
					return nil, nil, err
				}
				origins, err := roles(face.Origins)
				if err != nil {
					return nil, nil, err
				}
				upstream, err := roles(face.Upstream)
				if err != nil {
					return nil, nil, err
				}
				// The source mesh supplies every curved-face displacement. The
				// image keeps origins and publishes Faceted without a normal tag.
				group := facetGroup{Origins: origins, Upstream: upstream}
				if plane, ok := face.Surface.(surfacegeom.Plane); ok {
					group.Surface, group.Planar = plane, true
				}
				faceID[face] = len(groups)
				groups = append(groups, group)
			}
		}
	}
	return groups, faceID, nil
}
