package facetedrecord

import (
	"context"
	"fmt"
	"math"

	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/occupancy"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// SplitFlat returns fp, a scale source held at the mesh of an exact body, with the facets split away that the rounding of
// that mesh flattened or turned over (meshbool.RebuildRounded). A cap's triangulation may join three corners of one line,
// and far from the origin their rounding then folds the facet. No corner moves, and each split is charged to the vertex
// bounds, the area and the volume. A mesh without such a facet comes back as it is.
func SplitFlat(ctx context.Context, budget *proofbound.WorkBudget, fp Payload) (Payload, error) {
	m, changed, err := meshbool.RebuildRoundedWithin(ctx, budget, meshbool.RoundedMesh{
		Verts: fp.Verts, Tris: fp.Tris, Src: fp.Src, VertexBound: fp.VertexBound,
		Moved: make([]bool, len(fp.Verts)), Drawn: true,
	})
	if err != nil || !changed {
		return fp, err
	}
	fp.Verts, fp.Tris, fp.Src, fp.VertexBound = m.Verts, m.Tris, m.Src, m.VertexBound
	fp.MeshBound = max(fp.MeshBound, slices.Max(m.VertexBound))
	fp.AreaSlack = proofbound.AbsSumUpper(fp.AreaSlack, m.SplitArea)
	fp.VolSymDiff = proofbound.AbsSumUpper(fp.VolSymDiff, m.SplitVolume)
	return fp, nil
}

// ScaleImage returns the payload of body's positive uniform image about
// anchor by factor s, from the certified similarity source fp. A source is an
// authenticated point-loft Split slab, a marked similarity source, a marked
// Boolean result whose proof fields are complete, or an unmarked faceted
// solid whose proof fields are complete. The image of the last kind records the
// audit of its source mesh (massmoment.AuditMesh) as an unrun check. Every
// other source refuses.
// A retained Plane, Cylinder, Sphere or Torus tag keeps its tag at ScaleTag's image; a
// retained Cone, any denoted tag and any unretained curved tag read Faceted.
// Source records are dropped; the held mesh and its bounds follow the image.
func ScaleImage(ctx context.Context, body *topo.Body, fp Payload, anchor r3.Vec, s float64) (Payload, error) {
	pointSlab := fp.PointPlane != nil && fp.PointPlane.Base.PointSection != nil
	solid := body.Kind == topo.BodySolid && body.Solid
	booleanSource := fp.BooleanSimilaritySource && solid
	// An unmarked faceted solid has no similarity mark, but its held mesh
	// carries the same proof fields every faceted reading trusts. The recorded
	// mesh audit supplies the embedding that ScaleMesh assumes.
	facetedSource := !pointSlab && !fp.SimilaritySource && !fp.BooleanSimilaritySource && solid
	if (!pointSlab && !fp.SimilaritySource && !booleanSource && !facetedSource) || !fp.Xform.IsValid() ||
		len(fp.Verts) == 0 || len(fp.VertexBound) != len(fp.Verts) {
		return Payload{}, fmt.Errorf("%w: this body has no certified similarity source", decaderr.ErrUnsupported)
	}
	budget := proofbound.NewWorkBudget(ctx)
	if booleanSource || facetedSource {
		faces, err := faceCount(budget, body)
		if err != nil {
			return Payload{}, err
		}
		complete, err := CertifiedFacetedSimilaritySource(budget, fp, faces)
		if err != nil {
			return Payload{}, err
		}
		if !complete {
			kind := "Boolean"
			if facetedSource {
				kind = "faceted"
			}
			return Payload{}, fmt.Errorf("%w: the %s similarity source has no complete proof", decaderr.ErrUnsupported, kind)
		}
	}
	if facetedSource {
		verts, tris, audited := fp.Verts, fp.Tris, fp.ContactAudited
		fp.HeldChecks = withHeldCheck(fp.HeldChecks, topo.NewHeldCheck(func(ctx context.Context) error {
			if err := massmoment.AuditMesh(ctx, verts, tris, audited); err != nil {
				return fmt.Errorf("the faceted similarity source failed its mesh audit: %w", err)
			}
			return nil
		}))
	}
	if fp.PointSimilarity != nil && fp.PointSimilarity.Slice != fp.PointPlane {
		return Payload{}, fmt.Errorf("%w: the slab similarity source does not match its Split source", decaderr.ErrUnsupported)
	}
	mesh, err := facetproof.ScaleMesh(ctx, budget, fp.Verts, fp.Tris, fp.VertexBound,
		fp.VolSymDiff, fp.AreaSlack, anchor, s)
	if err != nil {
		return Payload{}, err
	}
	next := fp
	next.SmoothRectSection = nil
	next.SmoothHomotheticSection = nil
	next.BordersInSlack = false
	rebuilt := false
	next.Src, rebuilt, err = mesh.RebuildWithin(ctx, budget, next.Src)
	if err != nil {
		return Payload{}, err
	}
	next.Verts, next.Tris = mesh.Verts, mesh.Tris
	next.VertexBound, next.MeshBound = mesh.VertexBound, mesh.MeshBound
	next.VolSymDiff, next.AreaSlack = mesh.VolSymDiff, mesh.AreaSlack
	next.Summed = topo.NewSummedError(mesh.SymDiffOf(fp.Summed.Beside(fp.VolSymDiff)), mesh.VolSymDiff)
	cube := new(big.Rat).SetFloat64(s)
	cube.Mul(cube, cube).Mul(cube, new(big.Rat).SetFloat64(s))
	next.Located, err = fp.LocatedVolume().Image(budget, next.Verts, next.Tris, next.VolSymDiff,
		func(p r3.Vec) r3.Vec { return anchor.Add(p.Sub(anchor).Scale(s)) },
		// p−anchor is at most |p|+|anchor|, so both join the scaled terms.
		func(b topo.Box) float64 { return topo.MapMiss(b, anchor.Scale(max(1, s)), max(1, s)) },
		proofbound.RatFloatUp(cube), new(big.Rat).Mul(cube, new(big.Rat).SetFloat64(fp.VolSymDiff)))
	if err != nil {
		return Payload{}, err
	}
	scaled := func(p r3.Vec) r3.Vec { return anchor.Add(p.Sub(anchor).Scale(s)) }
	next.HeldChecks = withHeldCheck(topo.MovedSurfaces(fp.HeldChecks, scaled,
		func(p r3.Vec) float64 { return scaleRound(anchor, p, scaled(p), s) }, s, 2*mesh.Round), mesh.Held)
	// Scaling the old diameter does not include the held vertices' new
	// rounding, and the held box says nothing about true boundary the mesh
	// misses. The centroid's yardstick must cover both the true body and this
	// rounded held body; mesh.Round covers the rounding at both ends of a pair.
	diameter, err := sourceDiameterUpper(next.Verts, next.MeshBound, budget.Step)
	if err != nil {
		return Payload{}, err
	}
	next.DPair = max(diameter, proofbound.AbsSumUpper(
		proofbound.ProductUpper(fp.DPair, s), proofbound.ProductUpper(2, mesh.Round)))
	next.BindWide(fp.WideBound().Placed(s, mesh.Round))
	next.BindLateWide(fp.LateWideBound().Placed(s, mesh.Round))
	next.SettledRims = occupancy.Binding{}
	if fp.RimsSettled() && !rebuilt {
		next.BindSettledRims()
	}
	next.BindUnplaced(nil)
	if marks := fp.UnplacedVertices(); marks != nil {
		reach := fp.UnplacedReaches()
		if rebuilt || len(next.Verts) != len(marks) {
			marks, reach = slices.Repeat([]bool{true}, len(next.Verts)), nil
		}
		next.BindUnplaced(marks)
		next.BindUnplacedReach(placedReach(reach, s, mesh.Round))
	}
	var slabs []meshbool.FacetSlab
	if !rebuilt {
		slabs = fp.carriedSlabs(next.Verts, next.Tris, next.VertexBound, s, func([3]int) float64 { return mesh.Round })
	}
	next.BindFacetSlabs(slabs)
	// A rebuild may move the surface past the rounding.
	if bound := fp.BoundaryBound(); !rebuilt {
		next.BindBoundary(proofbound.AbsSumUpper(proofbound.ProductUpper(bound, s), mesh.Round))
	}
	next.Xform = r3.Identity()
	next.PointPlaneSourceEligible = false
	next.AxialSectionJoin = false
	next.PrismPatternJoin = nil
	next.ObliqueBoss = nil
	next.PrismUnionFillet = nil
	next.ConvexChamfer = nil
	next.CrossCylinderBore = nil
	next.LoftCylinderJoin = nil
	next.LoftCylinderBore = nil
	next.LoftMirrorJoin = nil
	next.LoftMirrorCopy = nil
	next.MirrorCapGroups = nil
	next.LoftMirrorCylinderJoin = nil
	next.LoftMirrorCylinderBore = nil
	next.RevolveLoftJoin = nil
	next.RevolveLoftSector = nil
	next.CapSides, next.CapSideLocals, next.CapSideMesh = nil, nil, occupancy.Binding{}
	next.LoftFacesPrimitive = false
	next.CircularFitPrimitive = false
	next.LoftFacesCap = nil
	next.LoftFacesToe = nil
	next.LoftFacesTrim = nil
	next.CopyLineage = nil
	next.ExactCopyMoments = nil
	next.PointSection, next.PointCone = nil, nil
	next.ExactSourceVerts, next.ExactSourceTris = nil, nil
	next.LowerSupport = nil
	next.Groups = make([]Group, len(fp.Groups))
	coneLows, err := scaledConeLows(budget.Step, fp.Groups, next.Src, next.Tris, next.Verts, anchor, s)
	if err != nil {
		return Payload{}, err
	}
	for i := range next.Groups {
		if err := budget.Step(); err != nil {
			return Payload{}, err
		}
		next.Groups[i] = fp.Groups[i]
		group := &next.Groups[i]
		group.FilletCarrier = nil
		group.TrueCylinder = nil
		group.TrueWall, group.AreaWall = nil, nil
		// A scale too small to change the tag's floats still moves the true plane, so each claim that a plane is
		// exact goes, unless the image is exact below.
		wasExact := group.PlacedPlane != nil && group.Surface == surfacegeom.Surface(*group.PlacedPlane)
		group.PlacedPlane, group.MeshSlab, group.placedSlab = nil, nil, nil
		// A similarity scales the true patch while the record states the unscaled circle and plane
		// (agent-docs/faceted-source-retention-design.md §3.6).
		group.PlaneRim = nil
		if group.HasCentroid {
			centroid, centroidErr := SimilarCapCentroid(group.Centroid, anchor, s)
			group.Centroid, err = centroid, centroidErr
			if err != nil {
				return Payload{}, err
			}
		}
		if _, plane := group.Surface.(surfacegeom.Plane); !group.Retained &&
			(group.Denoted != nil || group.Surface != nil && !plane) {
			// An unretained curved or denoted tag has no similarity image
			// here. Dropping it to Faceted claims less than the source did.
			group.Surface, group.Denoted, group.NormalBound, group.Reversed = nil, nil, 0, false
		}
		if group.Retained {
			// A uniform scale keeps every normal, so a retained Plane,
			// Cylinder, Cone, Sphere or Torus keeps its tag at the image of
			// ScaleTag or scaleCone. A denoted face takes the exact image of
			// the surface it denotes along.
			// The group's own departure carries over (an angle survives the
			// scale) and the image adds only its rounding.
			moved, add, stated := ScaleTag(group.Surface, anchor, s)
			if cone, ok := group.Surface.(surfacegeom.Cone); ok {
				moved, add, stated = scaleCone(cone, anchor, s, next.MeshBound, coneLows[i])
			}
			if stated {
				group.TruePlane, group.AreaPlane = scaledTruePlane(*group, moved, anchor, s), scaledTruePlane(group.forArea(), moved, anchor, s)
				group.Surface = moved
				if plane, ok := moved.(surfacegeom.Plane); ok && wasExact && add == 0 {
					group.PlacedPlane = &plane // no rounding: the image's origin and frame are the exact ones
				}
				group.NormalBound = min(2, proofbound.AbsSumUpper(group.NormalBound, add))
				group.NormalRecord = topo.ScaledNormalRecord(group.NormalRecord, s)
				if group.Denoted != nil {
					denoted := group.Denoted.Scaled(anchor, s)
					group.Denoted = &denoted
				}
				scaleDisplacement(group, s)
				continue
			}
		}
		if _, plane := group.Surface.(surfacegeom.Plane); group.Retained && (!plane || group.Denoted != nil) {
			// A tag with no stated bound reads Faceted: it has no similarity
			// image here.
			group.Surface, group.Denoted, group.Retained, group.NormalBound = nil, nil, false, 0
		}
		if plane, ok := group.Surface.(surfacegeom.Plane); ok {
			origin := anchor.Add(plane.Frame.Origin().Sub(anchor).Scale(s))
			frame, frameErr := r3.NewFrame(origin, plane.Frame.U(), plane.Frame.V())
			if frameErr != nil {
				return Payload{}, fmt.Errorf("%w: a scaled cap frame is not representable: %s", decaderr.ErrUnsupported, frameErr)
			}
			scaled := surfacegeom.Plane{Frame: frame}
			group.TruePlane, group.AreaPlane = group.TruePlane.Untagged(), nil
			group.Surface = scaled
			// NewFrame may round the held axes again. The exact similar plane
			// keeps its old normal; two unit normals differ by at most 2.
			group.NormalBound = 2
			group.CapRecord, group.AxialDelta, group.HasAxialDelta = nil, 0, false
			group.ViewCharge = false
			group.ExtentDelta = 0
		}
	}
	if pointSlab {
		CarryPointPlaneScale(fp, &next, anchor, s, mesh.Round)
	} else {
		// Only a Split slab carries its rational cut maps through a scale.
		next.PointPlane, next.PointSimilarity, next.PointPlaneCapDisplacement = nil, nil, 0
	}
	if proofbound.IsNonFinite(next.DPair) || proofbound.IsNonFinite(next.PointPlaneCapDisplacement) {
		return Payload{}, fmt.Errorf("%w: the scaled source proof is not finite", decaderr.ErrUnsupported)
	}
	return next, nil
}

// CarryPointPlaneScale records the new image of an authenticated Split slab.
// The caller has already scaled and audited the held mesh and its source groups.
func CarryPointPlaneScale(source Payload, scaled *Payload, anchor r3.Vec, factor, imageRound float64) {
	scaled.PointPlaneCapDisplacement = proofbound.AbsSumUpper(
		proofbound.ProductUpper(source.PointPlaneCapDisplacement, factor), imageRound)
	record := PointPlaneSimilarityRecord{Slice: source.PointPlane}
	if source.PointSimilarity == nil {
		if source.Xform != r3.Identity() {
			record.Steps = append(record.Steps, PointPlaneSimilarityStep{Motion: source.Xform,
				MeshBound: source.MeshBound, CapDisplacement: source.PointPlaneCapDisplacement})
		}
	} else {
		record.Steps = append(record.Steps, source.PointSimilarity.Steps...)
	}
	record.Steps = append(record.Steps, PointPlaneSimilarityStep{Anchor: anchor, Factor: factor,
		MeshBound: scaled.MeshBound, CapDisplacement: scaled.PointPlaneCapDisplacement})
	scaled.PointSimilarity = &record
}

// faceCount counts body's faces. Each lump and shell read charges budget one
// step.
func faceCount(budget *proofbound.WorkBudget, body *topo.Body) (int, error) {
	n := 0
	for _, lump := range body.Lumps {
		if err := budget.Step(); err != nil {
			return 0, err
		}
		for _, shell := range lump.Shells {
			if err := budget.Step(); err != nil {
				return 0, err
			}
			n += len(shell.Faces)
		}
	}
	return n, nil
}

// scaleRound bounds how far image lies from the exact image of p under the scale by s about anchor.
func scaleRound(anchor, p, image r3.Vec, s float64) float64 {
	if !proofbound.AllFinite([]r3.Vec{anchor, p, image}) {
		return math.Inf(1)
	}
	factor := new(big.Rat).SetFloat64(s)
	worst := 0.0
	for _, c := range [3][3]float64{{anchor.X, p.X, image.X}, {anchor.Y, p.Y, image.Y}, {anchor.Z, p.Z, image.Z}} {
		from := new(big.Rat).SetFloat64(c[0])
		exact := new(big.Rat).Sub(new(big.Rat).SetFloat64(c[1]), from)
		exact.Mul(exact, factor).Add(exact, from)
		exact.Sub(exact, new(big.Rat).SetFloat64(c[2]))
		worst = max(worst, proofbound.RatFloatUp(exact.Abs(exact)))
	}
	return proofbound.Radius3D(worst)
}
