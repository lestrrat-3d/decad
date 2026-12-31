package facetedrecord

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"
	"unsafe"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/exactrotation"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/occupancy"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/surfaceplace"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Placed re-evaluates the held mesh under the composed motion: the vertices
// move through the delta motion (float rounding is folded into the proven
// bounds — the geometry is never silently trusted), the check that the moved
// mesh stays embedded is recorded unrun (Payload.HeldChecks), a reflection flips the windings, and the
// topology and measurements rebuild from the moved mesh.
func (fp Payload) Placed(ctx context.Context, env topo.Env, composed r3.Transform) (*topo.Body, error) {
	return fp.PlacedWith(ctx, env, composed, nil)
}

// PlacedWith is Placed for a copy that denotes the exact rotation exact, or
// the float placement alone when exact is nil. With a record the result
// denotes Q*S + t_Q, where S is fp's true solid: the held mesh is placed by
// the float delta as ever, charged for its distance to Q, and every record
// that describes the float placement rather than Q is dropped (every denoted
// patch and non-retained surface tag, PointSection, PointPlane,
// PointSimilarity, RevolveLoftSector and LoftMirrorCopy). A retained group
// tag survives with the charge of ExactGroupPlaced. A dropped record is never
// rebuilt from a later float placement.
func (fp Payload) PlacedWith(ctx context.Context, env topo.Env, composed r3.Transform,
	exact *exactrotation.Rotation) (*topo.Body, error) {
	return fp.placedWithReplay(ctx, env, composed, exact, nil, false, nil, false)
}

// PlacedFrom is an ordinary placement with the live source topology available
// to authenticate retained slab carriers.
func (fp Payload) PlacedFrom(ctx context.Context, env topo.Env, composed r3.Transform,
	source *topo.Body, reusePatches bool) (*topo.Body, error) {
	return fp.placedWithReplay(ctx, env, composed, nil, nil, false, source, reusePatches)
}

// PlacedReplay places a bounded faceted source and rebuilds its proven body.
func (fp Payload) PlacedReplay(ctx context.Context, env topo.Env, composed r3.Transform, replay *proofbound.ReplayBudget) (*topo.Body, error) {
	if replay == nil || fp.PointPlane != nil || fp.LoftMirrorJoin != nil || fp.LoftMirrorCopy != nil || fp.MirrorCapGroups != nil || fp.PointCone != nil {
		return nil, fmt.Errorf("%w: bounded placement does not support this source record", decaderr.ErrUnsupported)
	}
	return fp.placedWithReplay(ctx, env, composed, nil, replay, false, nil, false)
}

func (fp Payload) placedWithReplay(ctx context.Context, env topo.Env, composed r3.Transform,
	exact *exactrotation.Rotation, replay *proofbound.ReplayBudget, unchanged bool, source *topo.Body,
	reusePatches bool) (*topo.Body, error) {
	budget := proofbound.NewWorkBudget(ctx)
	if replay != nil {
		if len(fp.Verts) > 65536 || len(fp.Tris) > 65536 || len(fp.Groups) > 65536 {
			return nil, fmt.Errorf("%w: bounded placement source exceeds its record cap", decaderr.ErrUnsupported)
		}
		if err := replay.ReserveArray(ctx, uint64(len(fp.Groups)), uint64(unsafe.Sizeof(Group{}))); err != nil {
			return nil, err
		}
		if err := replay.ReserveArray(ctx, uint64(len(fp.Verts)), uint64(unsafe.Sizeof(r3.Vec{}))); err != nil {
			return nil, err
		}
		if err := replay.ReserveArray(ctx, uint64(len(fp.Tris)), uint64(unsafe.Sizeof([3]int{}))); err != nil {
			return nil, err
		}
		groupWork, ok := proofbound.WallCheckedMul(uint64(len(fp.Groups)), uint64(len(fp.Verts)))
		if !ok {
			return nil, replay.SpendWork(ctx, proofbound.MaxMultiwayWorkPerCall+1)
		}
		if err := replay.SpendWork(ctx, groupWork+4*uint64(len(fp.Groups))+3*uint64(len(fp.Verts))+uint64(len(fp.Tris))); err != nil {
			return nil, err
		}
		if err := replay.ReserveRecords(ctx, 4+uint64(len(fp.Groups))+uint64(len(fp.Verts))+uint64(len(fp.Tris))); err != nil {
			return nil, err
		}
		budget = replay.WorkBudget(ctx)
	}
	if err := budget.Err(); err != nil {
		return nil, err
	}
	delta := r3.Identity()
	var err error
	if !unchanged {
		delta, err = PlacementDelta(fp.Xform, composed)
		if err != nil {
			return nil, err
		}
	}
	if replay != nil {
		for _, group := range fp.Groups {
			if group.Denoted != nil || (group.Surface != nil && delta != r3.Identity() && !facetproof.TranslationOnly(delta)) {
				return nil, fmt.Errorf("%w: bounded placement group proof is unavailable", decaderr.ErrUnsupported)
			}
		}
	}
	next := fp
	next.SmoothRectSection = nil
	next.SmoothHomotheticSection = nil
	next.AxialSectionJoin = false
	next.BordersInSlack = false
	next.PrismPatternJoin = nil
	next.Xform = composed
	next.LowerSupport = nil
	next.PointCone = nil
	next.LoftFacesCap = nil
	next.LoftFacesToe = nil
	next.LoftFacesTrim = nil
	next.CopyLineage = nil
	next.ExactCopyMoments = nil
	// A rigid copy keeps the immutable Split source for certified face
	// centroid ranking, but cannot become a new structural Split source.
	next.PointPlaneSourceEligible = false
	next.RevolveLoftJoin = nil
	next.ObliqueBoss = nil
	next.PrismUnionFillet = nil
	next.ConvexChamfer = nil
	next.CrossCylinderBore = nil
	next.LoftCylinderJoin = nil
	next.LoftCylinderBore = nil
	next.LoftMirrorJoin = nil
	next.LoftMirrorCopy = nil
	next.LoftMirrorCylinderJoin = nil
	next.LoftMirrorCylinderBore = nil
	next.RevolveLoftSector = nil
	// The true solid follows each exact reading of delta, even when the
	// accumulated float placement later returns to identity.
	if delta != r3.Identity() {
		next.PointSection = nil
	}
	if fp.LoftMirrorJoin != nil && fp.Xform == r3.Identity() {
		next.LoftMirrorCopy = &LoftMirrorPlacementRecord{Source: fp.LoftMirrorJoin, Motion: composed}
	} else if fp.LoftMirrorCopy != nil {
		next.LoftMirrorCopy = &LoftMirrorPlacementRecord{Source: fp.LoftMirrorCopy.Source, Motion: composed}
	}
	if fp.PointCone != nil && fp.Xform == r3.Identity() {
		next.RevolveLoftSector = &RevolveLoftSectorPlacement{Source: fp.PointCone, Motion: composed}
	}
	if exact != nil {
		next.LoftMirrorCopy = nil
		next.RevolveLoftSector = nil
		next.PointSection = nil
		next.PointPlane = nil
		next.PointSimilarity = nil
		next.PointPlaneCapDisplacement = 0
		next.ExactPlaced = true
	}
	next.Groups = append([]Group(nil), fp.Groups...)
	if fp.LoftMirrorJoin != nil && fp.MirrorCapGroups == nil {
		return nil, fmt.Errorf("%w: a loft mirror join lost its outer-cap groups", decaderr.ErrUnsupported)
	}
	if fp.MirrorCapGroups != nil {
		for endCap, group := range fp.MirrorCapGroups {
			if group < 0 || group >= len(next.Groups) {
				return nil, fmt.Errorf("%w: placed mirror join lost an outer cap", decaderr.ErrUnsupported)
			}
			role := provenance.RoleCapStart
			if endCap == 1 {
				role = provenance.RoleCapEnd
			}
			origins := append([]provenance.Ref(nil), next.Groups[group].Origins...)
			next.Groups[group].Origins = append(origins, provenance.Ref{Producer: env.Ref, Role: role})
		}
	}
	var replayCharge massmoment.MapCharge
	if replay != nil {
		replayCharge, err = massmoment.ReplayPlacementCharge(ctx, delta, replay)
		if err != nil {
			return nil, err
		}
	}
	reach := fp.MeshBound
	for _, beta := range fp.VertexBound {
		reach = max(reach, beta)
	}
	reach = proofbound.AbsSumUpper(reach, fp.MeshBound)
	slabSources := fp.placedSlabSources(source, delta == r3.Identity())
	var slabMove *slabPlacement
	for i := range next.Groups {
		next.Groups[i].placedSlab = nil
		distance, slabSource := slabSources[i]
		slabSource = slabSource && !proofbound.IsNonFinite(distance)
		if slabSource && delta == r3.Identity() {
			next.Groups[i].placedSlab = topo.NewPlacedSlab(next.Groups[i].Surface, distance)
		}
		// A placement proves PlacedPlane again or drops it: a move too small to change the tag's floats still moves
		// the true plane.
		if delta != r3.Identity() {
			next.Groups[i].PlacedPlane = nil
			if exact == nil {
				next.Groups[i].AreaPlane = nil
				next.Groups[i].TruePlane = next.Groups[i].TruePlane.Untagged()
			}
		}
		// A placement moves the true patch by the exact map while the record states the unplaced circle and
		// plane (agent-docs/faceted-source-retention-design.md §3.6): it carries nothing.
		if exact != nil || delta != r3.Identity() {
			next.Groups[i].PlaneRim = nil
		}
		if exact != nil || delta != r3.Identity() {
			next.Groups[i].FilletCarrier = nil
			next.Groups[i].TrueCylinder = nil
			// ExactGroupPlaced maps the wall on, and so does a stated departure below.
			next.Groups[i].TrueWall, next.Groups[i].AreaWall = nil, nil
			if exact != nil {
				next.Groups[i].AreaWall = fp.Groups[i].statedWall()
			}
		}
		if exact != nil {
			if err := ExactGroupPlaced(&next.Groups[i], exact, delta, fp.Verts, reach); err != nil {
				return nil, err
			}
			continue
		}
		if next.Groups[i].HasCentroid {
			var reading measurement.VecMeasurement
			var err error
			if replay != nil {
				reading, err = replayPlacedCapCentroid(ctx, next.Groups[i].Centroid, delta, replayCharge, replay)
			} else {
				reading, err = PlacedCapCentroid(next.Groups[i].Centroid, delta)
			}
			if err != nil {
				return nil, err
			}
			next.Groups[i].Centroid = reading
		}
		// A later structural trim requires the unplaced source. Its retained
		// public surface identity still moves with this faceted restatement.
		// The moved tag is the float image of the source tag, a bounded
		// stand-in. NormalAt proves a denoted group against the denoted
		// patch's exact image and never reads NormalBound. A retained group adds
		// the departure of PlacedTagDeparture to its own, or the largest distance
		// of two unit normals where that states none. Any other group is charged
		// that distance.
		if tag := next.Groups[i].Surface; tag != nil && delta != r3.Identity() {
			switch tag.(type) {
			case surfacegeom.Plane, surfacegeom.Cylinder, surfacegeom.Cone, surfacegeom.Sphere, surfacegeom.Torus:
				var moved surfacegeom.Surface
				var replayDeparture float64
				var err error
				if replay != nil {
					plane, ok := tag.(surfacegeom.Plane)
					if !ok {
						return nil, fmt.Errorf("%w: bounded placement needs a plane", decaderr.ErrUnsupported)
					}
					moved, replayDeparture, err = replayTranslatedPlane(ctx, plane, delta, replay)
				} else {
					moved, err = surfaceplace.TransformSurface(tag, delta)
				}
				if err != nil {
					return nil, err
				}
				next.Groups[i].Surface = moved
				if slabSource {
					if slabMove == nil {
						slabMove = newSlabPlacement(delta, fp.Verts, reach)
					}
					next.Groups[i].placedSlab = slabMove.move(tag, moved, distance)
				}
				next.Groups[i].NormalBound = 2
				// The tag moved by the float image, which the extent bound
				// does not describe: it drops and the departed tag stays.
				next.Groups[i].ExtentDelta = 0
				if next.Groups[i].Retained && replay != nil {
					next.Groups[i].NormalBound = min(2, proofbound.AbsSumUpper(fp.Groups[i].NormalBound, replayDeparture))
				} else if next.Groups[i].Retained {
					next.Groups[i].PlacedPlane = placedPlane(fp.Groups[i], moved, delta)
					next.Groups[i].TruePlane = PlacedTruePlane(fp.Groups[i], moved, delta)
					next.Groups[i].AreaPlane = PlacedAreaPlane(fp.Groups[i], moved, delta)
					next.Groups[i].TrueCylinder = placedTrueCylinder(fp.Groups[i], moved, delta, fp.Verts, reach)
					g := fp.Groups[i]
					tagTrue := groupOnCapPlane(g.CapRecord, g.AxialDelta, g.HasAxialDelta, tag)
					add, stated := placedTagDepartureUnder(tag, moved, delta, fp.Verts, reach, tagTrue)
					if stated {
						next.Groups[i].NormalBound = min(2, proofbound.AbsSumUpper(fp.Groups[i].NormalBound, add))
						next.Groups[i].AreaWall = PlacedAreaWall(fp.Groups[i], moved, add)
					}
				}
				// A displacement stated with no record is relative to the tag
				// alone and moves with it; one relative to a record is dropped
				// with the record.
				if next.Groups[i].CapRecord != nil {
					next.Groups[i].CapRecord = next.Groups[i].CapRecord.Under(delta)
					if next.Groups[i].CapRecord == nil {
						next.Groups[i].AxialDelta, next.Groups[i].HasAxialDelta = 0, false
					}
				}
				// Only a Plane normal is U x V, which a reflection negates.
				if _, planar := tag.(surfacegeom.Plane); planar && delta.IsReflection() {
					next.Groups[i].Reversed = !next.Groups[i].Reversed
				}
			}
		}
		if next.Groups[i].Denoted != nil {
			denoted := next.Groups[i].Denoted.Transformed(delta)
			next.Groups[i].Denoted = &denoted
		}
	}
	if exact != nil && !exact.IsIdentity() {
		next.ExactSourceVerts, next.ExactSourceTris = nil, nil
	} else if !facetproof.TranslationOnly(delta) || !facetproof.TranslationOnly(composed) {
		next.ExactSourceVerts, next.ExactSourceTris = nil, nil
	} else if len(fp.ExactSourceVerts) == 0 && fp.MeshBound == 0 && fp.VolSymDiff == 0 &&
		fp.Xform == r3.Identity() {
		next.ExactSourceVerts = append([]r3.Vec(nil), fp.Verts...)
		next.ExactSourceTris = append([][3]int(nil), fp.Tris...)
	}
	var charge massmoment.MapCharge
	var placed facetproof.PlacedMesh
	if exact != nil {
		placed, err = facetproof.PlaceRotatedMesh(ctx, budget, fp.Verts, fp.Tris, fp.VertexBound,
			fp.VolSymDiff, fp.AreaSlack, delta, exact)
	} else {
		if replay != nil {
			charge = replayCharge
		} else {
			var linear [3][3]*big.Rat
			linear, err = massmoment.PlacementRotation(delta)
			if err == nil {
				charge, err = massmoment.MapChargeOf(linear)
			}
		}
		if err != nil {
			return nil, err
		}
		if replay != nil {
			placed, err = facetproof.PlaceMeshReplay(ctx, budget, fp.Verts, fp.Tris, fp.VertexBound, fp.VolSymDiff, fp.AreaSlack, charge.Stretch, charge.Volume, delta)
		} else {
			placed, err = facetproof.PlaceMesh(ctx, budget, fp.Verts, fp.Tris, fp.VertexBound, fp.VolSymDiff, fp.AreaSlack, charge.Stretch, charge.Volume, delta)
		}
	}
	if err != nil {
		return nil, err
	}
	// A bounded replay builds its body through its own audit, which refuses a
	// collapsed facet.
	rebuilt := false
	if replay == nil {
		next.Src, rebuilt, err = placed.Rebuild(ctx, next.Src)
		if err != nil {
			return nil, err
		}
	}
	next.Verts, next.Tris = placed.Verts, placed.Tris
	// A rebuild renumbers the vertices, so placed.Grown is measured before it.
	next.HeldChecks = withHeldCheck(topo.MovedSurfaces(fp.HeldChecks, delta.Apply, placed.PointRound, proofbound.AbsSumUpper(1, charge.Stretch), 2*placed.Grown), placed.Held)
	boundary, late, carried := placedBoundary(fp, placed, proofbound.AbsSumUpper(1, charge.Stretch))
	next.VertexBound, next.MeshBound, next.VolSymDiff = placed.VertexBound, placed.MeshBound, placed.VolSymDiff
	next.Summed = topo.NewSummedError(placed.SymDiffOf(fp.Summed.Beside(fp.VolSymDiff)), placed.VolSymDiff)
	next.Located = nil
	if replay == nil && !proofbound.IsNonFinite(fp.VolSymDiff) {
		// An exact rotation's float image is not delta's, so its record is not carried.
		if located := fp.LocatedVolume(); located != nil && exact == nil {
			next.Located, err = located.Image(budget, next.Verts, next.Tris, next.VolSymDiff, delta.Apply,
				func(b topo.Box) float64 { return topo.MapMiss(b, delta.Translation(), 2) },
				proofbound.AbsSumUpper(1, charge.Volume), new(big.Rat).SetFloat64(fp.VolSymDiff))
			if err != nil {
				return nil, err
			}
		}
	}
	next.SurfaceBound, next.SurfaceMesh = placedSurfaceBounds(fp, placed, proofbound.AbsSumUpper(1, charge.Stretch)), occupancy.Binding{}
	if next.SurfaceBound != nil {
		next.SurfaceMesh = occupancy.Bind(next.Verts, next.Tris)
	}
	next.Boundary, next.BoundaryMesh = 0, occupancy.Binding{}
	var slabs []meshbool.FacetSlab
	if !rebuilt {
		slabs = fp.carriedSlabs(placed.Verts, placed.Tris, placed.VertexBound, proofbound.AbsSumUpper(1, charge.Stretch),
			func(tri [3]int) float64 { return placedGrowth(fp, placed, tri) })
	}
	next.BindFacetSlabs(slabs)
	next.Flat = nil
	if exact == nil && replay == nil && !rebuilt {
		next.Flat = fp.placedFlat(placed, delta, proofbound.AbsSumUpper(1, charge.Stretch))
	}
	if carried && !rebuilt {
		next.BindBoundary(boundary)
	}
	if !rebuilt {
		next.BindLateBoundary(late)
	}
	// The occupancy record describes the unplaced leaves; Refine reads it only
	// before placement, so a placed copy drops it.
	next.Occupancy = nil
	// A global cap side moves with its solid; a local one reads regions of the unplaced operands, so it drops
	// (agent-docs/coplanar-contact-design.md §20.1).
	next.CapSides, next.CapSideLocals, next.CapSideMesh = nil, nil, occupancy.Binding{}
	if exact == nil && replay == nil && !rebuilt {
		if sides := fp.placedCapSides(delta); len(sides) != 0 {
			next.CapSides, next.CapSideMesh = sides, occupancy.Bind(next.Verts, next.Tris)
		}
	}
	// A float placement read from its live source records that source and the
	// delta it applied (agent-docs/interference-design.md §3.2). An exact
	// rotation or a bounded replay denotes another map, so it records none.
	next.PlacedSource, next.PlacedSourceMesh = nil, occupancy.Binding{}
	next.Unmoved = nil
	if exact == nil && replay == nil && !rebuilt {
		if rec := unmovedAfter(fp, composed); rec != nil {
			rec.Mesh = occupancy.Bind(next.Verts, next.Tris)
			next.Unmoved = rec
		}
	}
	// A rebuilt mesh no longer pairs facet for facet with the source.
	if rebuilt {
		next.ExactSourceVerts, next.ExactSourceTris = nil, nil
	}
	if exact == nil && replay == nil && !rebuilt {
		if rec := placementSource(fp, source, delta); rec != nil {
			next.PlacedSource, next.PlacedSourceMesh = rec, occupancy.Bind(next.Verts, next.Tris)
		}
	}
	next.AreaSlack = placed.AreaSlack
	if replay != nil {
		next.DPair, err = replaySourceDiameterUpper(ctx, next.Verts, next.MeshBound, replay)
		if err != nil {
			return nil, err
		}
	} else {
		next.DPair = SourceDiameterUpper(next.Verts, next.MeshBound)
	}
	// The held box says nothing about true boundary the mesh misses, so the
	// source diameter carries through the map's stretch. MeshBound covers the
	// held vertices' rounding at both ends of a pair.
	next.DPair = max(next.DPair, proofbound.AbsSumUpper(
		proofbound.ProductUpper(fp.DPair, proofbound.AbsSumUpper(1, charge.Stretch)),
		proofbound.ProductUpper(2, placed.MeshBound)))
	next.BindWide(fp.WideBound().Placed(proofbound.AbsSumUpper(1, charge.Stretch), placed.MeshBound))
	next.BindLateWide(fp.LateWideBound().Placed(proofbound.AbsSumUpper(1, charge.Stretch), placed.MeshBound))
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
		next.BindUnplacedReach(placedReach(reach, proofbound.AbsSumUpper(1, charge.Stretch), placed.MeshBound))
	}
	if proofbound.IsNonFinite(next.DPair) {
		return nil, fmt.Errorf("%w: the placed pair diameter has no finite proof", decaderr.ErrUnsupported)
	}
	if fp.PointPlane != nil && exact == nil {
		// PlaceMesh's MeshBound includes the held-coordinate rounding,
		// but does not stretch the previous source gap.
		// Add both terms; the possible double charge is conservative.
		next.PointPlaneCapDisplacement = proofbound.AbsSumUpper(
			proofbound.ProductUpper(fp.PointPlaneCapDisplacement,
				proofbound.AbsSumUpper(1, charge.Stretch)), placed.MeshBound)
	}
	if fp.PointPlane != nil && exact == nil {
		record := PointPlaneSimilarityRecord{Slice: fp.PointPlane}
		if fp.PointSimilarity != nil {
			record.Steps = append(record.Steps, fp.PointSimilarity.Steps...)
		}
		record.Steps = append(record.Steps, PointPlaneSimilarityStep{Motion: delta,
			MeshBound: next.MeshBound, CapDisplacement: next.PointPlaneCapDisplacement})
		next.PointSimilarity = &record
	}
	var body *topo.Body
	if replay != nil {
		audit, ok, aerr := facetproof.AuditFacetedMeshReplay(ctx, budget, next.Verts, next.Tris)
		if aerr != nil {
			return nil, aerr
		}
		if !ok {
			return nil, fmt.Errorf("%w: bounded placement audit refused", decaderr.ErrUnsupported)
		}
		v, vb, vr, ok, verr := facetproof.VolumeFromAuditReplay(ctx, budget, audit, next.VolSymDiff)
		if verr != nil {
			return nil, verr
		}
		if !ok {
			return nil, fmt.Errorf("%w: bounded placement volume refused", decaderr.ErrUnsupported)
		}
		volume := measurement.Measurement{Value: units.CubicMillimeters(v), Exactness: measurement.ExactnessOf(vb), Bound: units.CubicMillimeters(vb)}
		body, ok, err = BuildWithProofReplay(ctx, budget, env, next, audit, volume, vr, false)
		if err == nil && !ok {
			err = fmt.Errorf("%w: bounded placement body refused", decaderr.ErrUnsupported)
		}
	} else {
		var patchLabels []int
		if reusePatches {
			patchLabels = placedPatchLabels(source, next)
		}
		body, err = buildWithCarriers(ctx, env, next, nil, measurement.Measurement{}, nil, false, slabSources != nil, patchLabels, nil)
	}
	if err != nil {
		return nil, err
	}
	if replay == nil && exact == nil && source != nil {
		if err := placedMass(body, source, delta, charge); err != nil {
			return nil, err
		}
	}
	return body, nil
}

// withHeldCheck returns checks with c added, sharing no storage with checks. A
// nil c adds nothing.
func withHeldCheck(checks []*topo.HeldCheck, c *topo.HeldCheck) []*topo.HeldCheck {
	if c == nil {
		return checks
	}
	return append(slices.Clip(checks), c)
}

// Each published face represents one connected source patch. The immutable
// triangle and source arrays bind that partition to the placed facet ordinals.
func placedPatchLabels(source *topo.Body, placed Payload) []int {
	if source == nil {
		return nil
	}
	p, ok := source.ReadPayload().(Payload)
	n := len(placed.Tris)
	if !ok || n == 0 || len(p.Tris) != n || len(p.Src) != n || len(p.FaceOf) != n || len(placed.Src) != n ||
		&p.Tris[0] != &placed.Tris[0] || &p.Src[0] != &placed.Src[0] {
		return nil
	}
	return p.FaceOf
}

// placedBoundary carries BoundaryBound through a placement. A vertex bound β grows by the stretch times β plus the
// vertex's rounding. BoundaryBound is no larger than the largest β, so the largest growth covers its stretch, and once
// more the largest rounding. It reports false where the payload states none. LateBoundary, which need not be smaller, grows
// by the whole stretch.
func placedBoundary(fp Payload, placed facetproof.PlacedMesh, stretch float64) (float64, *meshbool.LateSurface, bool) {
	bound, late := fp.BoundaryBound(), fp.LateBoundaryOf()
	if bound >= fp.MeshBound && late == nil || len(placed.VertexBound) != len(fp.VertexBound) {
		return 0, nil, false
	}
	grow := 0.0
	for v, beta := range placed.VertexBound {
		if d := beta - fp.VertexBound[v]; d > 0 {
			grow = max(grow, math.Nextafter(d, math.Inf(1)))
		}
	}
	return proofbound.AbsSumUpper(bound, grow, grow), late.Moved(stretch, grow), bound < fp.MeshBound
}

// placedGrowth is the most that placed raised the vertex bound of a corner of tri. A corner's rounding is part of that. The
// float difference of the two bounds is stepped up one float so it stays above the true one.
func placedGrowth(fp Payload, placed facetproof.PlacedMesh, tri [3]int) float64 {
	grow := 0.0
	for _, v := range tri {
		if d := placed.VertexBound[v] - fp.VertexBound[v]; d > 0 {
			grow = max(grow, math.Nextafter(d, math.Inf(1)))
		}
	}
	return grow
}

// placedSurfaceBounds carries a refined payload's surface bounds σ(f) through one rigid placement that stretches a length
// by at most stretch (agent-docs/body-refine-design.md §6). σ(f) is a distance to the facet and not to its plane: the
// stretch scales it, and the rounding of the facet's corners moves no point of the facet by more than placedGrowth. A
// payload without proven surface bounds keeps none.
func placedSurfaceBounds(fp Payload, placed facetproof.PlacedMesh, stretch float64) []float64 {
	sigma := fp.SurfaceBounds()
	if sigma == nil || len(placed.Tris) != len(fp.Tris) || len(placed.VertexBound) != len(fp.VertexBound) {
		return nil
	}
	out := make([]float64, len(sigma))
	for t, tri := range placed.Tris {
		if tri != fp.Tris[t] {
			return nil
		}
		out[t] = proofbound.AbsSumUpper(proofbound.ProductUpper(sigma[t], stretch), placedGrowth(fp, placed, tri))
		if proofbound.IsNonFinite(out[t]) {
			return nil
		}
	}
	return out
}

// placedMass gives body, the image of source under delta, the volume, area and
// centroid source states, carried through the exact map, where they are tighter
// than the placed mesh's.
func placedMass(body, source *topo.Body, delta r3.Transform, charge massmoment.MapCharge) error {
	linear, err := massmoment.PlacementRotation(delta)
	if err != nil {
		return err
	}
	tr := delta.Translation()
	r, ok, err := heldmass.Mapped(heldmass.Of(source), linear,
		[3]*big.Rat{ratOfPointPlane(tr.X), ratOfPointPlane(tr.Y), ratOfPointPlane(tr.Z)}, proofbound.AbsSumUpper(1, charge.Stretch))
	if err != nil || !ok {
		return err
	}
	if err := heldmass.MappedArea(body, source, charge.Stretch); err != nil {
		return err
	}
	return heldmass.Tighter(body, r)
}

// ExactCopyMass gives body, the copy of source that denotes source's true solid
// under the exact rotation exact (PlacedWith), the volume, area and centroid source
// states, carried through that map, where they are tighter than the placed
// mesh's.
func ExactCopyMass(body, source *topo.Body, exact *exactrotation.Rotation) error {
	r, ok, err := heldmass.Mapped(heldmass.Of(source), exact.Linear(), exact.Translation(), 1)
	if err != nil || !ok {
		return err
	}
	if err := heldmass.MappedArea(body, source, 0); err != nil {
		return err
	}
	return heldmass.Tighter(body, r)
}
