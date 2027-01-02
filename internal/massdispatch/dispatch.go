package massdispatch

import (
	"context"
	"errors"
	"fmt"
	"math"

	pairbox "github.com/lestrrat-3d/decad/internal/pair/box"
	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/contactround"
	"github.com/lestrrat-3d/decad/internal/crossprism"
	"github.com/lestrrat-3d/decad/internal/cupwall"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/draftrecord"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/flatshaft"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/pipejoin"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/tessaudit"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/verifiedmesh"
	"github.com/lestrrat-3d/units"
)

func Properties(ctx context.Context, mesher verifiedmesh.Mesher, b *topo.Body, density units.Value) (massmoment.MassReadings, error) {
	if b == nil {
		return massmoment.MassReadings{}, fmt.Errorf("%w: nil body", decaderr.ErrDegenerate)
	}
	if err := massmoment.CheckDensity(density); err != nil {
		return massmoment.MassReadings{}, err
	}
	if !b.Solid || b.Kind != topo.BodySolid {
		return massmoment.MassReadings{}, decaderr.ErrNotSolid
	}
	if b.Payload == nil {
		return massmoment.MassReadings{}, fmt.Errorf("%w: body has no evaluator payload", decaderr.ErrUnsupported)
	}
	if faceted, ok := b.Payload.(facetedrecord.Payload); ok {
		result, fresh, err := containedCutMassProperties(ctx, mesher, b, faceted, density)
		if err != nil {
			return massmoment.MassReadings{}, err
		}
		if fresh != nil {
			b.MassReading.Store(fresh)
		}
		return result, nil
	}
	if err := ctx.Err(); err != nil {
		return massmoment.MassReadings{}, err
	}
	if readings, ok := heldReadings(b, density); ok {
		return readings, nil
	}
	if _, apart := b.Payload.(apartrecord.Payload); apart {
		result, err := apartProperties(ctx, mesher, b, density)
		if err != nil {
			return massmoment.MassReadings{}, err
		}
		holdReadings(b, density, result)
		return result, nil
	}
	result, err := recordProperties(ctx, b, density)
	if errors.Is(err, errMeshReads) {
		if err := ctx.Err(); err != nil {
			return massmoment.MassReadings{}, err
		}
		return verifiedMeshMassProperties(ctx, mesher, b, density)
	}
	if err != nil {
		return massmoment.MassReadings{}, err
	}
	holdReadings(b, density, result)
	return result, nil
}

// apartProperties reads solids kept apart from their mesh and from their records, and takes each value from the one that
// bounds it closer. The records' centre is the body's published one, which carries each solid's rounding, so the mesh of
// flat-faced solids can bound a centre closer. Where one of the two refuses, the other answers.
func apartProperties(ctx context.Context, mesher verifiedmesh.Mesher, b *topo.Body, density units.Value) (massmoment.MassReadings, error) {
	mesh, meshErr := verifiedMeshMassProperties(ctx, mesher, b, density)
	if err := ctx.Err(); err != nil {
		return massmoment.MassReadings{}, err
	}
	records, err := recordProperties(ctx, b, density)
	if err != nil {
		return mesh, meshErr
	}
	result := records
	if meshErr == nil {
		mesh.Mass = closer(mesh.Mass, records.Mass)
		if records.Center.Bound.Base() < mesh.Center.Bound.Base() {
			mesh.Center = records.Center
		}
		mesh.Tensor = closerTensor(mesh.Tensor, records.Tensor)
		result = mesh
	}
	return result, nil
}

// closerTensor takes each inertia entry from the reading that bounds it closer, where the entries so chosen still prove
// the whole tensor positive definite. A closer entry can sit off the other's centre, so the choice can lose that proof,
// and mesh, which carries it, is then kept whole.
func closerTensor(mesh, records [6]measurement.Measurement) [6]measurement.Measurement {
	mixed := mesh
	for i := range mixed {
		mixed[i] = closer(mixed[i], records[i])
	}
	if !massmoment.TensorProved(mixed) {
		return mesh
	}
	return mixed
}

// closer is the reading with the smaller bound, and a where neither is closer.
func closer(a, b measurement.Measurement) measurement.Measurement {
	if b.Bound.Base() < a.Bound.Base() {
		return b
	}
	return a
}

// errMeshReads says that no exact route answers for a body and its verified mesh has to
// (agent-docs/multibody-dynamics-design.md §8.5). It never leaves this package.
var errMeshReads = errors.New("massdispatch: the verified mesh reads this body")

// recordProperties integrates b's own record. It returns errMeshReads where b's record has no exact route, or that route
// refuses with decaderr.ErrUnsupported and the mesh may still answer.
func recordProperties(ctx context.Context, b *topo.Body, density units.Value) (massmoment.MassReadings, error) {
	// A record with a part that this package does not know goes to the mesh, which reads the whole solid.
	if !recordGuard.admits(b.Payload) {
		return massmoment.MassReadings{}, errMeshReads
	}
	if radius, ok := contactround.BallRadius(b); ok {
		charge, err := placementCharge(b.Payload.Transform())
		if err != nil {
			return massmoment.MassReadings{}, err
		}
		return massmoment.SourceSphere(ctx, radius, b.Centroid, density, charge)
	}
	if cylinder, ok := contactround.RevolvedCylinderAtPose(b, r3.Identity()); ok {
		return massmoment.SourceCylinder(ctx, cylinder.Axis, cylinder.Box.Lo, cylinder.Box.Hi,
			b.Centroid, density)
	}
	if prism, ok := b.Payload.(prismrecord.Payload); ok {
		return prismProperties(ctx, b, prism, density)
	}
	if revolve, ok := b.Payload.(revolveplan.Payload); ok {
		return unitReadings(ctx, b, density, func() (massmoment.UnitInertia, error) {
			return massmoment.RevolveUnitInertia(ctx, revolve.MassRecord())
		})
	}
	if parts, ok := compositeOf(b.Payload); ok {
		return unitReadings(ctx, b, density, func() (massmoment.UnitInertia, error) {
			return massmoment.CompositeUnitInertia(ctx, parts, b.Centroid.Value)
		})
	}
	if shaft, ok := boredOf(b.Payload); ok {
		return unitReadings(ctx, b, density, func() (massmoment.UnitInertia, error) {
			return shaft.UnitInertia(ctx, b.Centroid.Value)
		})
	}
	if crossed, ok := b.Payload.(crossprism.Payload); ok {
		return unitReadings(ctx, b, density, func() (massmoment.UnitInertia, error) {
			return crossed.UnitInertia(ctx, b.Centroid.Value)
		})
	}
	if shaft, ok := b.Payload.(flatshaft.Payload); ok {
		return unitReadings(ctx, b, density, func() (massmoment.UnitInertia, error) {
			return shaft.UnitInertia(ctx, b.Centroid.Value)
		})
	}
	if faces, ok := b.Payload.(breprecord.Payload); ok {
		if shell, ok := faces.ProvenShell(); ok {
			return unitReadings(ctx, b, density, func() (massmoment.UnitInertia, error) {
				linear, err := massmoment.PlaneMap(shell.Frame, faces.Xform)
				if err != nil {
					return massmoment.UnitInertia{}, err
				}
				return massmoment.UnitInertiaOf(shell.Shell.Moments(), linear)
			})
		}
		if record, ok := facesOf(faces); ok {
			return unitReadings(ctx, b, density, func() (massmoment.UnitInertia, error) {
				return record.UnitInertia(ctx, b.Centroid.Value)
			})
		}
	}
	if chamfered, ok := b.Payload.(capblend.Payload); ok {
		if record, ok := blendedPrismOf(chamfered); ok {
			return unitReadings(ctx, b, density, func() (massmoment.UnitInertia, error) {
				return record.UnitInertia(ctx, b.Centroid.Value)
			})
		}
	}
	if draft, ok := b.Payload.(draftrecord.Payload); ok {
		if record, ok := taperedOf(draft); ok {
			return orMeshReads(record.Properties(ctx, b.Centroid, density))
		}
	}
	if sweep, ok := b.Payload.(sweeprecord.Payload); ok && sweep.Off == (sweeprecord.OffPath{}) {
		return orMeshReads(massmoment.SweepProperties(ctx, sweep.MassRecord(), b.Centroid, density))
	}
	if pipe, ok := b.Payload.(pipejoin.Payload); ok && pipe.Wall == 0 {
		return orMeshReads(massmoment.SweepProperties(ctx, pipe.MassRecord(), b.Centroid, density))
	}
	if cup, ok := b.Payload.(cupwall.Payload); ok {
		outer, cavity := cup.View().MassRecords()
		return orMeshReads(massmoment.CupProperties(ctx, outer, cavity, b.Centroid, density))
	}
	return massmoment.MassReadings{}, errMeshReads
}

// BoredProperties is Properties read from b's exact faces, where b is a shaft or a pipe with round bores, or a turned shaft
// with flats, whose record states the whole solid. It builds no mesh, and ok is false for every other body.
func BoredProperties(ctx context.Context, b *topo.Body, density units.Value) (result massmoment.MassReadings, ok bool, err error) {
	_, ok = boredOf(b.ReadPayload())
	if _, flats := b.ReadPayload().(flatshaft.Payload); !ok && !flats || !recordGuard.admits(b.ReadPayload()) {
		return massmoment.MassReadings{}, false, nil
	}
	if err := massmoment.CheckDensity(density); err != nil {
		return massmoment.MassReadings{}, true, err
	}
	if err := ctx.Err(); err != nil {
		return massmoment.MassReadings{}, true, err
	}
	if readings, ok := heldReadings(b, density); ok {
		return readings, true, nil
	}
	result, err = recordProperties(ctx, b, density)
	if errors.Is(err, errMeshReads) {
		return massmoment.MassReadings{}, false, ctx.Err()
	}
	if err == nil {
		holdReadings(b, density, result)
	}
	return result, true, err
}

// boredOf is the record of a shaft or a pipe with round bores.
func boredOf(payload any) (boredshaft.Payload, bool) {
	switch p := payload.(type) {
	case boredshaft.Payload:
		return p, true
	case boredshaft.Drilled:
		return p.Payload, true
	}
	return boredshaft.Payload{}, false
}

// prismProperties integrates a straight prism.
func prismProperties(ctx context.Context, b *topo.Body, pp prismrecord.Payload, density units.Value) (massmoment.MassReadings, error) {
	if pp.SurfaceResult {
		return massmoment.MassReadings{}, fmt.Errorf("%w: certified volume moments are unavailable for this solid", decaderr.ErrUnsupported)
	}
	basis := pp.Xform.Basis()
	if pp.SectionDelta != 0 || pp.Z0Delta != 0 || pp.Z1Delta != 0 ||
		!pairbox.CardinalBasis(pp.Frame.U(), pp.Frame.V(), pp.Frame.N()) ||
		!pairbox.CardinalBasis(basis.EX, basis.EY, basis.EZ) {
		return massmoment.GeneralPrismProperties(ctx, pp.MassRecord(), b.Centroid, density)
	}
	if !pairbox.RectangularProfile(pp.Profile) {
		return massmoment.CardinalPrismProperties(ctx, pp.MassRecord(), b.Centroid, density)
	}

	// The recorded rectangle and levels are the source solid. Translation does
	// not change its centroidal inertia, and a signed-permutation basis only
	// reorders its three dimensions. Work in exact dyadics until division by 12.
	return massmoment.CardinalBoxProperties(ctx, pp.MassRecord(), b.Centroid, density)
}

// unitReadings weighs the inertia b keeps at density one, or the one integrate returns, which b keeps once it answered.
func unitReadings(ctx context.Context, b *topo.Body, density units.Value, integrate func() (massmoment.UnitInertia, error)) (massmoment.MassReadings, error) {
	unit, held := heldUnit(b)
	if !held {
		var err error
		if unit, err = integrate(); err != nil {
			return orMeshReads(massmoment.MassReadings{}, err)
		}
	}
	result, err := orMeshReads(unit.Properties(ctx, b.Centroid, density))
	if err == nil && !held {
		holdUnit(b, unit)
	}
	return result, err
}

// placementCharge is what a placement owes for its departure from an exact rotation. The identity owes nothing.
func placementCharge(placement r3.Transform) (massmoment.MapCharge, error) {
	if placement.Basis() == r3.Identity().Basis() {
		return massmoment.MapCharge{}, nil
	}
	linear, err := massmoment.PlacementRotation(placement)
	if err != nil {
		return massmoment.MapCharge{}, err
	}
	return massmoment.MapChargeOf(linear)
}

// orMeshReads keeps an analytic arm's answer unless that arm refused with decaderr.ErrUnsupported.
func orMeshReads(result massmoment.MassReadings, err error) (massmoment.MassReadings, error) {
	if errors.Is(err, decaderr.ErrUnsupported) {
		return result, errMeshReads
	}
	return result, err
}

// This file owns the mass properties read off an audited triangle set whose
// occupied volume differs from the denoted solid by a certified E
// (agent-docs/multibody-dynamics-design.md Part M §2.2, agent-docs/multibody-dynamics-design.md §8.3-§8.5):
//
//   - internal/massmoment integrates exact signed tetrahedra and widens their
//     moments by E, R_i·E and R_i·R_j·E;
//   - internal/massmoment rounds those intervals into public readings;
//   - verifiedMeshMassProperties, the VerifyAll tolerance ladder. It is the
//     path every solid without an analytic arm takes: a loft or an exact
//     stitched solid restates its own held triangles at any tolerance, so it
//     settles at the first step, and a curved payload refines until its tensor
//     interval proves positive or its own tessellation refuses the next step.
//     A revolve mesh reaches k = 10 at most: its facet-contact audit refuses a
//     finer mesh at the fixed facet-pair ceiling.

// meshLadderFirst and meshLadderLast are §8.5's ladder: tol_k = diameter·2^-k
// for k = meshLadderFirst … meshLadderLast.
const (
	meshLadderFirst = 8
	meshLadderLast  = 14
)

// fineRimsKey marks a context whose mass reading is of a body that stands for a mesh Boolean.
type fineRimsKey struct{}

// ForMeshResult is ctx for the mass reading of a body of exact faces that keeps the recipe of the ordinary mesh Boolean.
func ForMeshResult(ctx context.Context) context.Context {
	return context.WithValue(ctx, fineRimsKey{}, true)
}

// errMassIntervalUnproved marks a held-mesh reading whose volume or tensor
// interval does not prove positive. A finer mesh may prove it, so the ladder
// continues on it and on nothing else.
var errMassIntervalUnproved = massmoment.ErrMeshIntervalUnproved

// provenMesh is b's mesh at VerifyAll for a mass reading. The reading certifies
// the occupied volume of b's held mesh, so it needs every check b rests on
// answered with a pass (topo.RequireHeldChecksPassed). It runs none of them: while one
// is unrun it refuses, and it returns the error of one that failed.
func provenMesh(ctx context.Context, mesher verifiedmesh.Mesher, b *topo.Body, tol float64) (*topo.Mesh, error) {
	if err := topo.RequireHeldChecksPassed(ctx, b); err != nil {
		return nil, err
	}
	return mesher.VerifyAll(ctx, b, tol)
}

// verifiedMeshMassProperties is agent-docs/multibody-dynamics-design.md §8.5's
// ladder for a solid with no analytic arm: tessellate at VerifyAll with
// tol_k = diameter·2^-k, diameter the body box's diagonal, and return the
// first reading whose volume and tensor intervals prove positive. A
// tessellation refusal, a mesh that carries no occupied-volume proof, or a
// failed embedding audit ends the ladder at once: a finer mesh of the same
// payload is refused, or carries no proof, the same way.
//
// The body keeps the intervals of the step that answered (heldIntervals), and a
// later call only applies its density to them. They are kept only where every
// coarser step fails for every density.
func verifiedMeshMassProperties(ctx context.Context, mesher verifiedmesh.Mesher, b *topo.Body, density units.Value) (massmoment.MassReadings, error) {
	diameter := b.Bounds.Max.Sub(b.Bounds.Min).Len()
	if proofbound.IsNonFinite(diameter) || diameter <= 0 {
		return massmoment.MassReadings{}, fmt.Errorf("%w: mesh mass has no finite positive diameter", decaderr.ErrUnsupported)
	}
	// A BRep that stands for a mesh Boolean and whose blended rims only a mesh reads is meshed as finely as the ladder
	// goes first: that Boolean is that fine, and a coarser mesh states far wider readings than its mesh does. Where the
	// fine mesh is refused, the ladder runs as for any other body.
	fine := ctx.Value(fineRimsKey{}) != nil && RimsReadMesh(b)
	key := intervalKey{bounds: b.Bounds}
	if intervals, ok := heldIntervals(b, key); ok {
		if err := topo.RequireHeldChecksPassed(ctx, b); err != nil {
			return massmoment.MassReadings{}, err
		}
		if result, err := massmoment.PublishMeshIntervals(ctx, intervals, density); !errors.Is(err, errMassIntervalUnproved) {
			if err != nil || !fine {
				return result, err
			}
			return closerFromBody(b, density, result)
		}
	}
	if fine {
		intervals, err := meshIntervalsAt(ctx, mesher, b, math.Ldexp(diameter, -meshLadderLast))
		if err == nil {
			result, unproved := massmoment.PublishMeshIntervals(ctx, intervals, density)
			if unproved == nil {
				holdIntervals(b, key, intervals)
				return closerFromBody(b, density, result)
			}
		}
		if ctxErr := ctx.Err(); ctxErr != nil {
			return massmoment.MassReadings{}, ctxErr
		}
	}
	keep := true
	for k := meshLadderFirst; k <= meshLadderLast; k++ {
		intervals, err := meshIntervalsAt(ctx, mesher, b, math.Ldexp(diameter, -k))
		if err == nil {
			result, unproved := massmoment.PublishMeshIntervals(ctx, intervals, density)
			if unproved == nil {
				if keep {
					holdIntervals(b, key, intervals)
				}
				return result, nil
			}
			keep, err = false, unproved
		}
		if !errors.Is(err, errMassIntervalUnproved) {
			return massmoment.MassReadings{}, err
		}
	}
	return massmoment.MassReadings{}, fmt.Errorf("%w: tolerance ladder exhausted at diameter·2^-%d", errMassIntervalUnproved, meshLadderLast)
}

// closerFromBody takes the mass and the centre from b's own volume and centroid where those bound them closer than the
// mesh reading result does. A BRep with blended rims states both from its exact faces.
func closerFromBody(b *topo.Body, density units.Value, result massmoment.MassReadings) (massmoment.MassReadings, error) {
	mass, err := massmoment.MassOfVolume(b.Volume, density)
	if err != nil {
		return massmoment.MassReadings{}, err
	}
	result.Mass = closer(result.Mass, mass)
	if b.Centroid.Bound.Base() < result.Center.Bound.Base() {
		result.Center = b.Centroid
	}
	return result, nil
}

// meshIntervalsAt is one step of the ladder at chord tolerance tol
// (millimetres). The VerifyAll mesh's closure, orientation and vertex-link
// audits run again on its triangles here, as does the exact facet-crossing
// audit unless the tessellation itself ran its payload's facet-contact audit
// and reported the boundary verified.
func meshIntervalsAt(ctx context.Context, mesher verifiedmesh.Mesher, b *topo.Body, tol float64) (massmoment.MeshIntervals, error) {
	mesh, err := provenMesh(ctx, mesher, b, tol)
	if err != nil {
		return massmoment.MeshIntervals{}, err
	}
	if !mesh.BoundaryOK || !mesh.SymDiffOK {
		return massmoment.MeshIntervals{}, fmt.Errorf("%w: the body's mesh carries no occupied-volume proof", decaderr.ErrUnsupported)
	}
	if err := massmoment.AuditMesh(ctx, mesh.Vertices, mesh.Triangles, tessaudit.AuditsFacetContact(b.Payload)); err != nil {
		return massmoment.MeshIntervals{}, err
	}
	anchor := b.Bounds.Min.Add(b.Bounds.Max).Scale(.5)
	return massmoment.HeldMeshIntervals(ctx, meshBounds(b), anchor, mesh.Vertices, mesh.Triangles, mesh.VolSymDiff)
}

func meshBounds(b *topo.Body) massmoment.MeshBounds {
	return massmoment.MeshBounds{Min: b.Bounds.Min, Max: b.Bounds.Max, Bound: b.Bounds.Bound}
}

// facetedMassProperties integrates an audited Boolean mesh and widens its
// volume moments by the payload's certified occupied-volume difference
// (mass_properties.go). It reads the payload's own held triangles and
// certificate, and admits them only when the VerifyAll mesh restating them
// publishes the same certificate. Where it integrated them, it also returns the
// intervals for the body to keep once the whole call has succeeded; a later
// call only applies its density to them (heldIntervals).
func facetedMassProperties(ctx context.Context, mesher verifiedmesh.Mesher, b *topo.Body, pp facetedrecord.Payload, density units.Value) (massmoment.MassReadings, *held, error) {
	if len(pp.Verts) == 0 || len(pp.Tris) == 0 || proofbound.IsNonFinite(pp.MeshBound) || pp.MeshBound < 0 ||
		proofbound.IsNonFinite(pp.VolSymDiff) || pp.VolSymDiff < 0 {
		return massmoment.MassReadings{}, nil, fmt.Errorf("%w: faceted mass has no finite occupied-volume certificate", decaderr.ErrUnsupported)
	}
	key := intervalKey{bounds: b.Bounds, verts: &pp.Verts[0], tris: &pp.Tris[0],
		counts: [2]int{len(pp.Verts), len(pp.Tris)}, meshBound: pp.MeshBound, volSymDiff: pp.VolSymDiff}
	if intervals, ok := heldIntervals(b, key); ok {
		if err := topo.RequireHeldChecksPassed(ctx, b); err != nil {
			return massmoment.MassReadings{}, nil, err
		}
		result, err := massmoment.PublishMeshIntervals(ctx, intervals, density)
		return result, nil, err
	}
	mesh, err := provenMesh(ctx, mesher, b, math.Max(1, pp.MeshBound))
	if err != nil {
		return massmoment.MassReadings{}, nil, err
	}
	if !mesh.BoundaryOK || !mesh.SymDiffOK ||
		mesh.VolSymDiff != pp.VolSymDiff || mesh.Bound != pp.MeshBound {
		return massmoment.MassReadings{}, nil, fmt.Errorf("%w: faceted mass has no matching verified mesh certificate", decaderr.ErrUnsupported)
	}
	if err := massmoment.AuditMesh(ctx, pp.Verts, pp.Tris, pp.ContactAudited); err != nil {
		return massmoment.MassReadings{}, nil, err
	}
	// Anchor at a held corner before summing tetrahedra.
	intervals, err := massmoment.HeldMeshIntervals(ctx, meshBounds(b), pp.Verts[0], pp.Verts, pp.Tris, pp.VolSymDiff)
	if err != nil {
		return massmoment.MassReadings{}, nil, err
	}
	result, err := massmoment.PublishMeshIntervals(ctx, intervals, density)
	if err != nil {
		return massmoment.MassReadings{}, nil, err
	}
	return result, &held{key: key, intervals: &intervals}, nil
}
