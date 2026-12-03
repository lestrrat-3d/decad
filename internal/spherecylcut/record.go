package spherecylcut

import (
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/polynomial"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// Record retains exact fitted charts alongside the authenticated graph they
// approximate. All controls and source data are immutable.
type Record struct {
	source    source
	charts    charts
	bound     float64
	areas     faceAreas
	lengths   [4]intervaljet.Interval
	volume    measurement.Measurement
	centroid  measurement.VecMeasurement
	box       measurement.Box
	upstream  [3][]provenance.Ref
	mesh      freeform.PolarPatchMesh
	grid      freeform.PolarPatchGrid
	placement placement
}

// prepare certifies the whole-disk graph and constructs its homogeneous charts
// after the ordinary faceted operation has produced a comparison witness.
func prepare(ctx context.Context, work *freeform.FreeformWork, cylinder, sphere, cut *topo.Body) (Record, bool, error) {
	witness, ok := cut.Payload.(facetedrecord.Payload)
	if !ok {
		return Record{}, false, nil
	}
	s, ok := recognize(cylinder, sphere)
	if !ok {
		return Record{}, false, nil
	}
	if err := fitCharge(ctx, work, 48, s.width()); err != nil {
		return Record{}, false, err
	}
	fit, err := fitRoot(ctx, work, s, witness.MeshBound)
	if err != nil {
		return Record{}, false, err
	}
	charts, err := buildCharts(ctx, work, s, fit)
	if err != nil {
		return Record{}, false, err
	}
	graph := s.intervals()
	areas, err := graph.faceAreas(ctx, work, witness.AreaSlack)
	if err != nil {
		return Record{}, false, err
	}
	lengths, err := graph.exactRimLengths(ctx, work)
	if err != nil {
		return Record{}, false, err
	}
	// The comparison proves the volume, centroid and extent for the same
	// denoted Cut. Those readings need no allowance for a change of carrier.
	return Record{
		source: s, charts: charts, bound: fit.bound,
		areas: areas, lengths: lengths, volume: cut.Volume, centroid: cut.Centroid, box: cut.Bounds,
		upstream: sourceOrigins(s, cylinder, sphere),
	}, true, nil
}

// TryBuild publishes a compact body only after certifying a mesh from its own charts.
// The comparison witness remains the caller's fallback for refused trials.
func TryBuild(ctx context.Context, env topo.Env, cylinder, sphere, witness *topo.Body) (*topo.Body, bool, error) {
	work := &freeform.FreeformWork{Limit: freeform.SpanWorkCeiling}
	rec, ok, err := prepare(ctx, work, cylinder, sphere, witness)
	if err != nil || !ok {
		return nil, false, err
	}
	rec.grid = freeform.PolarPatchGrid{Angular: 4, Radial: 3, Axial: 2}
	chord := rec.source.intervals().radius.Hi
	rec.mesh, err = rec.tessellateLocal(ctx, work, chord, rec.grid, maxMeshTriangles)
	if err != nil {
		return nil, false, err
	}
	body, err := rec.build(ctx, env, work)
	if err != nil {
		return nil, false, err
	}
	if _, err := rec.meshForBody(ctx, body, rec.mesh, rec.grid); err != nil {
		return nil, false, err
	}
	return body, true, nil
}

func sourceOrigins(s source, cylinder, sphere *topo.Body) [3][]provenance.Ref {
	var origins [3][]provenance.Ref
	floor := s.point([3]*big.Rat{new(big.Rat), new(big.Rat), s.bottom})
	for _, f := range topobuild.Faces(cylinder) {
		switch face := f.Surface.(type) {
		case surfacegeom.Cylinder:
			origins[wallFace] = slices.Clone(f.Origins)
		case surfacegeom.Plane:
			p := face.Frame.Origin()
			for axis, sign := range [3]float64{s.axis[2].X, s.axis[2].Y, s.axis[2].Z} {
				v := [3]float64{p.X, p.Y, p.Z}[axis]
				if sign != 0 && polynomial.MustRatOf(v).Cmp(floor[axis]) == 0 {
					origins[floorFace] = slices.Clone(f.Origins)
				}
			}
		}
	}
	origins[capFace] = slices.Clone(topobuild.Faces(sphere)[0].Origins)
	return origins
}

// MeshFloor is the bound of the checked mesh the ordinary Boolean operand
// path restates. Tessellate can also prove a finer grid on request.
func (r Record) MeshFloor() float64 { return r.mesh.Bound }

// Refine checks a finer mesh and leaves it as the held Boolean operand.
// The source chart, fit and exact measurements are the same.
func (r Record) Refine(ctx context.Context, env topo.Env, target float64) (*topo.Body, error) {
	work := &freeform.FreeformWork{Limit: freeform.SpanWorkCeiling}
	if r.mesh.Bound > target {
		grid := freeform.PolarPatchGrid{Angular: 4, Radial: 4, Axial: 2}
		mesh, err := r.tessellateLocal(ctx, work, target, grid, maxMeshTriangles)
		if err != nil {
			return nil, err
		}
		r.mesh, r.grid = mesh, grid
	}
	body, err := r.build(ctx, env, work)
	if err != nil {
		return nil, err
	}
	if _, err := r.meshForBody(ctx, body, r.mesh, r.grid); err != nil {
		return nil, err
	}
	return body, nil
}

// FloorDiameter bounds the body diameter below using opposite points of its
// denoted bottom disk. It gives Verify a tolerance scale for this payload.
func (r Record) FloorDiameter() float64 {
	return proofbound.RatFloatDown(new(big.Rat).Mul(r.source.radius, big.NewRat(2, 1)))
}
