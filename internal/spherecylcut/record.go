package spherecylcut

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Record holds the authenticated graph, its fitted charts and the native
// certificates. It is immutable and independent of public Cut topology.
type Record struct {
	source  source
	charts  charts
	degree  int
	bound   float64
	areas   faceAreas
	lengths [4]intervaljet.Interval
	mesh    Mesh
}

// TryBuild certifies the native graph beside a completed faceted Cut. Its
// arguments are the original Cut operands and the result of that same call.
func TryBuild(ctx context.Context, cylinder, sphere, cut *topo.Body) (Record, bool, error) {
	work := &freeform.FreeformWork{Limit: freeform.SpanWorkCeiling}
	rec, ok, err := prepare(ctx, work, cylinder, sphere, cut)
	if err != nil || !ok {
		return Record{}, false, err
	}
	grid := freeform.PolarPatchGrid{Angular: 4, Radial: 3, Axial: 2}
	chord := rec.source.intervals().radius.Hi
	local, err := rec.tessellateLocal(ctx, work, chord, grid, maxMeshTriangles)
	if err != nil {
		return Record{}, false, err
	}
	rec.mesh, err = rec.meshInSourceFrame(ctx, local)
	if err != nil {
		return Record{}, false, err
	}
	return rec, true, nil
}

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
	return Record{
		source: s, charts: charts, degree: 2 * (len(fit.control) - 1), bound: fit.bound,
		areas: areas, lengths: lengths,
	}, true, nil
}

// Degree is the maximum degree in either parameter of the native charts.
func (r Record) Degree() int { return r.degree }

// Bound is the outward two-sided fit allowance in millimetres.
func (r Record) Bound() float64 { return r.bound }

// Charts returns the local cap, wall and shared rim nets in quarter order.
func (r Record) Charts() (caps, walls [4]freeform.RationalPatch, rims [4]freeform.RationalSpan) {
	return r.charts.caps, r.charts.walls, r.charts.rims
}

// Frame returns the exact origin and signed axes of the native charts.
func (r Record) Frame() (r3.Vec, [3]r3.Vec) {
	origin, _ := exactPoint(r.source.origin)
	return origin, r.source.axis
}

// FaceAreas encloses the denoted cap, wall and floor areas in square millimetres.
func (r Record) FaceAreas() [3]Reading {
	return [3]Reading{r.areas.cap, r.areas.wall, r.areas.floor}
}

// RimLengths encloses the exact intersection's quarter lengths in millimetres.
func (r Record) RimLengths() [4]Reading {
	var lengths [4]Reading
	for i, rim := range r.lengths {
		lengths[i] = readInterval(rim)
	}
	return lengths
}
