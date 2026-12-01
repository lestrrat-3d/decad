package decad

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// MassProperties computes the uniform-density mass, centre and centroidal inertia of the region the closed mesh
// encloses: the exact sums of signed tetrahedra about the bounds centre, so each reading carries only the rounding of
// its float. Where the mesh crosses itself the sums count a region covered twice twice, as Volume does. density must
// have kind units.Density and be positive and finite. A mesh that is not closed, is inverted or encloses no positive
// volume is ErrNotSolid. A nil context or mesh is ErrDegenerate.
//
// MassProperties reads the private vertices, triangles, report, bounds and exact signed volume of m, which only this
// package holds, passes them to massmoment.HeldMeshIntervals and publishes through massmoment.PublishMeshIntervals.
// It keeps the density-free intervals of its first success in m's private cache
// (agent-docs/mesh-import-design.md §15).
func (m *MeshBody) MassProperties(ctx context.Context, density units.Value) (MassProperties, error) {
	if ctx == nil || m == nil {
		return MassProperties{}, fmt.Errorf(`%w: mesh mass properties need a mesh body and a context`, ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return MassProperties{}, err
	}
	if err := massmoment.CheckDensity(density); err != nil {
		return MassProperties{}, err
	}
	if !m.report.Closed {
		return MassProperties{}, fmt.Errorf(`%w: the mesh is not closed and consistently wound`, ErrNotSolid)
	}
	if m.report.Inverted {
		return MassProperties{}, fmt.Errorf(`%w: the mesh is wound inside out`, ErrNotSolid)
	}
	if m.signed.Sign() <= 0 {
		return MassProperties{}, fmt.Errorf(`%w: the mesh encloses no positive volume`, ErrNotSolid)
	}
	intervals, err := m.meshMassIntervals(ctx)
	if err != nil {
		return MassProperties{}, err
	}
	return massPropertiesFromReadings(massmoment.PublishMeshIntervals(ctx, intervals, density))
}

// meshMassIntervals returns the cached density-free moment intervals, integrating them on the first call that
// succeeds. A failed integration, a canceled context included, is not stored, so a later call integrates again. The
// integration runs outside the lock, so one caller's slow or canceled context never holds up another. It reads
// m.box, m.vertices and m.triangles, which only this package holds, passes them to massmoment.HeldMeshIntervals, and
// keeps the result in m.massIntervals under m.massMu.
func (m *MeshBody) meshMassIntervals(ctx context.Context) (massmoment.MeshIntervals, error) {
	m.massMu.Lock()
	cached := m.massIntervals
	m.massMu.Unlock()
	if cached != nil {
		return *cached, nil
	}
	lo, hi := m.box.Min, m.box.Max
	// The moments are exact about any float anchor. The conversions keep each halving a separate rounding, so no
	// platform fuses the sum and every platform integrates about the same anchor.
	anchor := r3.Vec{
		X: float64(0.5*lo.X) + float64(0.5*hi.X),
		Y: float64(0.5*lo.Y) + float64(0.5*hi.Y),
		Z: float64(0.5*lo.Z) + float64(0.5*hi.Z),
	}
	intervals, err := massmoment.HeldMeshIntervals(ctx,
		massmoment.MeshBounds{Min: lo, Max: hi, Bound: units.Millimeters(0)}, anchor, m.vertices, m.triangles, 0)
	if err != nil {
		return massmoment.MeshIntervals{}, err
	}
	m.massMu.Lock()
	defer m.massMu.Unlock()
	if m.massIntervals == nil {
		m.massIntervals = &intervals
	}
	return *m.massIntervals, nil
}
