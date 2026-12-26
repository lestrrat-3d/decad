package massdispatch

import (
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// held is what a body keeps of a mass reading that succeeded (topo.Body.MassReading): the answer of its own record for one
// density, with the inertia at density one where the record's route has it, or the moments of its mesh before any density
// is applied. It is never written after it is stored. A failed or
// canceled call keeps nothing, and a placed copy starts with nothing.
type held struct {
	density   units.Value
	readings  *massmoment.MassReadings
	unit      *massmoment.UnitInertia
	key       intervalKey
	intervals *massmoment.MeshIntervals
}

// intervalKey names what a set of kept intervals was integrated from. The tolerance ladder has no mesh of its own to name:
// its meshes follow from the body's payload, which does not change after the body is built.
type intervalKey struct {
	bounds                measurement.Box
	verts                 *r3.Vec
	tris                  *[3]int
	counts                [2]int
	meshBound, volSymDiff float64
}

// heldReadings is the answer b's own record gave for exactly this density, in number and unit.
func heldReadings(b *topo.Body, density units.Value) (massmoment.MassReadings, bool) {
	kept, ok := b.MassReading.Load().(*held)
	if !ok || kept.readings == nil || kept.density != density {
		return massmoment.MassReadings{}, false
	}
	return *kept.readings, true
}

func holdReadings(b *topo.Body, density units.Value, readings massmoment.MassReadings) {
	next := &held{density: density, readings: &readings}
	if kept, ok := b.MassReading.Load().(*held); ok {
		next.unit = kept.unit
	}
	b.MassReading.Store(next)
}

// heldUnit is the inertia b's own record gave at density one.
func heldUnit(b *topo.Body) (massmoment.UnitInertia, bool) {
	kept, ok := b.MassReading.Load().(*held)
	if !ok || kept.unit == nil {
		return massmoment.UnitInertia{}, false
	}
	return *kept.unit, true
}

func holdUnit(b *topo.Body, unit massmoment.UnitInertia) {
	b.MassReading.Store(&held{unit: &unit})
}

func heldIntervals(b *topo.Body, key intervalKey) (massmoment.MeshIntervals, bool) {
	kept, ok := b.MassReading.Load().(*held)
	if !ok || kept.intervals == nil || kept.key != key {
		return massmoment.MeshIntervals{}, false
	}
	return *kept.intervals, true
}

func holdIntervals(b *topo.Body, key intervalKey, intervals massmoment.MeshIntervals) {
	b.MassReading.Store(&held{key: key, intervals: &intervals})
}
