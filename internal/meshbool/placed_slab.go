package meshbool

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/units"
)

type placedSlabMemo struct {
	sources []*topo.Face
	bounds  map[int]float64
}

// SetPlacedSlabSources attaches the original face table of a held operand.
// A moved decision mesh must not attach its former source table.
func (m *BoolMesh) SetPlacedSlabSources(sources []*topo.Face) {
	m.placedSlabs = &placedSlabMemo{sources: sources}
}

// contactSlab reads a placed carrier only at a contact, in the serial
// coarse gate or rim composition. The memo belongs to this one prepared
// operand. Proximity distances and seating still see the original mesh.
func (m *BoolMesh) contactSlab(i int) float64 {
	bound := m.SlabBound[i]
	memo := m.placedSlabs
	if bound == 0 || memo == nil || i >= len(memo.sources) {
		return bound
	}
	f := memo.sources[i]
	p := f.PlacedSlab()
	if p == nil {
		return bound
	}
	if v, found := memo.bounds[i]; found {
		return min(bound, v)
	}
	distance, _ := p.Distance(f.Surface)
	slab, ok := m.placedSlab(i, f.Surface, distance)
	if !ok {
		slab = math.Inf(1)
	}
	if memo.bounds == nil {
		memo.bounds = make(map[int]float64)
	}
	memo.bounds[i] = slab
	return min(bound, slab)
}

func (m *BoolMesh) placedSlab(i int, surface surfacegeom.Surface, distance float64) (float64, bool) {
	switch s := surface.(type) {
	case surfacegeom.Plane:
		return m.chargedPlaneSlab(i, s.Frame, distance)
	case surfacegeom.Cylinder:
		radius, err := s.Radius.In(units.Millimeter)
		if err == nil {
			return m.cylinderSlab(i, SlabCylinder{Origin: s.Origin, Axis: s.Axis, Radius: radius, Delta: distance})
		}
	}
	return 0, false
}
