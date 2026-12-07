package topo

import (
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
)

// PlacedSlab bounds the distance of a retained face's true patch from its
// current plane or cylinder. Its distance is in millimetres.
type PlacedSlab struct {
	surface  surfacegeom.Surface
	distance float64
}

// NewPlacedSlab records a proved carrier distance.
func NewPlacedSlab(surface surfacegeom.Surface, distance float64) *PlacedSlab {
	switch surface.(type) {
	case surfacegeom.Plane, surfacegeom.Cylinder:
		if distance >= 0 && !proofbound.IsNonFinite(distance) {
			return &PlacedSlab{surface: surface, distance: distance}
		}
	}
	return nil
}

// Distance returns the proof only for its recorded carrier.
func (p *PlacedSlab) Distance(surface surfacegeom.Surface) (float64, bool) {
	if p == nil || p.surface != surface {
		return 0, false
	}
	return p.distance, true
}

// SetPlacedSlab binds a proof to the face being published.
func (f *Face) SetPlacedSlab(p *PlacedSlab) {
	if _, ok := p.Distance(f.Surface); ok && f.RetainedTag {
		f.placedSlab, f.placedSlabOwner = p, f
		f.Body.hasPlacedSlabs = true
	}
}

// HasPlacedSlabs reports whether construction bound any placed slab proofs.
func (b *Body) HasPlacedSlabs() bool { return b.hasPlacedSlabs }

// PlacedSlab returns only a proof bound to this live face and its carrier.
func (f *Face) PlacedSlab() *PlacedSlab {
	if f == nil || f.placedSlabOwner != f || !f.RetainedTag {
		return nil
	}
	if _, ok := f.placedSlab.Distance(f.Surface); !ok {
		return nil
	}
	return f.placedSlab
}
