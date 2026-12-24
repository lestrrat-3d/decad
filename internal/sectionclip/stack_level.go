package sectionclip

import (
	"context"
	"errors"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/circularbounds"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectioncert"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch"
)

// StackSection returns the outline a slab stack records at the plane's level,
// one profile per region. An exact outline of whole segments is an ordinary
// profile. Any other outline carries its proven displacement in the private
// bounded certificate (sectioncert.ReconstructBoundedRegions). The proxy is the
// stacked-union operand's prism proxy and slabs are its slabs.
func StackSection(ctx context.Context, proxy prismPayload, slabs []stackedrecord.Slab, plane r3.Frame) (
	*sketch.Sketch, []*sketch.Profile, error,
) {
	level, err := StackLevelSection(ctx, proxy, slabs, plane)
	if err != nil {
		return nil, nil, err
	}
	if level.Delta == 0 {
		s, profiles, err := ReconstructExactSections(ctx, level.Regions, plane)
		if err == nil || !errors.Is(err, decaderr.ErrUnsupported) {
			return s, profiles, err
		}
	}
	whole, err := level.Whole(ctx)
	if err != nil {
		return nil, nil, err
	}
	return sectioncert.ReconstructBoundedRegions(ctx, whole.Regions, plane, whole.Delta)
}

// LevelSection is the material a slab stack holds at one level: the recorded
// regions in the plane frame's coordinates, and the proven distance Delta their
// boundaries lie from the ones the stack denotes. Delta is zero for an exact
// stack.
type LevelSection struct {
	Regions []profileRecord
	Delta   float64
}

// StackLevelSection reads the slab the plane cuts strictly inside
// (agent-docs/section-design.md, "Displaced outline of a slab stack"). It
// refuses a plane that does not preserve the stack's recorded coordinates, one
// that lies on or beyond a slab's end levels, or within the proven displacement
// of one. An exact outline between displaced levels is refused too: the stack
// states no displacement that an offset wall's own rounding could enter.
func StackLevelSection(ctx context.Context, proxy prismPayload, slabs []stackedrecord.Slab, plane r3.Frame) (
	LevelSection, error,
) {
	for _, slab := range slabs {
		if err := ctx.Err(); err != nil {
			return LevelSection{}, err
		}
		candidate := proxy
		candidate.Z0, candidate.Z1 = slab.Z0, slab.Z1
		if !candidate.SectionPlaneInside(plane) {
			continue
		}
		if slab.Z0Delta != 0 || slab.Z1Delta != 0 {
			if proxy.SectionDelta == 0 {
				return LevelSection{}, fmt.Errorf(`%w: a slab stack section needs exact slab levels`, decaderr.ErrUnsupported)
			}
			// The plane's level is compared exactly, so each displaced level is
			// rounded into the slab whatever its sign.
			if slab.Z0Delta != 0 {
				candidate.Z0 = math.Nextafter(slab.Z0+slab.Z0Delta, math.Inf(1))
			}
			if slab.Z1Delta != 0 {
				candidate.Z1 = math.Nextafter(slab.Z1-slab.Z1Delta, math.Inf(-1))
			}
			if !candidate.SectionPlaneInside(plane) {
				return LevelSection{}, fmt.Errorf(`%w: section plane lies within the proven displacement of a slab level`, decaderr.ErrUnsupported)
			}
		}
		if len(slab.Regions) == 0 {
			return LevelSection{}, fmt.Errorf(`%w: a slab stack section needs a slab region`, decaderr.ErrUnsupported)
		}
		return LevelSection{Regions: slab.Regions, Delta: proxy.SectionDelta}, nil
	}
	return LevelSection{}, fmt.Errorf(`%w: section plane lies outside slab stack interiors`, decaderr.ErrUnsupported)
}

// Whole restates every segment between shared corners, so a line, an arc or a
// circle is named by its own recorded points, and adds the distance that moves
// the boundary to Delta: the join's allowance, and the difference between a
// restated arc's two end radii.
func (l LevelSection) Whole(ctx context.Context) (LevelSection, error) {
	out := LevelSection{Regions: make([]profileRecord, len(l.Regions))}
	moved := 0.0
	for i, region := range l.Regions {
		if err := ctx.Err(); err != nil {
			return LevelSection{}, err
		}
		whole, allow, err := brepgeom.WholeProfile(brepgeom.Profile{Outer: region.Outer, Holes: region.Holes})
		if err != nil {
			return LevelSection{}, err
		}
		residual := 0.0
		for _, loop := range append([]loopRecord{whole.Outer}, whole.Holes...) {
			for _, segment := range loop.Segments {
				if arc, ok := segment.(sectionrecord.ArcSeg); ok {
					residual = max(residual, circularbounds.ArcRadialResidualUpper(arc))
				}
			}
		}
		moved = max(moved, proofbound.AbsSumUpper(allow, residual))
		out.Regions[i] = profileRecord{Outer: whole.Outer, Holes: whole.Holes}
	}
	out.Delta = proofbound.AbsSumUpper(l.Delta, moved)
	if proofbound.IsNonFinite(out.Delta) {
		return LevelSection{}, fmt.Errorf(`%w: a section corner has no proven position`, decaderr.ErrUnsupported)
	}
	return out, nil
}
