package stackedunion

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/sketch"
)

// This file builds a Cut or an Intersect of remembered prisms, and a Union that
// holds one (agent-docs/prism-boolean-design.md Part G §3 "Cut and Intersect
// from remembered sources"). The scenes, corners and faces are the many-prism
// Union's; which cells hold material is the caller's expression, so a region
// may have holes and a slab may be empty.

// Solid reports whether a point of slab k holds material, given which sections
// it lies in. in answers for a section that does not reach the slab too.
type Solid func(k int, in func(section int) bool) bool

// solidIn is the build's Solid, which for a union is that a point lies in any
// section of its slab. k counts slabs as Solid does.
func (b *ubBuild) solidIn(k int, in func(section int) bool) bool {
	if b.many.solid != nil {
		return b.many.solid(k, in)
	}
	return slices.ContainsFunc(b.many.slabs[k-b.many.first], in)
}

// solidCells reads every cell of a classified scene in slab k.
func (b *ubBuild) solidCells(sc *ubScene, k int) []bool {
	index := make(map[int]int, len(sc.refsA))
	for i, ref := range sc.refsA {
		index[ref.region] = i
	}
	out := make([]bool, len(sc.profiles))
	for i := range out {
		out[i] = b.many.solid(k, func(section int) bool {
			at, ok := index[section]
			return ok && sc.matter[prismcells.RegionKey{Region: at}][i]
		})
	}
	return out
}

// solidSlabRegions is slab k's regions: the cells that hold material, merged.
// None means the slab is empty.
func (b *ubBuild) solidSlabRegions(ctx context.Context, k int) ([]profileRecord, error) {
	refs := b.many.refs(k)
	if len(refs) == 0 {
		return nil, nil
	}
	if len(refs) == 1 {
		if !b.many.solid(k, func(section int) bool { return section == refs[0].region }) {
			return nil, nil
		}
		return []profileRecord{b.record(refs[0])}, nil
	}
	if rings, ok, err := b.ringsOf(refs); err != nil {
		return nil, err
	} else if ok {
		return b.ringSlabRegions(rings, k)
	}
	return b.sceneSlabRegions(ctx, refs, k)
}

// sceneSlabRegions is solidSlabRegions of two or more sections, read off their
// scene.
func (b *ubBuild) sceneSlabRegions(ctx context.Context, refs []ubRef, k int) ([]profileRecord, error) {
	sc, err := b.scene(ctx, refs, nil)
	if err != nil {
		return nil, err
	}
	if err := b.charge(sc); err != nil {
		return nil, err
	}
	if err := b.classifyMany(sc); err != nil {
		return nil, err
	}
	solid := b.solidCells(sc, k)
	if !slices.Contains(solid, true) {
		return nil, nil
	}
	if err := b.solidManifold(sc, solid, solid); err != nil {
		return nil, err
	}
	merged, resolved, err := prismcells.MergeRegionsExact(ctx, b.st.budget, sc.sketch, sc.profiles, solid)
	if err != nil {
		return nil, err
	}
	if !resolved {
		return nil, errUBMiss
	}
	b.cutDelta = math.Max(b.cutDelta, merged.CutDelta)
	out := make([]profileRecord, len(merged.Regions))
	for i, region := range merged.Regions {
		if out[i], err = b.holedRegionAudit(region); err != nil {
			return nil, err
		}
	}
	return out, nil
}

// trimEmpty drops the empty slabs above and below the solid. An empty slab
// between two others leaves lumps apart along the sweep, which is a miss, and
// so is a solid with no slab at all.
func (b *ubBuild) trimEmpty() error {
	first, last := 0, len(b.many.merged)
	for first < last && len(b.many.merged[first]) == 0 {
		first++
	}
	for last > first && len(b.many.merged[last-1]) == 0 {
		last--
	}
	if first == last {
		return errUBMiss
	}
	for _, regions := range b.many.merged[first:last] {
		if len(regions) == 0 {
			return errUBMiss
		}
	}
	b.many.first = first
	b.many.merged = b.many.merged[first:last]
	b.many.slabs = b.many.slabs[first:last]
	b.levels = b.levels[first : last+1]
	b.reach = b.reach[:last-first]
	b.newManyEngine()
	return nil
}

// spanEnd is one end of an arranged span.
type spanEnd struct {
	entity sketch.Entity
	t0, t1 float64
	last   bool
}

// solidManifold misses unless the solid's boundary is a surface at every vertex
// of this scene: below and above say which cells hold material on either side
// of the scene's plane, and are one list for the inside of a slab. Every contact
// between two sections must be a vertex of the scene, so the cells round each
// vertex are all of the solid there. A vertex fails where the material round it,
// or the space round it, falls into two parts that meet nowhere but there. An
// edge with four faces is the record's own count to refuse (TopologyContext).
func (b *ubBuild) solidManifold(sc *ubScene, below, above []bool) error {
	coincident, ok, err := prismcells.CoincidentEdgesRegions(b.st.budget, sc.tags, sc.profiles)
	if err != nil {
		return err
	}
	if !ok || coincident.Gap() != 0 {
		// Two walls the scene holds as one stand apart by a rounding, which no
		// face of the result would carry.
		return errUBMiss
	}
	cut, err := prismcells.RegionContactsCut(b.st.budget, sc.tags, sc.profiles, coincident)
	if err != nil {
		return err
	}
	if !cut {
		return errUBMiss
	}

	// A corner is one cell's angle at a vertex, between two span ends.
	type corner struct {
		cell int
		ends [2]spanEnd
	}
	corners := map[[2]float64][]corner{}
	for i, cell := range sc.profiles {
		for _, ring := range append([][]sketch.BoundaryEdge{cell.Outer}, cell.Holes...) {
			for j, e := range ring {
				if err := b.st.budget.Step(); err != nil {
					return err
				}
				if len(e.Polyline) == 0 {
					return errUBMiss
				}
				next := ring[(j+1)%len(ring)]
				at := e.Polyline[len(e.Polyline)-1]
				if len(next.Polyline) == 0 || next.Polyline[0] != at {
					return errUBMiss
				}
				corners[at] = append(corners[at], corner{cell: i, ends: [2]spanEnd{
					{entity: e.Entity, t0: e.TStart, t1: e.TEnd, last: !e.Reversed},
					{entity: next.Entity, t0: next.TStart, t1: next.TEnd, last: next.Reversed},
				}})
			}
		}
	}
	for _, here := range corners {
		// Node 2i is corner i below the plane and 2i+1 above it. The last pair
		// is the space outside every cell.
		n := len(here)
		solid := make([]bool, 2*n+2)
		parent := make([]int, len(solid))
		for i := range parent {
			parent[i] = i
		}
		find := func(x int) int {
			for parent[x] != x {
				x = parent[x]
			}
			return x
		}
		join := func(x, y int) {
			if solid[x] == solid[y] {
				parent[find(x)] = find(y)
			}
		}
		byEnd := map[spanEnd][]int{}
		for i, c := range here {
			solid[2*i], solid[2*i+1] = below[c.cell], above[c.cell]
			for _, end := range c.ends {
				byEnd[end] = append(byEnd[end], i)
			}
		}
		for i := range n + 1 {
			join(2*i, 2*i+1)
		}
		open := 0
		for _, at := range byEnd {
			if err := b.st.budget.Step(); err != nil {
				return err
			}
			switch len(at) {
			case 1:
				open++
				join(2*at[0], 2*n)
				join(2*at[0]+1, 2*n+1)
			case 2:
				join(2*at[0], 2*at[1])
				join(2*at[0]+1, 2*at[1]+1)
			default:
				return errUBMiss
			}
		}
		if open != 0 && open != 2 {
			// The outside reaches this vertex from two directions.
			return errUBMiss
		}
		roots := [2]int{-1, -1} // of the empty and the solid part
		for x, in := range solid {
			if open == 0 && x >= 2*n {
				continue
			}
			part := 0
			if in {
				part = 1
			}
			r := find(x)
			if roots[part] >= 0 && roots[part] != r {
				return errUBMiss
			}
			roots[part] = r
		}
	}
	return nil
}
