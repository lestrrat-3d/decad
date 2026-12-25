package stackedunion

import (
	"cmp"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/units"
)

// This file answers a slab of a Cut or an Intersect, or any interface, whose
// sections are all whole circles about one centre without a sketch scene
// (agent-docs/prism-boolean-design.md Part G §3 "Coaxial rings"). Its regions,
// their order and its misses are the scene's.

// ringMargin is the least gap between two radii, as a share of the largest,
// that the ring path reads itself. sketch reads closer circles as touching, or
// drops the ring between them, so those stay with the scene.
const ringMargin = 1e-5

// ringSet is the cells of circles about one centre. Cell i is the ring between
// circle i and the next smaller circle, or a disc where there is none.
type ringSet struct {
	center sectionrecord.Point2
	// radius[i] is the i-th record's circle, in section order, which is also
	// the order in which sketch lists the cells.
	radius []float64
	// bySize lists the circles from the smallest to the largest.
	bySize []int
	// at is the index of each section's circle.
	at map[int]int
}

// ringsOf reads the records refs names as rings. ok=false leaves them to the
// scene: a section that is not one whole circle, another centre, or two radii
// within ringMargin.
func (b *ubBuild) ringsOf(refs []ubRef) (ringSet, bool, error) {
	rs := ringSet{radius: make([]float64, len(refs)), bySize: make([]int, len(refs)), at: make(map[int]int, len(refs))}
	for i, ref := range refs {
		if err := b.st.budget.Step(); err != nil {
			return ringSet{}, false, err
		}
		center, r, ok := wholeCircle(b.record(ref))
		if i == 0 {
			rs.center = center
		}
		if !ok || center != rs.center {
			return ringSet{}, false, nil
		}
		rs.radius[i], rs.bySize[i], rs.at[ref.region] = r, i, i
	}
	slices.SortFunc(rs.bySize, func(x, y int) int { return cmp.Compare(rs.radius[x], rs.radius[y]) })
	least, last := ringMargin*rs.radius[rs.bySize[len(refs)-1]], 0.0
	for _, i := range rs.bySize {
		if !(rs.radius[i]-last > least) {
			return ringSet{}, false, nil
		}
		last = rs.radius[i]
	}
	return rs, true, nil
}

// wholeCircle is the center and radius of a region that is one whole circle.
func wholeCircle(rec profileRecord) (sectionrecord.Point2, float64, bool) {
	if len(rec.Holes) != 0 || len(rec.Outer.Segments) != 1 {
		return sectionrecord.Point2{}, 0, false
	}
	c, ok := rec.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok || !c.CCW || c.TStart != 0 || c.TEnd != 1 {
		return sectionrecord.Point2{}, 0, false
	}
	// The scene states the error of a radius that cannot be read.
	r, err := c.Radius.In(units.Millimeter)
	return c.Center, r, err == nil && !math.IsNaN(r) && !math.IsInf(r, 0)
}

// circlesApart reports whether two regions are whole circles about one centre
// that nest apart by more than ringMargin, and whether a is the wider.
func circlesApart(a, b profileRecord) (aWider, ok bool) {
	ca, ra, okA := wholeCircle(a)
	cb, rb, okB := wholeCircle(b)
	apart := min(ra, rb) > ringMargin*max(ra, rb) && math.Abs(ra-rb) > ringMargin*max(ra, rb)
	return ra > rb, okA && okB && ca == cb && apart
}

// ringCells is solidCells of the rings.
func (b *ubBuild) ringCells(rs ringSet, k int) []bool {
	out := make([]bool, len(rs.radius))
	for i, r := range rs.radius {
		out[i] = b.solidIn(k, func(section int) bool {
			at, ok := rs.at[section]
			return ok && rs.radius[at] >= r
		})
	}
	return out
}

// ringRegion is a run of neighbouring cells as one region.
type ringRegion struct {
	// first is the run's first cell in section order.
	first  int
	region profileRecord
}

// regions merges the picked cells that share a circle and lists the results by
// their first cell, as prismcells.MergeRegionsExact does. joined tells whether
// any two cells were merged.
func (rs ringSet) regions(picked []bool) (out []ringRegion, joined bool) {
	circle := func(i int, outer bool) loopRecord {
		c := sectionrecord.CircleSeg{Center: rs.center, Radius: units.Millimeters(rs.radius[i]), CCW: outer, TStart: 0, TEnd: 1}
		if !outer {
			c.TStart, c.TEnd = 1, 0
		}
		return loopRecord{Segments: []sectionrecord.CurveSegment{c}}
	}
	open := false // the run holds the last circle's cell
	for n, i := range rs.bySize {
		if !picked[i] {
			open = false
			continue
		}
		if open {
			run := &out[len(out)-1]
			run.first, run.region.Outer = min(run.first, i), circle(i, true)
			joined = true
			continue
		}
		run := ringRegion{first: i, region: profileRecord{Outer: circle(i, true)}}
		if n > 0 {
			run.region.Holes = []loopRecord{circle(rs.bySize[n-1], false)}
		}
		out, open = append(out, run), true
	}
	slices.SortFunc(out, func(x, y ringRegion) int { return cmp.Compare(x.first, y.first) })
	return out, joined
}

// ringSlabRegions is solidSlabRegions of the rings. Within a slab the solid is
// the same below and above, so no circle fails solidManifold's reading.
func (b *ubBuild) ringSlabRegions(rs ringSet, k int) ([]profileRecord, error) {
	runs, _ := rs.regions(b.ringCells(rs, k))
	var out []profileRecord
	for _, run := range runs {
		region, err := b.holedRegionAudit(run.region)
		if err != nil {
			return nil, err
		}
		out = append(out, region)
	}
	return out, nil
}

// ringFaces is interfaceFaces of the rings. A side with two neighbouring cells
// is recorded first, merged, floors before ceilings, and every other cell
// follows in section order.
func (b *ubBuild) ringFaces(rs ringSet, k int) error {
	at := b.many.first + k
	below, above := b.ringCells(rs, at-1), b.ringCells(rs, at)
	for n := 1; n < len(rs.bySize); n++ {
		in, out := rs.bySize[n-1], rs.bySize[n]
		if below[in] != above[in] && below[in] != below[out] && above[in] != above[out] {
			// The solid meets itself along this circle alone, which
			// solidManifold refuses at the circle's vertex.
			return errUBMiss
		}
	}
	type face struct {
		ringRegion
		floor bool
	}
	var merged, single []face
	for _, floor := range []bool{true, false} {
		picked := make([]bool, len(below))
		for i := range picked {
			picked[i] = below[i] != above[i] && below[i] == floor
		}
		runs, joined := rs.regions(picked)
		for _, run := range runs {
			if joined {
				merged = append(merged, face{run, floor})
			} else {
				single = append(single, face{run, floor})
			}
		}
	}
	slices.SortFunc(single, func(x, y face) int { return cmp.Compare(x.first, y.first) })
	for _, f := range append(merged, single...) {
		outer, holes, err := b.regionLoops(f.region)
		if err != nil {
			return err
		}
		if err := b.geom.AddFaceRegion(outer, holes, k, f.floor); err != nil {
			return err
		}
	}
	return nil
}
