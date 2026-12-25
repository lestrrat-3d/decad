package stackedunion

import (
	"cmp"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/units"
)

// This file answers a slab of a Cut or an Intersect, or any interface, whose
// sections are all whole circles that stay clear of each other without a sketch
// scene (agent-docs/prism-boolean-design.md Part G §3 "Clear circles"). Its
// regions, their order and its misses are the scene's.

// ringMargin is the least gap between two circles, as a share of how far they
// all reach from the first one's centre, that the ring path reads itself. sketch reads closer circles as
// touching, or drops the ring between them, so those stay with the scene.
const ringMargin = 1e-5

// ringSet is the cells of circles that each lie wholly inside or wholly outside
// every other. Cell i is circle i's disc less the discs of the circles straight
// inside it, its children.
type ringSet struct {
	center []sectionrecord.Point2
	// radius[i] is the i-th record's circle, in section order, which is also
	// the order in which sketch lists the cells.
	radius []float64
	// parent is the smallest circle round each, or -1.
	parent []int
	// at is the index of each section's circle.
	at map[int]int
}

// ringsOf reads the records refs names as rings. ok=false leaves them to the
// scene: a section that is not one whole circle, or two circles that cross or
// come within ringMargin.
func (b *ubBuild) ringsOf(refs []ubRef) (ringSet, bool, error) {
	n := len(refs)
	rs := ringSet{center: make([]sectionrecord.Point2, n), radius: make([]float64, n), parent: make([]int, n), at: make(map[int]int, n)}
	least, span := math.Inf(1), 0.0
	for i, ref := range refs {
		if err := b.st.budget.Step(); err != nil {
			return ringSet{}, false, err
		}
		center, r, ok := wholeCircle(b.record(ref))
		if !ok {
			return ringSet{}, false, nil
		}
		rs.center[i], rs.radius[i], rs.parent[i], rs.at[ref.region] = center, r, -1, i
		least, span = min(least, r), max(span, rs.distance(0, i)+r)
	}
	for i := range n {
		// One step per pair read below.
		if err := b.spend(1 + i); err != nil {
			return ringSet{}, false, err
		}
		for j := range i {
			d, wide, small := rs.distance(i, j), i, j
			if rs.radius[wide] < rs.radius[small] {
				wide, small = small, wide
			}
			inside := rs.radius[wide] - rs.radius[small] - d
			least = min(least, max(inside, d-rs.radius[wide]-rs.radius[small]))
			if p := rs.parent[small]; inside > 0 && (p < 0 || rs.radius[wide] < rs.radius[p]) {
				rs.parent[small] = wide
			}
		}
	}
	return rs, least > ringMargin*span, nil
}

// spend charges n readings of the ring path at once.
func (b *ubBuild) spend(n int) error {
	_, err := b.st.budget.StepN(uint64(n))
	return err
}

func (rs ringSet) distance(i, j int) float64 {
	return math.Hypot(rs.center[i].U-rs.center[j].U, rs.center[i].V-rs.center[j].V)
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

// ringCells is solidCells of the rings: a cell lies in its own circle and in
// every circle round it. It charges one step per circle it walks and per section
// the expression reads.
func (b *ubBuild) ringCells(rs ringSet, k int) ([]bool, error) {
	out := make([]bool, len(rs.radius))
	round := make([]bool, len(out))
	for i := range out {
		work := 1
		for c := i; c >= 0; c = rs.parent[c] {
			round[c] = true
			work++
		}
		out[i] = b.solidIn(k, func(section int) bool {
			work++
			at, ok := rs.at[section]
			return ok && round[at]
		})
		for c := i; c >= 0; c = rs.parent[c] {
			round[c] = false
			work++
		}
		if err := b.spend(work); err != nil {
			return nil, err
		}
	}
	return out, nil
}

// ringRegion is a group of joined cells as one region.
type ringRegion struct {
	// first is the group's first cell in section order.
	first  int
	region profileRecord
}

// regions merges the picked cells that share a circle and lists the results by
// their first cell, as prismcells.MergeRegionsExact does. joined tells whether
// any two cells were merged. Its work is linear in the number of cells.
func (rs ringSet) regions(picked []bool) (out []ringRegion, joined bool) {
	circle := func(i int, outer bool) loopRecord {
		c := sectionrecord.CircleSeg{Center: rs.center[i], Radius: units.Millimeters(rs.radius[i]), CCW: outer, TStart: 0, TEnd: 1}
		if !outer {
			c.TStart, c.TEnd = 1, 0
		}
		return loopRecord{Segments: []sectionrecord.CurveSegment{c}}
	}
	children := make([][]int, len(picked))
	for i, p := range rs.parent {
		if p >= 0 {
			children[p] = append(children[p], i)
		}
	}
	widest := make([]int, len(picked)) // the widest cell of each picked cell's group, once known
	for i := range widest {
		widest[i] = -1
	}
	at := make(map[int]int) // each run, by its widest cell
	for i := range picked {
		if !picked[i] {
			continue
		}
		reached := i
		for p := rs.parent[reached]; widest[reached] < 0 && p >= 0 && picked[p]; p = rs.parent[reached] {
			reached, joined = p, true
		}
		top := reached
		if widest[reached] >= 0 {
			top = widest[reached]
		}
		for c := i; c != reached; c = rs.parent[c] {
			widest[c] = top
		}
		widest[reached] = top
		run, ok := at[top]
		if !ok {
			run, at[top] = len(out), len(out)
			out = append(out, ringRegion{first: i, region: profileRecord{Outer: circle(top, true)}})
		}
		for _, c := range children[i] {
			if !picked[c] {
				out[run].region.Holes = append(out[run].region.Holes, circle(c, false))
			}
		}
	}
	return out, joined
}

// ringSlabRegions is solidSlabRegions of the rings. Within a slab the solid is
// the same below and above, so no circle fails solidManifold's reading.
func (b *ubBuild) ringSlabRegions(rs ringSet, k int) ([]profileRecord, error) {
	solid, err := b.ringCells(rs, k)
	if err != nil {
		return nil, err
	}
	if err := b.spend(len(solid)); err != nil {
		return nil, err
	}
	runs, _ := rs.regions(solid)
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
	below, err := b.ringCells(rs, at-1)
	if err != nil {
		return err
	}
	above, err := b.ringCells(rs, at)
	if err != nil {
		return err
	}
	// The manifold check below and the two groupings each read every cell once.
	if err := b.spend(3 * len(below)); err != nil {
		return err
	}
	for in, out := range rs.parent {
		if out >= 0 && below[in] != above[in] && below[in] != below[out] && above[in] != above[out] {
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
