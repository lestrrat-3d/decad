package stackedunion

import (
	"cmp"
	"context"
	"errors"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/classbgeom"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedbrep"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/sketch"
)

// This file builds the stacked Union of three or more prisms at once
// (agent-docs/prism-boolean-design.md Part G §3 "A1 of many prisms"). Each
// slab between two neighbouring levels arranges every section reaching it in
// one scene, and each interface arranges every section reaching either side.
// The faces, corners and displacements are the two-operand BRep build's.

// MaxManySegments bounds the recorded segments of a many-prism build summed
// over its slabs, which Many's caller counts while it lists them, and
// maxManyEdges the cell boundary edges summed over its
// scenes. prismcells.BudgetedSceneLimit bounds one scene, and n bodies of n
// heights arrange n scenes that the build keeps until it ends, so these two
// bound the build's time and memory. A set over either is a miss
// (agent-docs/prism-boolean-design.md §10).
const (
	MaxManySegments = 1 << 12
	maxManyEdges    = 1 << 17
)

// Section is one distinct section of a many-prism union. The caller lists
// equal sections once.
type Section = profileRecord

// Many builds the union of prisms on base's frame and placement. sections are
// their distinct hole-free sections and displaced their own displacements, nil for
// none, where a displaced section is a whole circle its caller proved clear of
// every other section. levels are every distinct
// level in order, two or more, and reach[k] the indices, ascending, of the
// sections of the prisms that cover the slab from levels[k] to levels[k+1],
// within MaxManySegments. The payload is a prism, or a prism group, where there
// is one slab, a
// stacked prism where every slab is one region and every interface nests
// cleanly, as for two operands (Join), and a BRep otherwise. solid is nil for
// a union, and otherwise says where the material is. corners are the ends of the
// operands' round edges, which the result keeps. byLevel cuts a circle's wall
// at those ends alone, and each rim where its level holds a vertex
// (stackedbrep.Engine.SplitByLevel). ok=false with a
// nil error is a silent miss, and only cancellation returns an error.
func Many(ctx context.Context, budget *proofbound.WorkBudget, base prismPayload, sections []Section, displaced []float64,
	levels []stackedrecord.UnionLevel, reach [][]int, solid Solid, corners []Corner, byLevel bool) (topo.Payload, bool, error) {
	payload, err := buildMany(ctx, budget, base, sections, displaced, levels, reach, solid, corners, byLevel)
	if err == nil {
		return payload, true, nil
	}
	if errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) {
		return nil, false, err
	}
	if ctxErr := ctx.Err(); ctxErr != nil {
		return nil, false, ctxErr
	}
	// Any other failure leaves the set to the next Union route, which states
	// the answer or the refusal.
	return nil, false, nil
}

func buildMany(ctx context.Context, budget *proofbound.WorkBudget, base prismPayload, sections []Section, displaced []float64,
	levels []stackedrecord.UnionLevel, reach [][]int, solid Solid, corners []Corner, byLevel bool) (topo.Payload, error) {
	pairs := make([][2]int, len(reach))
	for k, slab := range reach {
		if len(slab) == 0 && solid == nil {
			// Nothing fills this height: the bodies are apart along the sweep.
			return nil, errUBMiss
		}
		pairs[k] = [2]int{k, -1}
	}
	// A displaced circle meets no other section, so it charges no crossing and
	// enters the result through the faces alone (run).
	var moved float64
	var movedCentres []sectionrecord.Point2
	for i, own := range displaced {
		if own == 0 {
			continue
		}
		centre, ok := breprecord.CircleCentre(sections[i].Outer.Segments[0])
		if !ok {
			return nil, errUBMiss
		}
		moved, movedCentres = max(moved, own), append(movedCentres, centre)
	}
	one := Operand{Proxy: base}
	b := &ubBuild{
		st: &stackedUnionState{budget: budget, va: one, vb: one,
			reexpress: &prismReexpression{Identity: true}},
		levels: levels, reach: pairs, scenes: map[string]*ubScene{},
		many: &manySections{sections: sections, slabs: reach, solid: solid, corners: corners, byLevel: byLevel, displaced: moved, displacedCentres: movedCentres,
			arrangements: prismcells.NewArrangementBudget()},
	}
	b.newManyEngine()
	// The union's own stack form and its nesting proof take no hole.
	single := solid == nil
	for k := range reach {
		build := b.slabRegions
		if solid != nil {
			build = b.solidSlabRegions
		}
		regions, err := build(ctx, k)
		if err != nil {
			return nil, err
		}
		b.many.merged = append(b.many.merged, regions)
		single = single && len(regions) == 1
	}
	if solid != nil {
		if err := b.trimEmpty(); err != nil {
			return nil, err
		}
	}
	if len(b.many.merged) == 1 {
		return b.manyOneSlab(ctx)
	}
	if single {
		stack, ok, err := b.manyStack(ctx)
		if ok {
			return stack, nil
		}
		// The stack's own scenes hold the merged arcs and can exceed the
		// arrangement cap where the interface scenes do not, so any other
		// error leaves the union to the BRep build.
		if ctxErr := ctx.Err(); err != nil && ctxErr != nil {
			return nil, ctxErr
		}
	}
	return b.run(ctx)
}

// manySections is a many-prism union's input: its distinct sections, the
// sections reaching each slab, and each slab's merged regions once built. Its
// records are named by section alone, so an interface that arranges the same
// sections as a slab shares that slab's scene.
type manySections struct {
	sections []Section
	corners  []Corner
	byLevel  bool
	slabs    [][]int
	merged   [][]profileRecord
	edges    int
	// displaced is the largest displacement of a section, a whole circle.
	displaced float64
	// displacedCentres are the recorded centres of the displaced sections.
	displacedCentres []sectionrecord.Point2
	// arrangements bounds the scenes of many circles together.
	arrangements *prismcells.ArrangementBudget
	// solid is nil for a union. first is the slab, as solid counts them, that
	// slabs and merged start at.
	solid Solid
	first int
}

// Corner is an end, on the operands' shared frame, of a round edge about Center.
// Spanned says the operand holds it between the heights Z0 and Z1 alone.
type Corner struct {
	Center, P sectionrecord.Point2
	Z0, Z1    float64
	Spanned   bool
}

// newManyEngine starts the record builder over the build's levels.
func (b *ubBuild) newManyEngine() {
	held := make([]float64, len(b.levels))
	for i, level := range b.levels {
		held[i] = level.Held
	}
	b.geom = stackedbrep.NewEngine(held)
	for _, c := range b.many.corners {
		if c.Spanned {
			b.geom.KeepOver(c.Center, c.P, c.Z0, c.Z1)
		} else {
			b.geom.Keep(c.Center, c.P)
		}
	}
	if b.many.byLevel {
		b.geom.SplitByLevel()
	}
}

// admitCells adds a new scene's cell edges to the build's total and reports
// whether the total stays within maxManyEdges.
func (m *manySections) admitCells(cells []*sketch.Profile) bool {
	for _, cell := range cells {
		m.edges += len(cell.Outer)
		for _, hole := range cell.Holes {
			m.edges += len(hole)
		}
	}
	return m.edges <= maxManyEdges
}

func (m *manySections) refs(slab int) []ubRef {
	out := make([]ubRef, len(m.slabs[slab]))
	for i, s := range m.slabs[slab] {
		out[i] = ubRef{region: s}
	}
	return out
}

// interfaceRefs is the record set of the interface below slab k: each section
// reaching either side once, in section order.
func (m *manySections) interfaceRefs(k int) ([2][]ifaceSide, []ubRef) {
	bySection := map[int]*ifaceSide{}
	for _, side := range []struct {
		slab  int
		below bool
	}{{k - 1, true}, {k, false}} {
		for _, s := range m.slabs[side.slab] {
			sd := bySection[s]
			if sd == nil {
				sd = &ifaceSide{ref: ubRef{region: s}}
				bySection[s] = sd
			}
			sd.below, sd.above = sd.below || side.below, sd.above || !side.below
		}
	}
	var sides [2][]ifaceSide
	for _, sd := range bySection {
		sides[0] = append(sides[0], *sd)
	}
	slices.SortFunc(sides[0], func(a, b ifaceSide) int { return cmp.Compare(a.ref.region, b.ref.region) })
	refs := make([]ubRef, len(sides[0]))
	for i, sd := range sides[0] {
		refs[i] = sd.ref
	}
	return sides, refs
}

// manyOneSlab states a union of prisms of one interval: a prism, or a prism
// group whose regions the slab's build proved apart. A group with a displaced
// section is a BRep, and so is a displaced section that a Cut or an Intersect
// built.
func (b *ubBuild) manyOneSlab(ctx context.Context) (topo.Payload, error) {
	proxy, regions := b.st.va.Proxy, b.many.merged[0]
	lo, hi := b.levels[0], b.levels[1]
	delta := proofbound.AbsSumUpper(b.walk, b.cutDelta)
	if b.many.displaced > 0 {
		return b.run(ctx) // which charges it
	}
	if delta > 0 && b.many.solid != nil {
		// A displaced prism is a receiver no Fillet reads and few Chamfers do.
		// A BRep's faceted view reads each wall by its own circle
		// (agent-docs/modify-design.md Part B §2.3). A section the BRep build
		// misses stays a prism.
		out, err := b.run(ctx)
		if err == nil || len(regions) != 1 || !errors.Is(err, errUBMiss) {
			return out, err
		}
	}
	if len(regions) == 1 {
		return prismPayload{Profile: regions[0], Frame: proxy.Frame, Xform: proxy.Xform,
			Z0: lo.Held, Z1: hi.Held, Z0Delta: lo.Delta, Z1Delta: hi.Delta,
			Z0Denoted: lo.Denotation(), Z1Denoted: hi.Denotation(), SectionDelta: delta}, nil
	}
	if delta > 0 {
		return b.run(ctx) // for its centroid, as in manyStack
	}
	sp := stackedPrismPayload{Frame: proxy.Frame, Xform: proxy.Xform,
		Slabs: []stackedrecord.Slab{{Regions: regions, Z0: lo.Held, Z1: hi.Held, Z0Delta: lo.Delta, Z1Delta: hi.Delta,
			Z0Denoted: lo.Denotation(), Z1Denoted: hi.Denotation()}}}
	if err := stackedrecord.Falsify(ctx, stackedrecord.Record{Slabs: sp.Slabs}); err != nil {
		return nil, err
	}
	return sp, nil
}

// manyStack states the union as a stacked prism where interfaceOf proves every
// interface a clean nesting and no section is displaced. ok=false leaves the
// union to the BRep build.
func (b *ubBuild) manyStack(ctx context.Context) (topo.Payload, bool, error) {
	if b.many.displaced > 0 {
		return nil, false, nil
	}
	proxy := b.st.va.Proxy
	sp := stackedPrismPayload{Frame: proxy.Frame, Xform: proxy.Xform}
	for k, regions := range b.many.merged {
		lo, hi := b.levels[k], b.levels[k+1]
		sp.Slabs = append(sp.Slabs, stackedrecord.Slab{Regions: regions,
			Z0: lo.Held, Z1: hi.Held, Z0Delta: lo.Delta, Z1Delta: hi.Delta,
			Z0Denoted: lo.Denotation(), Z1Denoted: hi.Denotation()})
	}
	for k := 0; k+1 < len(sp.Slabs); k++ {
		boundary, ok, err := b.st.interfaceOf(ctx, sp.Slabs[k].Regions[0], sp.Slabs[k+1].Regions[0])
		if err != nil || !ok {
			return nil, false, err
		}
		sp.Interfaces = append(sp.Interfaces, boundary)
	}
	sp.SectionDelta = proofbound.AbsSumUpper(max(b.walk, b.st.walkInterface, b.crossing), b.cutDelta)
	if sp.SectionDelta > 0 {
		// A displaced stack bounds its centroid by the whole body's size, which
		// Verify cannot call sound. The BRep build bounds it by its integrals.
		return nil, false, nil
	}
	if err := stackedrecord.Falsify(ctx, stackedrecord.Record{Slabs: sp.Slabs, Interfaces: sp.Interfaces}); err != nil {
		return nil, false, err
	}
	return sp, true, nil
}

// classifyMany reads every cell's membership in every section, once per scene.
func (b *ubBuild) classifyMany(sc *ubScene) error {
	if sc.matter != nil {
		return nil
	}
	matter, resolved, _, err := prismcells.ClassifyRegionsApart(b.st.budget, sc.tags, sc.profiles)
	if err != nil {
		return err
	}
	if !resolved {
		return errUBMiss
	}
	sc.matter = matter
	return nil
}

// manySlabRegions merges every cell of a slab's scene into its regions. A cell
// inside no section is an enclosed void, which this build does not cover. Each
// merged loop must be one connected group of sections, and no entity of one
// group may meet an entity of another: two tangent circles close as two whole
// loops that meet at a point no loop names. A loop that meets itself is the
// section audit's to refuse.
func (b *ubBuild) manySlabRegions(sc *ubScene) ([]profileRecord, error) {
	if err := b.classifyMany(sc); err != nil {
		return nil, err
	}
	for i := range sc.profiles {
		inside := false
		for _, in := range sc.matter {
			inside = inside || in[i]
		}
		if !inside {
			return nil, errUBMiss
		}
	}
	loops, cutDelta, resolved, err := prismcells.MergeLoopsExactLineCuts(b.st.budget, sc.sketch, sc.profiles)
	if err != nil {
		return nil, err
	}
	if !resolved {
		return nil, errUBMiss
	}
	groups, tags, err := sectionGroups(b.st.budget, sc)
	if err != nil {
		return nil, err
	}
	if len(loops) != groups {
		return nil, errUBMiss
	}
	if groups > 1 {
		touch, err := prismcells.RegionContact(b.st.budget, tags)
		if err != nil {
			return nil, err
		}
		if touch {
			return nil, errUBMiss
		}
	}
	b.cutDelta = math.Max(b.cutDelta, cutDelta)
	out := make([]profileRecord, len(loops))
	for i, loop := range loops {
		area, err := classbgeom.LoopSignedArea(loop)
		if err != nil {
			return nil, err
		}
		if !(area > 0) {
			return nil, errUBMiss
		}
		out[i] = profileRecord{Outer: loop}
		if err := prismcells.AuditMergeSection(b.st.budget, prismrecord.Payload{Profile: out[i]}, out[i]); err != nil {
			return nil, err
		}
	}
	return out, nil
}

// sectionGroups joins the sections whose edges bound one cell and returns the
// number of groups, with the scene's tags naming each entity's group as its
// region. Two sections in one group are joined through area: a cell of the
// scene lies in some section, and an edge of another section on its boundary
// is either inside the first or a wall the two share.
func sectionGroups(budget *proofbound.WorkBudget, sc *ubScene) (int, map[sketch.Entity]prismcells.Origin, error) {
	parent := make([]int, len(sc.refsA))
	for i := range parent {
		parent[i] = i
	}
	find := func(x int) int {
		for parent[x] != x {
			parent[x] = parent[parent[x]]
			x = parent[x]
		}
		return x
	}
	for _, cell := range sc.profiles {
		first := -1
		for _, ring := range append([][]sketch.BoundaryEdge{cell.Outer}, cell.Holes...) {
			for _, e := range ring {
				if err := budget.Step(); err != nil {
					return 0, nil, err
				}
				origin, ok := sc.tags[e.Entity]
				if !ok {
					return 0, nil, errUBMiss
				}
				root := find(origin.Region)
				if first < 0 {
					first = root
				}
				parent[root] = first
			}
		}
	}
	groups := 0
	for i := range parent {
		if find(i) == i {
			groups++
		}
	}
	tags := make(map[sketch.Entity]prismcells.Origin, len(sc.tags))
	for e, origin := range sc.tags {
		origin.Region = find(origin.Region)
		tags[e] = origin
	}
	return groups, tags, nil
}

// manyMergedFaces records the floors, or the ceilings, of interface k as whole
// regions where two of their cells share a wall: prisms that overlap and end
// at one level split their common plane into cells. It clears the cells it
// recorded from exposed and leaves a side whose cells stand alone to the
// caller, which records one face a cell. interfaceManifold has refused every
// touch between the regions' rings that no scene vertex shows, and the merge
// refuses a vertex two rings pass.
func (b *ubBuild) manyMergedFaces(ctx context.Context, sc *ubScene, exposed []int, k int) error {
	type edgeKey struct {
		entity sketch.Entity
		t0, t1 float64
	}
	for _, side := range []int{1, -1} {
		selected := make([]bool, len(exposed))
		walked := map[edgeKey]struct{}{}
		merge := false
		for i, x := range exposed {
			if x != side {
				continue
			}
			selected[i] = true
			for _, ring := range append([][]sketch.BoundaryEdge{sc.profiles[i].Outer}, sc.profiles[i].Holes...) {
				for _, e := range ring {
					if err := b.st.budget.Step(); err != nil {
						return err
					}
					key := edgeKey{entity: e.Entity, t0: e.TStart, t1: e.TEnd}
					_, shared := walked[key]
					merge = merge || shared
					walked[key] = struct{}{}
				}
			}
		}
		if !merge {
			continue
		}
		// A corner of the recorded faces is the engine's canonical vertex,
		// which carries the charge of the cut end it reads, so the merge's own
		// cut charge adds nothing here (run's faceDelta).
		merged, resolved, err := prismcells.MergeRegionsExact(ctx, b.st.budget, sc.sketch, sc.profiles, selected)
		if err != nil {
			return err
		}
		if !resolved {
			return errUBMiss
		}
		for _, region := range merged.Regions {
			outer, holes, err := b.regionLoops(region)
			if err != nil {
				return err
			}
			if err := b.geom.AddFaceRegion(outer, holes, k, side > 0); err != nil {
				return err
			}
		}
		for i := range exposed {
			if selected[i] {
				exposed[i] = 0
			}
		}
	}
	return nil
}
