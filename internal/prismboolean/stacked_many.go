package prismboolean

import (
	"context"
	"errors"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/stackedunion"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// StackedUnionMany joins three or more bodies in one stacked build
// (agent-docs/prism-boolean-design.md Part G §3 "A1 of many prisms"). It admits
// hole-free prisms on one frame and placement with no section displacement,
// whole line, circle and arc segments, and at least three levels whose exact
// order is known. An operand that remembers the prisms it was joined from
// (SourcePrisms) stands for those prisms, and a set with one may share a single
// interval. matched=false with a nil error is a silent miss, and only
// cancellation returns an error. The result's planar faces inherit operand
// roles as a pair's do (§11).
func StackedUnionMany(ctx context.Context, env topo.Env, operands []*topo.Body) (*topo.Body, bool, error) {
	return unionSet(ctx, env, operands, setRule{})
}

// StackedUnionPastCap is StackedUnionMany for a set whose distinct sections pass
// prismcells.MaxArrangementSegments together where they meet at one level, so
// that no chain of pairs joins them all without a mesh. Such a set may also hold
// prisms drawn on parallel planes, which are stated in the first one's frame
// where every record has an exact image there.
func StackedUnionPastCap(ctx context.Context, env topo.Env, operands []*topo.Body) (*topo.Body, bool, error) {
	return unionSet(ctx, env, operands, setRule{pastCap: true})
}

// StackedUnionDisplaced is StackedUnionMany for a set with displaced round prisms
// among its operands, each clear of every other section (displacedSections), on
// one plane or on parallel ones, as StackedUnionPastCap states them. Its faces
// inherit nothing here: the caller names them (boolupstream.AttachWhole).
func StackedUnionDisplaced(ctx context.Context, env topo.Env, operands []*topo.Body) (*topo.Body, bool, error) {
	body, ok, err := stackedUnion(ctx, env, operands, exprUnion, setRule{displaced: true})
	if err != nil || !ok {
		return nil, false, err
	}
	boolupstream.CarryRounding(body, operands...)
	return body, true, nil
}

// GroupByLastJoin is the prism group that joining operands in halves ends with
// (agent-docs/prism-boolean-design.md §4.8), built by its last join alone: each
// half enters as one record of its own circles. operands are two or more prisms of
// one whole circle, on one frame, placement and interval, that the caller proved
// clear of each other. matched=false with a nil error is a silent miss, and only
// cancellation returns an error.
func GroupByLastJoin(ctx context.Context, env topo.Env, operands []*topo.Body) (*topo.Body, bool, error) {
	half := (len(operands) + 1) / 2
	left, ok := circleGroup(operands[:half])
	if !ok {
		return nil, false, ctx.Err()
	}
	right, ok := circleGroup(operands[half:])
	if !ok {
		return nil, false, ctx.Err()
	}
	payload, ok, err := TryGroupUnion(ctx, left, right)
	if err != nil || !ok {
		return nil, false, ctx.Err()
	}
	body, err := AnalyticBody(ctx, env, payload)
	if err != nil {
		return nil, false, ctx.Err()
	}
	return body, true, nil
}

// JoinsAsCircles reports whether operands are as GroupByLastJoin takes them, apart
// from the proof that they are clear of each other.
func JoinsAsCircles(operands []*topo.Body) bool {
	_, ok := circleGroup(operands)
	return ok && len(operands) >= 2
}

// circleGroup is the record of operands as one prism group, or the one operand's
// own.
func circleGroup(operands []*topo.Body) (topo.Payload, bool) {
	if len(operands) == 0 {
		return nil, false
	}
	first, ok := operands[0].Payload.(prismrecord.Payload)
	if !ok {
		return nil, false
	}
	slab := stackedrecord.Slab{Z0: first.Z0, Z1: first.Z1, Z0Denoted: first.Z0Denoted, Z1Denoted: first.Z1Denoted}
	displaced := 0.0
	for _, operand := range operands {
		p, ok := operand.Payload.(prismrecord.Payload)
		if !ok || p.Frame != first.Frame || p.Xform != first.Xform || len(p.Profile.Holes) != 0 || len(p.Profile.Outer.Segments) != 1 ||
			!prismplacement.UnionZIntervalMatches(first.PlacementOperand(), p.PlacementOperand()) {
			return nil, false
		}
		if circle, ok := p.Profile.Outer.Segments[0].(momentinput.CircleSeg); !ok || !wholeAnalytic(circle) {
			return nil, false
		}
		displaced = max(displaced, p.SectionDelta)
		slab.Z0Delta, slab.Z1Delta = max(slab.Z0Delta, p.Z0Delta), max(slab.Z1Delta, p.Z1Delta)
		slab.Regions = append(slab.Regions, p.Profile)
	}
	if len(operands) == 1 {
		return first, true
	}
	return stackedrecord.Payload{Slabs: []stackedrecord.Slab{slab}, Frame: first.Frame, Xform: first.Xform, SectionDelta: displaced}, true
}

// setRule says which sets of operands one stacked build takes.
type setRule struct {
	// joinedOnly takes only a set with a body that remembers its curved source
	// prisms.
	joinedOnly bool
	// wide takes with joinedOnly also what gatherSources' narrow leaves out:
	// parallel planes, placements, holes and displaced round prisms.
	wide bool
	// byLevel keeps circular splits in the slabs that need them.
	byLevel bool
	// pastCap takes only a set past one scene's cap at some level, and there
	// also what StackedUnionPastCap names.
	pastCap bool
	// displaced takes only a set with a displaced round prism (displacedRound).
	displaced bool
	// roundWall takes a round prism less a prism that opens its wall (CutRoundWall).
	roundWall bool
}

func unionSet(ctx context.Context, env topo.Env, operands []*topo.Body, rule setRule) (*topo.Body, bool, error) {
	body, ok, err := stackedUnion(ctx, env, operands, exprUnion, rule)
	if err != nil || !ok {
		return nil, err != nil, err
	}
	if err := boolupstream.AttachUnion(ctx, body, operands); err != nil {
		return nil, true, err
	}
	return body, true, nil
}

// RebuildStacked runs op on a pair where at least one operand remembers the
// prisms it was built from, by building the result from all of them again
// (Part G §3 "A1 from remembered sources", "Cut and Intersect from remembered
// sources"). Prisms of straight walls alone are left to the pair's own routes,
// which join boxes round a void exactly. ok=false with a nil error is a silent
// miss, and only cancellation returns an error. The caller attributes the
// result's faces.
func RebuildStacked(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	mark, ok := exprMark(op)
	if !ok {
		return nil, false, nil
	}
	return stackedUnion(ctx, env, []*topo.Body{a, b}, mark, setRule{joinedOnly: true})
}

// RebuildWide is RebuildStacked for the prisms that it leaves out: on parallel
// planes, under different placements, with holes, or round and displaced. The
// caller tries it after every other exact route, whose results state more of
// what the operands recorded.
func RebuildWide(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body, byLevel bool) (*topo.Body, bool, error) {
	mark, ok := exprMark(op)
	if !ok {
		return nil, false, nil
	}
	return stackedUnion(ctx, env, []*topo.Body{a, b}, mark, setRule{joinedOnly: true, wide: true, byLevel: byLevel})
}

// CutStackedMany removes every tool from target in one stacked build, when
// target is a turned solid or remembers the prisms it was built from (Part G §3
// "Cut by several tools"). Two tools may touch or overlap: the result is target
// less their union. A stack of one outer outline is left to the pair routes,
// which keep it a stack. matched=false with a nil error is a silent miss, and
// only cancellation returns an error. The result's planar faces inherit
// operand roles as a pair's do (§11).
func CutStackedMany(ctx context.Context, env topo.Env, target *topo.Body, tools []*topo.Body) (*topo.Body, bool, error) {
	switch p := target.Payload.(type) {
	case revolveplan.Payload, breprecord.Payload:
	case stackedrecord.Payload:
		if len(p.OuterRuns()) == 1 {
			return nil, false, nil
		}
	default:
		return nil, false, nil
	}
	operands := append([]*topo.Body{target}, tools...)
	body, ok, err := stackedUnion(ctx, env, operands, exprCut, setRule{joinedOnly: true})
	if err != nil || !ok {
		return nil, false, err
	}
	if err := boolupstream.AttachCut(ctx, body, target, tools); err != nil {
		return nil, false, err
	}
	if err := RememberSources(ctx, meshbool.OpCut, body, operands); err != nil {
		return nil, false, err
	}
	return body, true, nil
}

func stackedUnion(ctx context.Context, env topo.Env, operands []*topo.Body, mark int, rule setRule) (*topo.Body, bool, error) {
	body, ok, err := buildStackedUnion(ctx, env, operands, mark, rule)
	if err == nil {
		return body, ok, nil
	}
	if errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) {
		return nil, false, err
	}
	// The result's own build declined it: the next route takes the set.
	return nil, false, ctx.Err()
}

func buildStackedUnion(ctx context.Context, env topo.Env, operands []*topo.Body, mark int, rule setRule) (*topo.Body, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	if err := budget.Err(); err != nil {
		return nil, false, err
	}
	planes := rule.pastCap || rule.displaced || rule.wide || rule.roundWall // a keyway is drawn on a plane of its own
	from, err := gatherSources(budget, operands, mark, planes, rule.displaced || rule.wide, rule.joinedOnly && !rule.wide, turnedPassOf(ctx))
	sources, xform, remembered := from.all, from.xform, from.remembered
	if err != nil || sources == nil || sources.count < 3 && !sources.sector && !rule.roundWall || rule.joinedOnly && (!remembered || !sources.curved) {
		return nil, false, err
	}
	if sources.moved && !rule.displaced && !rule.wide {
		return nil, false, nil // the caller keeps no recipe for the operations that refuse a displaced record
	}
	all, ok, err := from.list(budget)
	if err != nil || !ok {
		return nil, false, err
	}
	slabs := all.prisms
	if rule.roundWall && !opensRoundWall(slabs) {
		return nil, false, nil
	}
	levels, ok := stackedrecord.UnionLevelsOfSlabs(slabs)
	if !ok || len(levels) < 2 || len(levels) == 2 && !remembered {
		// Prisms of one interval are the one-scene union's (UnionMany).
		return nil, false, nil
	}
	// Prisms of one section enter each scene once.
	var sections []stackedunion.Section
	of := make([]int, len(slabs))
	var displaced []float64 // each section's own displacement
	var rounded []float64   // each section's radius charge (SourcePrisms.rounding)
	distinct := 0
	for i, slab := range slabs {
		of[i] = -1
		for s, have := range sections {
			same, err := momentinput.ExactLoopEqual(budget, have.Outer, slab.Regions[0].Outer)
			if err != nil {
				return nil, false, err
			}
			if same && (displaced[s] != 0 || all.displaced[i] != 0 || rounded[s] != 0 || all.rounded[i] != 0) {
				// Equal records can denote two circles a ledge apart.
				return nil, false, nil
			}
			if same {
				of[i] = s
				break
			}
		}
		if of[i] < 0 {
			// Each distinct section covers a slab, so their segments alone can
			// pass the build's total.
			if distinct += len(slab.Regions[0].Outer.Segments); distinct > stackedunion.MaxManySegments {
				return nil, false, nil
			}
			of[i] = len(sections)
			sections = append(sections, slab.Regions[0])
			displaced = append(displaced, all.displaced[i])
			rounded = append(rounded, all.rounded[i])
		}
	}
	reach := make([][]int, len(levels)-1)
	covers := make([][]bool, len(reach)) // which prisms cover each slab
	segments := 0
	for k := range reach {
		covers[k] = make([]bool, len(slabs))
		covered := make([]bool, len(sections))
		for i, slab := range slabs {
			if err := budget.Step(); err != nil {
				return nil, false, err
			}
			if proofarith.FloatRat(slab.Z0).Cmp(levels[k].Exact) <= 0 && proofarith.FloatRat(slab.Z1).Cmp(levels[k+1].Exact) >= 0 {
				covers[k][i], covered[of[i]] = true, true
			}
		}
		for s, in := range covered {
			if in {
				if segments += len(sections[s].Outer.Segments); segments > stackedunion.MaxManySegments {
					return nil, false, nil
				}
				reach[k] = append(reach[k], s)
			}
		}
	}
	if rule.pastCap {
		if past, err := pastSceneCap(budget, sections, reach); err != nil || !past {
			return nil, false, err
		}
	}
	moved, apart, err := displacedSections(budget, sections, displaced)
	if err != nil || !apart || rule.displaced && moved == 0 || moved > 0 && !all.unionOnly() {
		return nil, false, err
	}
	rounding := 0.0
	for s, own := range rounded {
		if own == 0 {
			continue
		}
		rounding = max(rounding, own)
		for j, other := range sections {
			if j == s {
				continue
			}
			margin := proofbound.AbsSumUpper(own, rounded[j], displaced[j])
			if apart, err := circlesClearOf(budget, sections[s], loopsOf(other), margin); err != nil || !apart {
				return nil, false, err
			}
		}
	}
	var solid stackedunion.Solid
	if !all.unionOnly() {
		solid = func(k int, in func(section int) bool) bool {
			return all.holds(func(prism int) bool { return covers[k][prism] && in(of[prism]) })
		}
	}
	corners, ok, err := keptCorners(budget, operands, sources.frame, xform)
	if err != nil || !ok {
		return nil, false, err
	}
	// The first build cuts a circle's wall at every vertex on it, at every
	// height. Where that splits a rim an operand's selectors name, the second
	// cuts each wall by level (Part G §3 "Kept edges"). A body with a sector takes
	// the second alone, so a lug on its wall leaves the wall below and above whole.
	for _, byLevel := range []bool{false, true} {
		if (sources.sector || rule.byLevel) && !byLevel {
			continue
		}
		payload, ok, err := stackedunion.Many(ctx, budget, prismrecord.Payload{Frame: sources.frame, Xform: xform}, sections, displaced, levels, reach, solid, corners, byLevel)
		if err != nil || !ok {
			return nil, false, err
		}
		if rule.roundWall {
			joined, ok := joinRoundWall(payload)
			if !ok {
				return nil, false, nil
			}
			payload = joined
		}
		payload, ok, err = chargeRadius(budget, payload, rounding)
		if err != nil || !ok {
			return nil, false, err
		}
		body, err := AnalyticBody(ctx, env, payload)
		if err != nil && byLevel && ctx.Err() == nil {
			return nil, false, nil // a record the second build does not close keeps the mesh path
		}
		if err != nil {
			return nil, false, err
		}
		kept, err := keepsRoundEdges(budget, operands, body)
		if err != nil {
			return nil, false, err
		}
		if kept {
			return body, true, nil
		}
	}
	return nil, false, nil
}

// displacedSections is the largest displacement among the sections, and whether
// each displaced one, a whole circle, keeps clear of every other section by more
// than both displacements (prismcells.CircleClear). Moving every circle to its
// denoted place then crosses no outline, so the cells and loops of the recorded
// sections are those of the denoted ones.
func displacedSections(budget *proofbound.WorkBudget, sections []stackedunion.Section, displaced []float64) (float64, bool, error) {
	largest := 0.0
	for i, own := range displaced {
		if own == 0 {
			continue
		}
		largest = max(largest, own)
		circle, ok := sections[i].Outer.Segments[0].(momentinput.CircleSeg)
		if !ok {
			return 0, false, nil
		}
		for j, other := range sections {
			if j == i || j < i && displaced[j] != 0 {
				continue
			}
			apart, err := prismcells.CircleClear(budget, circle, other.Outer, proofbound.AbsSumUpper(own, displaced[j]))
			if err != nil || !apart {
				return 0, false, err
			}
		}
	}
	return largest, true, nil
}

// pastSceneCap reports whether the sections that meet at some level, those of the
// slab below it and of the slab above, pass the standard cap of one scene
// together. A pair's interface scene holds both sides.
func pastSceneCap(budget *proofbound.WorkBudget, sections []stackedunion.Section, reach [][]int) (bool, error) {
	for k := range max(1, len(reach)-1) {
		meet := slices.Clone(reach[k])
		if k+1 < len(reach) {
			for _, s := range reach[k+1] {
				if !slices.Contains(reach[k], s) {
					meet = append(meet, s)
				}
			}
		}
		at := make([]momentinput.Profile, len(meet))
		for i, s := range meet {
			at[i] = sections[s]
		}
		if _, within, err := prismcells.RegionsWithinWorkCap(budget, at...); err != nil || !within {
			return err == nil, err
		}
	}
	return false, nil
}
