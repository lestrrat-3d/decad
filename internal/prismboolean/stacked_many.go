package prismboolean

import (
	"context"
	"errors"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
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
// prismcells.MaxArrangementSegments together at one height, where no chain of
// pairs joins them all without a mesh. Such a set may also hold prisms drawn on
// parallel planes, which are stated in the first one's frame where every record
// has an exact image there, and displaced round prisms clear of every
// other section (displacedSections).
func StackedUnionPastCap(ctx context.Context, env topo.Env, operands []*topo.Body) (*topo.Body, bool, error) {
	return unionSet(ctx, env, operands, setRule{pastCap: true})
}

// setRule says which sets of operands one stacked build takes.
type setRule struct {
	joinedOnly bool // only a set with a body that remembers its curved source prisms
	// pastCap takes only a set past one scene's cap at some height, and there
	// also what StackedUnionPastCap names.
	pastCap bool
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
	from, err := gatherSources(budget, operands, mark, rule.pastCap)
	sources, xform, remembered := from.all, from.xform, from.remembered
	if err != nil || sources == nil || sources.count < 3 || rule.joinedOnly && (!remembered || !sources.curved) {
		return nil, false, err
	}
	all, ok, err := from.list(budget)
	if err != nil || !ok {
		return nil, false, err
	}
	slabs := all.prisms
	levels, ok := stackedrecord.UnionLevelsOfSlabs(slabs)
	if !ok || len(levels) < 2 || len(levels) == 2 && !remembered {
		// Prisms of one interval are the one-scene union's (UnionMany).
		return nil, false, nil
	}
	// Prisms of one section enter each scene once.
	var sections []stackedunion.Section
	of := make([]int, len(slabs))
	var displaced []float64 // each section's own displacement
	distinct := 0
	for i, slab := range slabs {
		of[i] = -1
		for s, have := range sections {
			same, err := momentinput.ExactLoopEqual(budget, have.Outer, slab.Regions[0].Outer)
			if err != nil {
				return nil, false, err
			}
			if same && (displaced[s] != 0 || all.displaced[i] != 0) {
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
	if err != nil || !apart || moved > 0 && !all.unionOnly() {
		return nil, false, err
	}
	var solid stackedunion.Solid
	if !all.unionOnly() {
		solid = func(k int, in func(section int) bool) bool {
			return all.holds(func(prism int) bool { return covers[k][prism] && in(of[prism]) })
		}
	}
	corners, ok, err := keptCorners(budget, operands, sources.frame)
	if err != nil || !ok {
		return nil, false, err
	}
	payload, ok, err := stackedunion.Many(ctx, budget, prismrecord.Payload{Frame: sources.frame, Xform: xform, SectionDelta: moved}, sections, levels, reach, solid, corners)
	if err != nil || !ok {
		return nil, false, err
	}
	body, err := AnalyticBody(ctx, env, payload)
	if err != nil {
		return nil, false, err
	}
	if kept, err := keepsRoundEdges(budget, operands, body); err != nil || !kept {
		return nil, false, err
	}
	return body, true, nil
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

// pastSceneCap reports whether the sections of some slab pass the standard cap
// of one scene together.
func pastSceneCap(budget *proofbound.WorkBudget, sections []stackedunion.Section, reach [][]int) (bool, error) {
	for _, slab := range reach {
		at := make([]momentinput.Profile, len(slab))
		for i, s := range slab {
			at[i] = sections[s]
		}
		if _, within, err := prismcells.RegionsWithinWorkCap(budget, at...); err != nil || !within {
			return err == nil, err
		}
	}
	return false, nil
}
