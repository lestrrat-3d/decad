package prismboolean

import (
	"context"
	"errors"

	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/stackedunion"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// StackedUnionMany joins three or more prisms of unequal sweep intervals in one
// stacked build (agent-docs/prism-boolean-design.md Part G §3 "A1 of many
// prisms"). It admits hole-free prisms on one frame and placement with no
// section displacement, whole line, circle and arc segments, and at least
// three levels whose exact order is known. matched=false with a nil error is a
// silent miss, and only cancellation returns an error. The result's planar
// faces inherit operand roles as a pair's do (§11).
func StackedUnionMany(ctx context.Context, env topo.Env, operands []*topo.Body) (*topo.Body, bool, error) {
	body, ok, err := stackedUnionMany(ctx, env, operands)
	if err == nil {
		return body, ok, nil
	}
	if errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) {
		return nil, true, err
	}
	if ctxErr := ctx.Err(); ctxErr != nil {
		return nil, true, ctxErr
	}
	// The result's own build declined it: the next route takes the set.
	return nil, false, nil
}

func stackedUnionMany(ctx context.Context, env topo.Env, operands []*topo.Body) (*topo.Body, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	if err := budget.Err(); err != nil {
		return nil, false, err
	}
	var first prismrecord.Payload
	var sections []stackedunion.Section
	of := make([]int, len(operands))
	distinct := 0
	slabs := make([]stackedrecord.Slab, len(operands))
	for i, operand := range operands {
		p, ok := operand.Payload.(prismrecord.Payload)
		if !ok || p.SurfaceResult || prismrecord.HasInset(p) || p.SectionDelta != 0 ||
			len(p.Profile.Holes) != 0 || len(p.Profile.Outer.Segments) == 0 {
			return nil, false, nil
		}
		if i == 0 {
			first = p
		} else if p.Frame != first.Frame || p.Xform != first.Xform {
			return nil, false, nil
		}
		for _, segment := range p.Profile.Outer.Segments {
			if err := budget.Step(); err != nil {
				return nil, false, err
			}
			if !wholeAnalytic(segment) {
				return nil, false, nil
			}
		}
		// Prisms of one section enter each scene once.
		of[i] = -1
		for s, have := range sections {
			same, err := momentinput.ExactLoopEqual(budget, have.Outer, p.Profile.Outer)
			if err != nil {
				return nil, false, err
			}
			if same {
				of[i] = s
				break
			}
		}
		if of[i] < 0 {
			// Each distinct section covers a slab, so their segments alone can
			// pass the build's total.
			if distinct += len(p.Profile.Outer.Segments); distinct > stackedunion.MaxManySegments {
				return nil, false, nil
			}
			of[i] = len(sections)
			sections = append(sections, stackedunion.Section{Outer: p.Profile.Outer})
		}
		slabs[i] = stackedrecord.Slab{Z0: p.Z0, Z1: p.Z1, Z0Delta: p.Z0Delta, Z1Delta: p.Z1Delta,
			Z0Denoted: p.Z0Denoted, Z1Denoted: p.Z1Denoted}
	}
	levels, ok := stackedrecord.UnionLevelsOfSlabs(slabs)
	if !ok || len(levels) < 3 {
		// Equal intervals are the one-scene union's (UnionMany).
		return nil, false, nil
	}
	reach := make([][]int, len(levels)-1)
	segments := 0
	for k := range reach {
		covered := make([]bool, len(sections))
		for i, slab := range slabs {
			if err := budget.Step(); err != nil {
				return nil, false, err
			}
			if proofarith.FloatRat(slab.Z0).Cmp(levels[k].Exact) <= 0 && proofarith.FloatRat(slab.Z1).Cmp(levels[k+1].Exact) >= 0 {
				covered[of[i]] = true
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
	payload, ok, err := stackedunion.Many(ctx, budget, first, sections, levels, reach)
	if err != nil || !ok {
		return nil, false, err
	}
	body, err := AnalyticBody(ctx, env, payload)
	if err != nil {
		return nil, false, err
	}
	if err := boolupstream.AttachUnion(ctx, body, operands); err != nil {
		return nil, false, err
	}
	return body, true, nil
}
