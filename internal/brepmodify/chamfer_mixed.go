package brepmodify

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/modifyselect"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// mixedCapSelection is a selection of side edges together with whole cap loops of one prism: the side edges, and the
// loops of each cap by index.
type mixedCapSelection struct {
	lateral    []*topo.Edge
	start, end []int
}

// splitMixedCapSelection reads edges as side edges of pp plus complete cap loops. ok is false for any other selection,
// including one that takes only part of a cap loop.
func splitMixedCapSelection(ctx context.Context, pp prismrecord.Payload, caps PrismCaps, edges []*topo.Edge) (mixedCapSelection, bool, error) {
	var out mixedCapSelection
	budget := proofbound.NewWorkBudget(ctx)
	corners, err := offset2d.ProfileCornerLoopsBudget(budget, pp.Profile)
	if err != nil {
		return out, false, err
	}
	rest := map[*topo.Edge]bool{}
	for _, e := range edges {
		_, _, found, err := modifyselect.MatchCorner(budget, pp, corners, e)
		if err != nil {
			return out, false, err
		}
		if found {
			out.lateral = append(out.lateral, e)
			continue
		}
		rest[e] = true
	}
	if len(out.lateral) == 0 || len(rest) == 0 {
		return out, false, nil
	}
	// At an inward turn a cap rim takes a cone, which the two calls here would build as a sharp mitre instead.
	if inward, err := turnsInward(ctx, pp.Profile); err != nil || inward {
		return out, false, err
	}
	for _, c := range []struct {
		face  *topo.Face
		loops *[]int
	}{{caps.Start, &out.start}, {caps.End, &out.end}} {
		if c.face == nil {
			continue
		}
		for li, l := range c.face.Loops {
			all := topobuild.LoopEdges(l)
			taken := 0
			for _, e := range all {
				if rest[e] {
					taken++
				}
			}
			switch taken {
			case 0:
				continue
			case len(all):
				for _, e := range all {
					delete(rest, e)
				}
				*c.loops = append(*c.loops, li)
			default:
				return out, false, nil
			}
		}
	}
	return out, len(rest) == 0, nil
}

// chamferSidesThenCaps chamfers a mixed selection as two calls: the side edges, then every edge the named cap loops
// have on that result, which includes the edges the first chamfer added to them.
func chamferSidesThenCaps(ctx context.Context, env topo.Env, b *topo.Body, call ChamferCall, sel mixedCapSelection) (Result, error) {
	first := call
	first.Edges = sel.lateral
	mid, err := Chamfer(ctx, env, b, first)
	if err != nil {
		return Result{}, err
	}
	caps := CapsOf(mid.Body)
	second := call
	second.Edges = nil
	for _, c := range []struct {
		face  *topo.Face
		loops []int
	}{{caps.Start, sel.start}, {caps.End, sel.end}} {
		for _, li := range c.loops {
			second.Edges = append(second.Edges, topobuild.LoopEdges(c.face.Loops[li])...)
		}
	}
	return Chamfer(ctx, env, mid.Body, second)
}

// turnsInward reports a corner of profile at which the material turns away from itself: a walk that turns right, since
// the material lies on the left of every loop's walk.
func turnsInward(ctx context.Context, profile momentinput.Profile) (bool, error) {
	loops, err := offset2d.ProfileCornerLoopsBudget(proofbound.NewWorkBudget(ctx), profile)
	if err != nil {
		return false, err
	}
	for _, loop := range loops {
		n := len(loop.Walks)
		for i, b := range loop.Walks {
			a := loop.Walks[(i+n-1)%n]
			cross := a.TanOutU*b.TanInV - a.TanOutV*b.TanInU
			if cross < -1e-9*math.Hypot(a.TanOutU, a.TanOutV)*math.Hypot(b.TanInU, b.TanInV) {
				return true, nil
			}
		}
	}
	return false, nil
}
