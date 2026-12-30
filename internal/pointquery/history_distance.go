package pointquery

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file measures a point outside a Boolean result off its operands (agent-docs/point-containment-design.md §6.2). An
// operand's distance counts only where the point of the operand it was read to certainly lies on the result. Every other
// point has no answer here.

// nearest is the nearest place of n to the walk's point, which lies outside n: off n's own record, else off the recorded
// operands, else off the body n was moved from.
func (w historyWalk) nearest(ctx context.Context, n *topo.Body) (nearestPlace, bool, error) {
	if err := w.budget.Step(); err != nil {
		return nearestPlace{}, false, err
	}
	kept, err := keptReading(ctx, w.budget, n)
	if err != nil {
		return nearestPlace{}, false, err
	}
	if place, ok, err := w.halfCutNearest(ctx, n, kept); err != nil || ok {
		return place, ok, err
	}
	if r, ok := kept.reading.(nearestReading); ok {
		return nearestOutside(w.budget, r, w.p)
	}
	kind, inputs, ok, err := boolchain.RecordedOperands(w.budget, w.src, n)
	if err != nil {
		return nearestPlace{}, false, err
	}
	switch {
	case !ok:
		return w.movedNearest(ctx, n, kept)
	case kind == meshbool.OpUnion && len(inputs) > 0:
		return w.unionNearest(ctx, inputs)
	case kind == meshbool.OpIntersect && len(inputs) == 2:
		place, ok, err := w.floorNearest(ctx, inputs[0], inputs[1])
		if err != nil || ok {
			return place, ok, err
		}
		return w.floorNearest(ctx, inputs[1], inputs[0])
	case kind == meshbool.OpCut && len(inputs) == 2:
		return w.cutNearest(ctx, inputs[0], inputs[1])
	}
	return nearestPlace{}, false, nil
}

// halfCutNearest reads half a torus off its Cut's operands, or off the body it was moved from: that reading's bound is
// the narrower one where it answers (agent-docs/coplanar-contact-design.md §29.14). ok is false for every other body,
// and where the operands do not answer, which leaves the point to the record.
func (w historyWalk) halfCutNearest(ctx context.Context, n *topo.Body, kept *keptRecord) (nearestPlace, bool, error) {
	if rp, ok := n.Payload.(revolveplan.Payload); !ok || !rp.HalfCut {
		return nearestPlace{}, false, nil
	}
	_, inputs, ok, err := boolchain.RecordedOperands(w.budget, w.src, n)
	switch {
	case err != nil:
		return nearestPlace{}, false, err
	case !ok:
		return w.movedNearest(ctx, n, kept)
	}
	return w.cutNearest(ctx, inputs[0], inputs[1])
}

// movedNearest reads the body n was moved from and carries its place forward.
func (w historyWalk) movedNearest(ctx context.Context, n *topo.Body, kept *keptRecord) (nearestPlace, bool, error) {
	move, ok := w.src.PlacementMove(n)
	if !ok {
		return nearestPlace{}, false, nil
	}
	motion, err := kept.motionOf(w.budget, n, move)
	if err != nil || !motion.ok {
		return nearestPlace{}, false, err
	}
	w.p = motion.into.carry(w.p)
	place, ok, err := w.nearest(ctx, move.Source)
	if err != nil || !ok {
		return nearestPlace{}, false, err
	}
	spread := intervaljet.Interval{Lo: -place.spread, Hi: place.spread}
	var foot [3]intervaljet.Interval
	for i, x := range vecArray(place.at) {
		foot[i] = intervaljet.Point(x).Add(spread)
	}
	place, ok = motion.into.place(place.least, foot)
	return place, ok, nil
}

// unionNearest is the least of the inputs' distances. The point lies outside each of them.
func (w historyWalk) unionNearest(ctx context.Context, inputs []*topo.Body) (nearestPlace, bool, error) {
	out := noPlace()
	for _, in := range inputs {
		place, ok, err := w.nearest(ctx, in)
		if err != nil || !ok {
			return nearestPlace{}, false, err
		}
		out = out.or(place)
	}
	return out, true, nil
}

// floorNearest measures a common part off a, one of its two inputs: the part lies inside a, so a's distance is no more
// than the part's, and equals it where a's nearest point certainly lies in b.
func (w historyWalk) floorNearest(ctx context.Context, a, b *topo.Body) (nearestPlace, bool, error) {
	place, ok, err := w.nearest(ctx, a)
	if err != nil || !ok {
		return nearestPlace{}, false, err
	}
	in, err := w.holdsBall(ctx, b, place)
	return place, in, err
}

// cutNearest measures target less tool. Outside the target, the target's distance stands where its nearest point
// certainly lies clear of the tool. Inside the target and the tool, the result lies outside the tool, so the depth in the
// tool is no more than the result's distance, and equals it where the nearest point of the tool's boundary certainly lies
// in the target.
func (w historyWalk) cutNearest(ctx context.Context, target, tool *topo.Body) (nearestPlace, bool, error) {
	at, err := w.locate(ctx, target)
	if err != nil {
		return nearestPlace{}, false, err
	}
	switch at {
	case Outside:
		place, ok, err := w.nearest(ctx, target)
		if err != nil || !ok {
			return nearestPlace{}, false, err
		}
		away := w
		away.p = pointAt(place.at)
		if where, err := away.locate(ctx, tool); err != nil || where != Outside {
			return nearestPlace{}, false, err
		}
		gap, ok, err := away.nearest(ctx, tool)
		return place, ok && gap.least.Lo > place.spread, err
	case Inside:
		place, ok, err := w.depth(ctx, tool)
		if err != nil || !ok {
			return nearestPlace{}, false, err
		}
		in, err := w.holdsBall(ctx, target, place)
		return place, in, err
	}
	return nearestPlace{}, false, nil
}

// holdsBall reports that the ball of place's spread about its point certainly lies inside n.
func (w historyWalk) holdsBall(ctx context.Context, n *topo.Body, place nearestPlace) (bool, error) {
	w.p = pointAt(place.at)
	deep, ok, err := w.depth(ctx, n)
	return ok && deep.least.Lo > place.spread, err
}

// depth is the nearest point of n's boundary to the walk's point, which lies inside n. ok is false for a body without a
// depth reading.
func (w historyWalk) depth(ctx context.Context, n *topo.Body) (nearestPlace, bool, error) {
	kept, err := keptReading(ctx, w.budget, n)
	if err != nil {
		return nearestPlace{}, false, err
	}
	r, ok := kept.reading.(depthReading)
	if !ok {
		return nearestPlace{}, false, nil
	}
	return r.depth(w.budget, w.p)
}

// depthReading is a reading that also measures a point its solid holds.
type depthReading interface {
	depth(budget *proofbound.WorkBudget, p *queryPoint) (nearestPlace, bool, error)
}

// depth is the least of the distances to the two caps and to the outline, for a point the prism certainly holds.
func (r *prismReading) depth(budget *proofbound.WorkBudget, p *queryPoint) (nearestPlace, bool, error) {
	if at, decided, err := r.locate(budget, p); err != nil || !decided || at != Inside {
		return nearestPlace{}, false, err
	}
	foot := r.into.rounded(p)
	square, side, ok, err := r.profile.rings.nearest(budget, nearPoint{u: foot[0], v: foot[1]})
	if err != nil || !ok {
		return nearestPlace{}, false, err
	}
	least, ok := square.Sqrt()
	if !ok {
		return nearestPlace{}, false, nil
	}
	under, over := foot[2].Sub(r.z0.near), r.z1.near.Sub(foot[2])
	best := intervaljet.Interval{Lo: max(0, min(least.Lo, under.Lo, over.Lo)), Hi: min(least.Hi, under.Hi, over.Hi)}
	switch best.Hi {
	case under.Hi:
		foot[2] = r.z0.near
	case over.Hi:
		foot[2] = r.z1.near
	default:
		foot[0], foot[1] = side.u, side.v
	}
	place, ok := r.into.place(best, foot)
	return place, ok, nil
}
