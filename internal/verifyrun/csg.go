package verifyrun

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// This file is the history containment certificate
// (agent-docs/interference-design.md §3.2, "The history certificate"): a Cut
// result's interior misses its tool's interior, so it misses the interior of
// any body the tool contains. A rail glued into the socket its own stock cut,
// whose faces coincide with the socket's, is the case: no held mesh decides
// the flush faces, but the history does. The walk reads a Boolean result's
// operation and inputs when the result denotes it exactly, mesh or analytic
// (historyWalk.expand). Containment is read from records:
//
//   - a Cut result lies in its target, an Intersect in either operand, a
//     Union in the union of its operands;
//   - a prism lies in another prism with the same frame and placement, levels
//     within the other's, and a section Sketch proves inside the other's;
//   - an analytic body lies in an analytically equal one;
//   - two prisms with one frame and placement miss each other when their
//     levels or their sections share no interior, which is how a wedge glued
//     flat on a rail is decided.

// historyMaxDepth bounds each walk; a deeper chain stays undecided.
const historyMaxDepth = 32

// historySeparated reports whether the recorded histories prove a's and b's
// interiors disjoint.
func historySeparated(ctx context.Context, history boolchain.Source, a, b *topo.Body) (bool, error) {
	w := historyWalk{ctx: ctx, history: history, budget: proofbound.NewWorkBudget(ctx)}
	wa, wb := walkBody{n: a}, walkBody{n: b}
	if apart, err := w.splitApart(wa, wb); err != nil || apart {
		return apart, err
	}
	// Two exact records of one solid in one place overlap, so the walk has nothing to find.
	if same, err := analyticBodiesEqual(w.budget, a, b); err != nil || same {
		return false, err
	}
	ok, err := w.misses(wa, wb, 0)
	if err != nil || ok {
		return ok, err
	}
	return w.misses(wb, wa, 0)
}

type historyWalk struct {
	ctx     context.Context //nolint:containedctx // per-call walk state, never stored past historySeparated.
	history boolchain.Source
	budget  *proofbound.WorkBudget
}

// splitApart reports whether a and b lie in two different pieces of one Split.
// Those are different cells of one arrangement or lie on two sides of one
// plane, so their interiors are disjoint whatever displacement their records
// carry. A piece and a Cut result both lie in their target, so each body is
// followed back through those two.
func (w historyWalk) splitApart(a, b walkBody) (bool, error) {
	splits, ok := w.history.(splitSource)
	if !ok {
		return false, nil
	}
	pieces := map[*topo.Body]walkBody{} // the piece of each Split target that a lies in
	for i, body := range [2]walkBody{a, b} {
		for range historyMaxDepth {
			if err := w.budget.Step(); err != nil {
				return false, err
			}
			body = w.resolve(body)
			if target, ok := splits.SplitTarget(body.n); ok {
				if i == 0 {
					pieces[target] = body
				} else if p, met := pieces[target]; met && p.n != body.n && p.s.equal(body.s) {
					return true, nil
				}
				body.n = target
				continue
			}
			op, inputs, ok := w.expand(body.n)
			if !ok || op != meshbool.OpCut {
				break
			}
			body.n = inputs[0]
		}
		if len(pieces) == 0 {
			return false, nil
		}
	}
	return false, nil
}

// sameSetSource is a history that also names the producers whose result is
// the same true solid as their one input: a Refine moves no vertex and only
// tightens the bound it publishes, so its result is read as its source.
type sameSetSource interface {
	SameSetProducer(n *topo.Body) (*topo.Body, bool)
}

// splitSource is a history that also names the target of the Split a body is a
// piece of. A Split consumes its target, so two pieces with one target come
// from one Split.
type splitSource interface {
	SplitTarget(n *topo.Body) (*topo.Body, bool)
}

// cutTargetSource is a history that also names the target of a CutExtrude or a
// CutRevolve on one body. The cut only removes material, so the result lies in
// that target, though it names no tool the walks could read.
type cutTargetSource interface {
	CutTarget(n *topo.Body) (*topo.Body, bool)
}

// cutTargetOf is the solid that b was cut from by one cut feature.
func cutTargetOf(history boolchain.Source, b *topo.Body) (*topo.Body, bool) {
	s, ok := history.(cutTargetSource)
	if !ok {
		return nil, false
	}
	return s.CutTarget(b)
}

// sameSetOf follows history's same-set producers back from b, a bounded
// number of steps.
func sameSetOf(history boolchain.Source, b *topo.Body) *topo.Body {
	s, ok := history.(sameSetSource)
	if !ok {
		return b
	}
	for range historyMaxDepth {
		src, ok := s.SameSetProducer(b)
		if !ok || src == nil {
			break
		}
		b = src
	}
	return b
}

// misses reports whether a's interior misses b's, read through a's history.
// a and b may carry different exact shifts (csg_shift.go).
func (w historyWalk) misses(a, b walkBody, depth int) (bool, error) {
	if depth > historyMaxDepth {
		return false, nil
	}
	a, b = w.resolve(a), w.resolve(b)
	if err := w.budget.Step(); err != nil {
		return false, err
	}
	// Every body's interior lies in the interior of its box inflated by the
	// box's own proven bound, so two such boxes with disjoint interiors keep
	// the bodies apart; the comparison is exact (measurement.BoxesDisjoint).
	// A Union's operand far from the other body is decided here.
	if boxesDisjoint(w.ctx, a, b) {
		return true, nil
	}
	// The rules below read records and history in unshifted world
	// coordinates. Moving both bodies by one vector keeps every relation, so
	// they may answer only when the shifts agree.
	same := a.s.equal(b.s)
	op, nodes, ok := w.expand(a.n)
	if !ok {
		if _, _, expands := w.expand(b.n); expands {
			return w.misses(b, a, depth+1)
		}
		return w.leafApart(a, b)
	}
	inputs := wrap(nodes, a.s)
	switch op {
	case meshbool.OpCut:
		if in, err := w.within(b, inputs[1], 0); err != nil || in {
			return in, err
		}
		if same {
			if apart, err := cutToolMeridianApart(w.ctx, w.budget, w.history, nodes[0], nodes[1], b.n); err != nil || apart {
				return apart, err
			}
			if apart, err := axialApart(w.ctx, w.budget, w.history, a.n, b.n); err != nil || apart {
				return apart, err
			}
			if apart, err := revolvePiecesApart(w.ctx, w.budget, w.history, a.n, b.n); err != nil || apart {
				return apart, err
			}
			if apart, err := boxApart(w.budget, w.history, a.n, b.n); err != nil || apart {
				return apart, err
			}
		}
		return w.misses(inputs[0], b, depth+1)
	case meshbool.OpIntersect:
		for _, part := range inputs {
			if m, err := w.misses(part, b, depth+1); err != nil || m {
				return m, err
			}
		}
		return false, nil
	case meshbool.OpUnion:
		for _, part := range inputs {
			if m, err := w.misses(part, b, depth+1); err != nil || !m {
				return false, err
			}
		}
		return true, nil
	}
	return false, nil
}

// within reports whether inner lies in outer.
func (w historyWalk) within(inner, outer walkBody, depth int) (bool, error) {
	if depth > historyMaxDepth {
		return false, nil
	}
	inner, outer = w.resolve(inner), w.resolve(outer)
	if err := w.budget.Step(); err != nil {
		return false, err
	}
	if in, err := w.leafWithin(inner, outer); err != nil || in {
		return in, err
	}
	if op, nodes, ok := w.expand(outer.n); ok {
		parts := wrap(nodes, outer.s)
		switch op {
		case meshbool.OpUnion:
			for _, part := range parts {
				if in, err := w.within(inner, part, depth+1); err != nil || in {
					return in, err
				}
			}
		case meshbool.OpIntersect:
			all := true
			for _, part := range parts {
				in, err := w.within(inner, part, depth+1)
				if err != nil {
					return false, err
				}
				all = all && in
				if !all {
					break
				}
			}
			if all {
				return true, nil
			}
		}
	}
	op, nodes, ok := w.expand(inner.n)
	if !ok {
		return false, nil
	}
	inputs := wrap(nodes, inner.s)
	switch op {
	case meshbool.OpCut:
		return w.within(inputs[0], outer, depth+1)
	case meshbool.OpIntersect:
		for _, part := range inputs {
			if in, err := w.within(part, outer, depth+1); err != nil || in {
				return in, err
			}
		}
		return false, nil
	case meshbool.OpUnion:
		for _, part := range inputs {
			if in, err := w.within(part, outer, depth+1); err != nil || !in {
				return false, err
			}
		}
		return true, nil
	}
	return false, nil
}

// expand returns body's recorded Boolean producer and inputs when the body
// denotes that operation exactly: a mesh Boolean result the chain admits
// (boolchain.Expandable), or any other Boolean result with no operation
// warning and no private shift. An analytic result's record may hold its
// section within a displacement of the set, but the set it denotes is the
// operation's exact result, which is all the walk reads.
func (w historyWalk) expand(body *topo.Body) (meshbool.OperationKind, []*topo.Body, bool) {
	return expandRecorded(w.history, body)
}

// expandRecorded is historyWalk.expand over a bare history; nil reads none.
func expandRecorded(history boolchain.Source, body *topo.Body) (meshbool.OperationKind, []*topo.Body, bool) {
	if op, inputs, ok := expandable(history, body); ok {
		return op, inputs, true
	}
	if history == nil || len(body.OperationWarnings) != 0 || body.PrivateShift != nil {
		return 0, nil, false
	}
	if _, mesh := body.Payload.(facetedrecord.Payload); mesh {
		return 0, nil, false
	}
	op, inputs, ok := history.BooleanProducer(body)
	if !ok || !arityHolds(op, inputs) {
		return 0, nil, false
	}
	return op, inputs, true
}

// leafApartOtherwise decides two leaves the shared-lift prism rule leaves
// open: by their meridians about one axis, by a prism's end-cap plane, or by
// one of a prism's frame planes (sideApart).
func (w historyWalk) leafApartOtherwise(a, b *topo.Body) (bool, error) {
	if apart, err := meridianApart(w.ctx, w.budget, a, b); err != nil || apart {
		return apart, err
	}
	if capApart(a, b) || capApart(b, a) || sideApart(a, b) || sideApart(b, a) {
		return true, nil
	}
	return axialApart(w.ctx, w.budget, w.history, a, b)
}

// leafApart decides between two records directly whether their interiors are
// disjoint: two prisms with one exact linear lift whose levels or sections,
// read in one prism's coordinates, share no interior.
//
// Bodies under different shifts are decided by the prism lift, which adds
// each shift to its prism's exact translation, and by the end-cap and slab
// separators, which add the relative shift to the other body's reach
// (planesApart); the other leaf rules read unshifted records and answer only
// under equal shifts.
func (w historyWalk) leafApart(wa, wb walkBody) (bool, error) {
	a, b := wa.n, wb.n
	same := wa.s.equal(wb.s)
	otherwise := func() (bool, error) {
		if same {
			return w.leafApartOtherwise(a, b)
		}
		// Only the plane separators read b moved relative to a; the meridian
		// and axial-section rules read unshifted records.
		return planesApart(a, b, subVec(wb.s.vec(), wa.s.vec())), nil
	}
	pa, okA := a.Payload.(prismrecord.Payload)
	pb, okB := b.Payload.(prismrecord.Payload)
	if !okA || !okB {
		return otherwise()
	}
	off, ok := liftOffsetShifted(pa, wa.s, pb, wb.s)
	if !ok {
		return otherwise()
	}
	alo, ahi := levels(pa, nil)
	blo, bhi := levels(pb, off.dz)
	if ahi.Cmp(blo) <= 0 || bhi.Cmp(alo) <= 0 {
		return true, nil
	}
	moved, ok := off.profile(pb.Profile)
	if !ok {
		return otherwise() // Sketch reads floats alone, and the plane separators read rationals
	}
	return prismcells.SectionsApart(w.ctx, w.budget, []momentinput.Profile{pa.Profile}, []momentinput.Profile{moved})
}

// prismOffset is how a second prism's section and levels read in the first
// prism's coordinates, when both share one exact linear lift: its section
// moves by (du, dv) and its levels by dz.
type prismOffset struct {
	du, dv, dz *big.Rat
}

// liftOffset reports how b reads in a's coordinates. Both prisms must hold
// their sections and levels exactly and have the same exact linear lift
// (frame axes carried by the placement basis, compared in rationals); the
// translation between them then solves exactly into a section shift and a
// level shift.
func liftOffset(a, b prismrecord.Payload) (prismOffset, bool) {
	return liftOffsetBy(a, [3]*big.Rat{new(big.Rat), new(big.Rat), new(big.Rat)},
		b, [3]*big.Rat{new(big.Rat), new(big.Rat), new(big.Rat)})
}

// liftOffsetBy is liftOffset with the exact world vectors sa and sb added to
// the prisms' lift translations: it reads the prisms as moved by them.
func liftOffsetBy(a prismrecord.Payload, sa [3]*big.Rat, b prismrecord.Payload, sb [3]*big.Rat) (prismOffset, bool) {
	if a.SurfaceResult || b.SurfaceResult || prismrecord.HasInset(a) || prismrecord.HasInset(b) {
		return prismOffset{}, false
	}
	for _, d := range []float64{a.SectionDelta, b.SectionDelta, a.Z0Delta, a.Z1Delta, b.Z0Delta, b.Z1Delta} {
		if d != 0 {
			return prismOffset{}, false
		}
	}
	la, ta := prismLift(a)
	lb, tb := prismLift(b)
	ta, tb = addVec(ta, sa), addVec(tb, sb)
	for i := range 3 {
		for k := range 3 {
			if la[i][k].Cmp(lb[i][k]) != 0 {
				return prismOffset{}, false
			}
		}
	}
	w, ok := solve(la, subVec(tb, ta))
	if !ok {
		return prismOffset{}, false
	}
	return prismOffset{du: w[0], dv: w[1], dz: w[2]}, true
}

// levels returns a prism's levels in rationals, shifted by dz when given.
func levels(p prismrecord.Payload, dz *big.Rat) (*big.Rat, *big.Rat) {
	lo, hi := ratOf(min(p.Z0, p.Z1)), ratOf(max(p.Z0, p.Z1))
	if dz != nil {
		lo.Add(lo, dz)
		hi.Add(hi, dz)
	}
	return lo, hi
}

// profile returns p moved by the offset's section shift, and false when a
// moved coordinate is not exactly a float or a segment is not a line, circle
// or arc.
func (o prismOffset) profile(p momentinput.Profile) (momentinput.Profile, bool) {
	if o.du.Sign() == 0 && o.dv.Sign() == 0 {
		return p, true
	}
	move := func(q sectionrecord.Point2) (sectionrecord.Point2, bool) {
		ru := new(big.Rat).Add(ratOf(q.U), o.du)
		rv := new(big.Rat).Add(ratOf(q.V), o.dv)
		u, _ := ru.Float64()
		v, _ := rv.Float64()
		if ratOf(u).Cmp(ru) != 0 || ratOf(v).Cmp(rv) != 0 {
			return q, false
		}
		return sectionrecord.Point2{U: u, V: v}, true
	}
	loop := func(l sectionrecord.LoopRecord) (sectionrecord.LoopRecord, bool) {
		out := sectionrecord.LoopRecord{Segments: make([]sectionrecord.CurveSegment, len(l.Segments))}
		for i, seg := range l.Segments {
			var ok bool
			switch g := seg.(type) {
			case sectionrecord.LineSeg:
				var a, b bool
				g.Start, a = move(g.Start)
				g.End, b = move(g.End)
				ok = a && b
				out.Segments[i] = g
			case sectionrecord.CircleSeg:
				g.Center, ok = move(g.Center)
				out.Segments[i] = g
			case sectionrecord.ArcSeg:
				var a, b, c bool
				g.Center, a = move(g.Center)
				g.Start, b = move(g.Start)
				g.End, c = move(g.End)
				ok = a && b && c
				out.Segments[i] = g
			default:
				ok = false
			}
			if !ok {
				return l, false
			}
		}
		return out, true
	}
	outer, ok := loop(p.Outer)
	if !ok {
		return p, false
	}
	moved := momentinput.Profile{Outer: outer}
	for _, h := range p.Holes {
		hole, ok := loop(h)
		if !ok {
			return p, false
		}
		moved.Holes = append(moved.Holes, hole)
	}
	return moved, true
}

// leafWithin decides containment between two records directly.
// Under different shifts only the prism lift answers (prismWithinShifted);
// body identity, the box fallback and analytic equality compare unshifted
// records and answer only under equal shifts.
func (w historyWalk) leafWithin(inner, outer walkBody) (bool, error) {
	same := inner.s.equal(outer.s)
	if same && inner.n == outer.n {
		return true, nil
	}
	pi, okI := inner.n.Payload.(prismrecord.Payload)
	po, okO := outer.n.Payload.(prismrecord.Payload)
	if okI && okO {
		if same {
			return prismWithin(w.ctx, w.budget, pi, po)
		}
		return prismWithinShifted(w.ctx, w.budget, pi, inner.s, po, outer.s)
	}
	if !same {
		return false, nil
	}
	return analyticBodiesEqual(w.budget, inner.n, outer.n)
}

// prismWithin reports whether prism inner lies in prism outer: one exact
// linear lift, levels held exactly with inner's within outer's after the
// offset, and a section Sketch proves inside outer's once moved by it.
func prismWithin(ctx context.Context, budget *proofbound.WorkBudget, inner, outer prismrecord.Payload) (bool, error) {
	off, ok := liftOffset(outer, inner)
	if !ok {
		return boxWithin(inner, outer), nil
	}
	ilo, ihi := levels(inner, off.dz)
	olo, ohi := levels(outer, nil)
	if ilo.Cmp(olo) < 0 || ihi.Cmp(ohi) > 0 {
		return false, nil
	}
	moved, ok := off.profile(inner.Profile)
	if !ok {
		return false, nil
	}
	return prismcells.SectionWithin(ctx, budget, []momentinput.Profile{moved}, []momentinput.Profile{outer.Profile})
}
