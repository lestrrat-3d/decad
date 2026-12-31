package heldmass

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// AreaOperand is one operand of a Boolean as its mesh was prepared.
type AreaOperand struct {
	Held Held
	// Src is each facet's source face and Bound its facet bound.
	Src   []int
	Bound []float64
	// Flat reports that the part of facet t inside box stands for exactly the
	// same part of the triangle on the true points of its corners, and how far
	// those lie from the held ones: t lies on a planar face, and box is clear
	// of every chord of the face's curved trims. nil reports it of no facet.
	Flat func(t int, box topo.Box) (float64, bool)
	// Slack is the mesh's area slack and Box holds the true body.
	Slack float64
	Box   topo.Box
	// Runs says which facets hold which part of Slack, or is nil.
	Runs *topo.SlackRuns
	// Stated is the area the body states.
	Stated measurement.Measurement
}

// CloseArea bounds the area of both operands' facets whose place inside or
// outside the other true body their held meshes do not show, given the bound
// of each facet. A negative bound leaves a facet out.
type CloseArea func(boundA, boundB []float64) (float64, error)

// BooleanArea reads the area of the true result of a Cut of a by b, or of
// their Union, from the areas a and b state and the held result
// (agent-docs/evaluator-design.md §9 "Area from the operands").
//
// Write P for the part of a's boundary inside b and Q for the part of b's
// inside a. The boundary of a Cut is a's less P plus Q, and that of a Union is
// both operands' less P and Q, so the true area is the stated one changed by
// the true areas of P and Q. The held meshes obey the same sums. Two things
// part the true area of P or Q from the held one. A part of a facet may lie on
// the other side of the other body than its true part does, and near bounds the
// area of all such parts. The rest is the difference between a face's true and
// held area: the edges between two faces of an operand sweep at most their
// length times the bound of their two facets, once for each face, and the
// operand's area slack is added where a facet there is not Flat, less the
// shares Runs gives to facets elsewhere. A Flat facet
// adds only what its own corners' bound moves its area, and counts with that
// bound.
//
// round bounds the area the result's rounding dropped or changed. ok is false
// when no finite reading follows. unclear is what near found.
func BooleanArea(budget *proofbound.WorkBudget, union bool, a, b AreaOperand, result Held, round float64, near CloseArea) (_ measurement.Measurement, unclear float64, ok bool, _ error) {
	return booleanArea(budget, union, false, a, b, result, round, math.Inf(1), unlimited(near))
}

// CloseAreaWithin is CloseArea that may stop once the area passes room, and then returns any value over room.
type CloseAreaWithin func(boundA, boundB []float64, room float64) (float64, error)

// UnionAreaWithin is BooleanArea of a Union for a caller that takes no reading whose bound reaches limit. ok is false
// for such a reading, and near is not called where the other terms already reach limit.
func UnionAreaWithin(budget *proofbound.WorkBudget, a, b AreaOperand, result Held, round, limit float64,
	near CloseAreaWithin) (_ measurement.Measurement, ok bool, _ error) {
	area, _, ok, err := booleanArea(budget, true, false, a, b, result, round, limit, near)
	return area, ok, err
}

func unlimited(near CloseArea) CloseAreaWithin {
	return func(boundA, boundB []float64, _ float64) (float64, error) { return near(boundA, boundB) }
}

// CommonArea reads the area of the true common part of a and b from the held
// result alone. Its boundary is P and Q of BooleanArea and nothing else, so the
// true area is the held one changed by what parts the true P and Q from the
// held ones. No operand's stated area or held area enters.
func CommonArea(budget *proofbound.WorkBudget, a, b AreaOperand, result Held, round float64, near CloseArea) (_ measurement.Measurement, unclear float64, ok bool, _ error) {
	return booleanArea(budget, false, true, a, b, result, round, math.Inf(1), unlimited(near))
}

func booleanArea(budget *proofbound.WorkBudget, union, common bool, a, b AreaOperand, result Held, round, limit float64,
	near CloseAreaWithin) (_ measurement.Measurement, unclear float64, ok bool, _ error) {
	if err := budget.SpendWork(uint64(len(result.Tris))); err != nil {
		return measurement.Measurement{}, 0, false, err
	}
	total, slop := meshArea(result)
	value := a.Stated.Value.Base() + total
	terms := []float64{a.Stated.Bound.Base(), slop, round}
	if common {
		value, terms = total, []float64{slop, round}
	}
	// A point near reads lies within both facets' bounds of the other operand,
	// and its own true point within its facet's.
	reach := proofbound.ProductUpper(2, proofbound.AbsSumUpper(largest(a.Bound), largest(b.Bound)))
	var bounds [2][]float64
	swept := 0.0
	for i, op := range [2]AreaOperand{a, b} {
		other := b.Box
		if i == 1 {
			other = a.Box
		}
		p, err := operandPatch(budget, op, other.Grown(reach))
		if err != nil {
			return measurement.Measurement{}, 0, false, err
		}
		bounds[i] = p.bounds
		swept = proofbound.AbsSumUpper(swept, p.edges)
		terms = append(terms, p.slack)
		if !common && (i == 0 || union) {
			held, heldSlop := meshArea(op.Held)
			value -= held
			terms = append(terms, heldSlop)
		}
	}
	// room is what limit leaves the close parts beside the terms already known.
	room := limit
	if !math.IsInf(limit, 1) {
		known := proofbound.AbsSumUpper(append(slices.Clone(terms), proofbound.ProductUpper(2, swept))...)
		if union {
			known = proofbound.AbsSumUpper(known, b.Stated.Bound.Base())
		}
		if room = limit - known; !(room > 0) {
			return measurement.Measurement{}, 0, false, nil
		}
	}
	unclear, err := near(bounds[0], bounds[1], room)
	if err != nil {
		return measurement.Measurement{}, 0, false, err
	}
	if union {
		value += b.Stated.Value.Base()
		terms = append(terms, b.Stated.Bound.Base())
	}
	// value is four float terms summed; charge that sum at their scale.
	scale := proofbound.AbsSumUpper(value, proofbound.ProductUpper(4, total), a.Stated.Value.Base())
	if common {
		scale = proofbound.AbsSumUpper(value, proofbound.ProductUpper(4, total))
	}
	terms = append(terms, unclear, proofbound.ProductUpper(2, swept), proofbound.SumSlop(4, scale))
	bound := proofbound.AbsSumUpper(terms...)
	if proofbound.IsNonFinite(value) || proofbound.IsNonFinite(bound) || !(value-bound > 0) || unclear > room {
		return measurement.Measurement{}, unclear, false, nil
	}
	return measurement.Measurement{Value: units.SquareMillimeters(value), Exactness: measurement.ExactnessOf(bound),
		Bound: units.SquareMillimeters(bound)}, unclear, true, nil
}

// largest is the largest of the bounds.
func largest(bounds []float64) float64 {
	out := 0.0
	for _, b := range bounds {
		out = max(out, b)
	}
	return out
}

// both is the box two boxes share. It is empty, and meets nothing, when they
// are apart.
func both(a, b topo.Box) topo.Box {
	return topo.Box{
		Lo: r3.NewVec(max(a.Lo.X, b.Lo.X), max(a.Lo.Y, b.Lo.Y), max(a.Lo.Z, b.Lo.Z)),
		Hi: r3.NewVec(min(a.Hi.X, b.Hi.X), min(a.Hi.Y, b.Hi.Y), min(a.Hi.Z, b.Hi.Z)),
	}
}

// meshArea is the float sum of m's facet areas and a bound on its rounding.
func meshArea(m Held) (float64, float64) {
	total, slop := 0.0, 0.0
	for _, t := range m.Tris {
		a, b, c := m.Verts[t[0]], m.Verts[t[1]], m.Verts[t[2]]
		total += b.Sub(a).Cross(c.Sub(a)).Len() / 2
		slop = proofbound.AbsSumUpper(slop, proofbound.FacetAreaTermSlop(a, b, c))
	}
	return total, proofbound.AbsSumUpper(slop, proofbound.SumSlop(len(m.Tris), total))
}

// edgeLength bounds the true length of the edge the held edge from p to q
// stands for, whose ends each lie within bound of theirs.
func edgeLength(p, q r3.Vec, bound float64) float64 {
	held := proofbound.DvLenUpper(proofbound.HeldDelta(p, q))
	return proofbound.AbsSumUpper(held, proofbound.ChainLengthBound(1, bound, held))
}

// patch is what an operand's facets near the other operand charge, and the
// bound each of them counts with. A facet that is not near has bound -1.
type patch struct {
	bounds       []float64
	edges, slack float64
}

// operandPatch reads the facets of op that can stand for a point of its
// boundary inside the other operand, whose true body other holds: each facet's
// bound, the area the edges between two faces sweep, each moving by its two
// facets' bounds, and the area slack they owe.
func operandPatch(budget *proofbound.WorkBudget, op AreaOperand, other topo.Box) (patch, error) {
	if err := budget.SpendWork(uint64(len(op.Held.Tris))); err != nil {
		return patch{}, err
	}
	out := patch{bounds: make([]float64, len(op.Held.Tris))}
	owesSlack := false
	type side struct {
		src   int
		bound float64
	}
	first := make(map[[2]int]side)
	for t, tri := range op.Held.Tris {
		a, b, c := op.Held.Verts[tri[0]], op.Held.Verts[tri[1]], op.Held.Verts[tri[2]]
		box := topo.BoxOf(a, b, c).Grown(op.Bound[t])
		if !box.Meets(other) {
			out.bounds[t] = -1
			continue
		}
		bound, flat := op.Bound[t], false
		if op.Flat != nil {
			if own, ok := op.Flat(t, both(box, other)); ok {
				bound, flat = min(bound, own), true
			}
		}
		out.bounds[t] = bound
		if flat {
			out.slack = proofbound.AbsSumUpper(out.slack, proofbound.PerturbedTriangleAreaAllow(a, b, c, bound))
		} else {
			owesSlack = true
		}
		for k := range 3 {
			p, q := tri[k], tri[(k+1)%3]
			u, seen := first[[2]int{q, p}]
			if !seen {
				first[[2]int{p, q}] = side{op.Src[t], bound}
				continue
			}
			if u.src != op.Src[t] {
				move := max(u.bound, bound)
				out.edges = proofbound.AbsSumUpper(out.edges,
					proofbound.ProductUpper(move, edgeLength(op.Held.Verts[p], op.Held.Verts[q], move)))
			}
		}
	}
	if owesSlack {
		out.slack = proofbound.AbsSumUpper(out.slack, op.Runs.ChargeIn(op.Held.Verts, op.Held.Tris, op.Slack, out.bounds, other))
	}
	return out, nil
}
