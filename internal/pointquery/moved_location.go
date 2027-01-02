package pointquery

import (
	"math/big"
	"reflect"

	"github.com/lestrrat-3d/decad/internal/cavityrecord"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/pipejoin"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// This file carries a query point back through a placement, so that a moved Boolean result answers as its source does
// (agent-docs/point-containment-design.md §8.2).

// queryPoint is a point of space: a float point, or the exact image of another query point under by. near encloses it. Its
// exact coordinates are worked out at the first question for them. One query owns it, so it is not shared.
type queryPoint struct {
	near  [3]intervaljet.Interval
	world r3.Vec
	from  *queryPoint
	by    *partMap
	known ratVec
}

func pointAt(p r3.Vec) *queryPoint {
	return &queryPoint{near: [3]intervaljet.Interval{intervaljet.Point(p.X), intervaljet.Point(p.Y), intervaljet.Point(p.Z)}, world: p}
}

func (q *queryPoint) rat() ratVec {
	if q.known[0] == nil {
		if q.by == nil {
			q.known = exactVec(q.world)
		} else {
			q.known = q.by.exact(q.from)
		}
	}
	return q.known
}

// carry is p in the coordinates m carries into.
func (m *partMap) carry(p *queryPoint) *queryPoint {
	return &queryPoint{near: m.rounded(p), from: p, by: m}
}

// Move is the recorded operation that made a body as the image of Source: a Transform or a mirror, or a copy of either.
// Mirrored is set for an operation that names a mirror plane, and Copied for one that leaves its source live.
type Move struct {
	Source           *topo.Body
	Mirrored, Copied bool
}

// History is the operation history a point is located through.
type History interface {
	boolchain.RecordedSource
	// PlacementMove reports the operation that made n by moving another body. ok is false for any other producer.
	PlacementMove(n *topo.Body) (move Move, ok bool)
}

// keptMotion is what a body's reading keeps of the map to the body it was moved from. ok is false where the two records do
// not state one.
type keptMotion struct {
	into partMap
	ok   bool
}

// motionOf is the map that carries a point of n's space into the space of the body it was moved from, made and kept at the
// first call. Each warning it reads charges budget one step.
func (k *keptRecord) motionOf(budget *proofbound.WorkBudget, n *topo.Body, move Move) (*keptMotion, error) {
	if kept := k.motion.Load(); kept != nil {
		return kept, nil
	}
	if err := budget.SpendWork(uint64(len(n.OperationWarnings)) + 1); err != nil {
		return nil, err
	}
	var out keptMotion
	if n.PrivateShift == nil && boolchain.WarningsMoveNoGeometry(n) {
		out.into, out.ok = readMotion(n.Payload, move)
	}
	// A mirrored join is recorded as a mirror too. It keeps its source's placement, so its map does not reflect. A Transform
	// may reflect without being recorded as a mirror.
	out.ok = out.ok && (!move.Mirrored || out.into.det.Sign() < 0)
	k.motion.Store(&out)
	return &out, nil
}

// readMotion reads the exact map between two bodies whose records are one apart from their placement. A record's solid is
// the image of one local solid under its placement, read as exact rationals, so the map takes one placement back and the
// other forward. The solid of a mesh follows the float delta that its vertices were moved by, or the exact rotation its
// copy denotes.
func readMotion(moved topo.Payload, move Move) (partMap, bool) {
	switch to := moved.(type) {
	case facetedrecord.Payload:
		from, ok := move.Source.Payload.(facetedrecord.Payload)
		if !ok {
			return partMap{}, false
		}
		return meshMotion(from, to, move)
	case breprecord.Payload, stackedrecord.Payload, revolveinset.Payload, revolveinset.Bored, revolveinset.Floored, pipejoin.Payload,
		cavityrecord.Payload, boolchain.BooleanRecord: // a bored shaft, crossing bars or a bored pipe
		if reflect.TypeOf(moved) != reflect.TypeOf(move.Source.Payload) {
			return partMap{}, false
		}
		return motionBetween(move.Source.Payload.Transform(), moved.Transform())
	case revolveplan.Payload:
		// Only a ring's Union and half a torus leave a point open that their operands decide (locateExact); every other
		// Revolve stays unread.
		from, ok := move.Source.Payload.(revolveplan.Payload)
		if !ok {
			return partMap{}, false
		}
		ring, half := from.ArcCapSides && to.ArcCapSides, from.HalfCut && to.HalfCut
		if !ring && !half || from.OriginRest != to.OriginRest {
			return partMap{}, false
		}
		return motionBetween(from.Xform, to.Xform)
	}
	return partMap{}, false
}

func meshMotion(from, to facetedrecord.Payload, move Move) (partMap, bool) {
	if line := to.CopyLineage; move.Copied && line != nil && line.Direct && line.Source == move.Source {
		if line.Exact != nil {
			return newPartMap(line.Exact.Linear(), line.Exact.Translation())
		}
		if !to.ExactPlaced {
			return placementMap(line.Motion)
		}
	}
	if move.Copied && to.ExactPlaced {
		return partMap{}, false // this copy may denote an exact rotation that is not kept
	}
	delta, err := facetedrecord.PlacementDelta(from.Xform, to.Xform)
	if err != nil || from.Xform == to.Xform && delta != r3.Identity() {
		return partMap{}, false // an unchanged copy applies no delta, and another motion too small to see does
	}
	return placementMap(delta)
}

func placementMap(t r3.Transform) (partMap, bool) {
	matrix, err := massmoment.PlacementRotation(t)
	offset := exactVec(t.Translation())
	if err != nil || !finiteRatVec(offset) {
		return partMap{}, false
	}
	return newPartMap(matrix, offset)
}

// motionBetween is the map to·from⁻¹ of two placements of one local solid.
func motionBetween(from, to r3.Transform) (partMap, bool) {
	a, ok := placementMap(from)
	if !ok {
		return partMap{}, false
	}
	b, err := massmoment.PlacementRotation(to)
	offset := exactVec(to.Translation())
	if err != nil || !finiteRatVec(offset) {
		return partMap{}, false
	}
	var matrix [3][3]*big.Rat
	for i := range matrix {
		for j := range matrix[i] {
			sum := new(big.Rat)
			for k := range 3 {
				sum.Add(sum, proofbound.RatMul(b[i][k], a.adjugate[k][j]))
			}
			matrix[i][j] = sum.Quo(sum, a.det)
		}
	}
	for i, row := range matrix {
		offset[i] = new(big.Rat).Sub(offset[i], dot(row, a.offset))
	}
	return newPartMap(matrix, offset)
}
