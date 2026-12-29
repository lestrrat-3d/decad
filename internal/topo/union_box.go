package topo

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// UnionPayload is implemented by a payload that can say its body is the Union of two bodies.
type UnionPayload interface {
	// OperandBoxes are the boxes the two true operands lie in, and ok is false where the payload does not say.
	OperandBoxes() (boxes [2]measurement.Box, ok bool)
}

// unionBox is b's box where b is a Union whose operands' boxes are known. A Union's true box is the hull of its operands'
// true ones, so no surface patch says more (agent-docs/faceted-vertex-bounds-design.md §3.2.5, "Quick reading"). That
// holds only for the Boolean's own check, which has a quick reading, so a check without one ends this.
func (b *Body) unionBox() (measurement.Box, bool) {
	union, ok := b.Payload.(UnionPayload)
	if !ok || b.Wide != nil {
		return measurement.Box{}, false
	}
	for _, c := range b.SurfaceChecks() {
		if c.quick == nil {
			return measurement.Box{}, false
		}
	}
	operands, ok := union.OperandBoxes()
	if !ok {
		return measurement.Box{}, false
	}
	by := max(hullCornerBound(b.Bounds.Min, operands[0].Min, operands[1].Min, operands),
		hullCornerBound(b.Bounds.Max.Scale(-1), operands[0].Max.Scale(-1), operands[1].Max.Scale(-1), operands))
	if proofbound.IsNonFinite(by) {
		return measurement.Box{}, false
	}
	box := b.Bounds
	if by > box.Bound.Base() {
		box.Bound, box.Exactness = units.Millimeters(by), measurement.Approximate
	}
	return box, true
}

// hullCornerBound is at least how far held lies from the least corner of the hull of two boxes, whose own least corners
// lie within the boxes' bounds of p and q. The least of two numbers moves no farther than the one of them that moves more,
// and an operand proven to lie past the other one along an axis does not move it at all. The corner is off by still along
// the axes that no operand moves, and by off and the operands' moves together along the others.
func hullCornerBound(held, p, q r3.Vec, boxes [2]measurement.Box) float64 {
	byP, byQ := boxes[0].Bound.Base(), boxes[1].Bound.Base()
	// The difference of two corners is rounded, and is then no more than its next float.
	apart := proofbound.UpRound(proofbound.AbsSumUpper(byP, byQ))
	var still, off [3]float64
	var movesP, movesQ float64
	for i, x := range [3][3]float64{{held.X, p.X, q.X}, {held.Y, p.Y, q.Y}, {held.Z, p.Z, q.Z}} {
		miss := proofbound.UpRound(math.Abs(x[0] - min(x[1], x[2])))
		byBoth := [2]float64{byP, byQ}
		if x[1]-x[2] > apart {
			byBoth[0] = 0
		}
		if x[2]-x[1] > apart {
			byBoth[1] = 0
		}
		if byBoth == [2]float64{} {
			still[i] = miss
			continue
		}
		off[i], movesP, movesQ = miss, max(movesP, byBoth[0]), max(movesQ, byBoth[1])
	}
	moved := proofbound.AbsSumUpper(proofbound.BoxRadius(off), proofbound.BoxRadius([3]float64{movesP, movesQ, 0}))
	return proofbound.BoxRadius([3]float64{proofbound.BoxRadius(still), moved, 0})
}
