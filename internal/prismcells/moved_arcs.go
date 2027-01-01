package prismcells

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/sketch"
)

// MovedArcs bounds how far the arrangement of a and b moves when each arc of b, the second operand's outer loop, is up
// to shift from the arc it denotes (ArcRadiusShift); every other wall is exact. A cut on a moved arc travels by the
// shift over the sine of the crossing angle (CrossingCharge), and a coincident span the result keeps holds its gap.
// ok is false, and the caller misses, where a cut has no charge, a span leaves the selected boundary, or a moved arc
// comes within shift of a wall of a that the arrangement neither cut nor joined it to, so that a cell could appear or
// vanish (NearMissClear). The returned distance is at least shift.
func (d SceneDelta) MovedArcs(budget *proofbound.WorkBudget, tags map[sketch.Entity]Origin, profiles, selected []*sketch.Profile,
	a, b momentinput.LoopRecord, shift float64) (float64, bool, error) {
	arcs := momentinput.LoopRecord{}
	var index []int
	for i, segment := range b.Segments {
		if _, ok := segment.(ArcSeg); ok {
			arcs.Segments, index = append(arcs.Segments, segment), append(index, i)
		}
	}
	coincident, ok, err := crossOperandEdges(budget, tags, profiles)
	if err != nil || !ok {
		return 0, false, err
	}
	d.origins, d.cells, d.shared = tags, profiles, coincident
	moved := shift
	// Only a span on a circle holds a moved arc; two straight walls are where they were read.
	if round := coincident.round(); len(round.Spans) > 0 {
		moved = proofbound.AbsSumUpper(round.Gap(), shift)
		onBoundary, err := round.OnBoundary(budget, selected)
		if err != nil || !onBoundary {
			return 0, false, err
		}
	}
	split, err := HasSplitBoundary(budget, profiles)
	if err != nil {
		return 0, false, err
	}
	if split {
		crossing, ok, err := crossingCharge(budget, tags, profiles, func(o Origin) float64 {
			if o.IsB && o.Segment < len(b.Segments) {
				if _, arc := b.Segments[o.Segment].(ArcSeg); arc {
					return shift
				}
			}
			return 0
		})
		if err != nil || !ok {
			return 0, false, err
		}
		moved = max(moved, crossing)
	}
	met, err := d.metSegments(budget)
	if err != nil {
		return 0, false, err
	}
	clear, err := NearMissClear(budget, []momentinput.LoopRecord{a}, arcs, shift,
		func(_, segment, arc int) bool {
			// NearMissClear reads an arc as its whole circle, so the swept boxes are tried first.
			return met[[2]int{segment, index[arc]}] || sweptApart(a.Segments[segment], arcs.Segments[arc], shift)
		})
	if err != nil || !clear {
		return 0, false, err
	}
	return moved, true, nil
}

// round is the part of r that lies on circle carriers.
func (r CoincidentReading) round() CoincidentReading {
	out := CoincidentReading{Edges: map[edgeSpan]Coincidence{}}
	for _, span := range r.Spans {
		if _, line := span.Named.(*sketch.Line); !line {
			out.Spans = append(out.Spans, span)
		}
	}
	for key, edge := range r.Edges {
		if _, line := key.entity.(*sketch.Line); !line {
			out.Edges[key] = edge
		}
	}
	return out
}

// sweptApart reports whether the boxes of the two segments, an arc's over the angles it turns through, stay more than
// displaced plus farHoleGap of their size apart. false says nothing.
func sweptApart(a, b momentinput.CurveSegment, displaced float64) bool {
	x, xok := sweptBox(a)
	y, yok := sweptBox(b)
	return xok && yok && boxesApart(x, y, displaced)
}

// sweptBox encloses a line, or the whole of an arc counter-clockwise from Start to End. Any other segment answers false.
func sweptBox(segment momentinput.CurveSegment) (planeBox, bool) {
	box := emptyBox()
	switch s := segment.(type) {
	case momentinput.LineSeg:
		box.add(s.Start.U, s.Start.V, 0)
		box.add(s.End.U, s.End.V, 0)
	case ArcSeg:
		pu, pv := s.Start.U-s.Center.U, s.Start.V-s.Center.V
		qu, qv := s.End.U-s.Center.U, s.End.V-s.Center.V
		r := max(math.Hypot(pu, pv), math.Hypot(qu, qv))
		slack := farHoleGap * r * r
		wide := pu*qv-pv*qu <= slack
		box.add(s.Start.U, s.Start.V, 0)
		box.add(s.End.U, s.End.V, 0)
		for _, d := range [4][2]float64{{r, 0}, {0, r}, {-r, 0}, {0, -r}} {
			after, before := pu*d[1]-pv*d[0] >= -slack, d[0]*qv-d[1]*qu >= -slack
			// Past half a turn one side is enough. Including an extreme the arc misses only widens the box.
			if after && before || wide && (after || before) {
				box.add(s.Center.U+d[0], s.Center.V+d[1], 0)
			}
		}
	default:
		return box, false
	}
	return box, true
}
