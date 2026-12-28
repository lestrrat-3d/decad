package stackedshell

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismshell"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

type plateEdge struct {
	from, to, inward sectionrecord.Point2
}

func (e plateEdge) box() prismshell.BossRect {
	return prismshell.BossRect{
		U0: min(e.from.U, e.to.U), U1: max(e.from.U, e.to.U),
		V0: min(e.from.V, e.to.V), V1: max(e.from.V, e.to.V),
	}
}

func plateBoxesApart(a, b prismshell.BossRect, gap float64) bool {
	return a.U0-b.U1 > gap || b.U0-a.U1 > gap || a.V0-b.V1 > gap || b.V0-a.V1 > gap
}

// plateEdges reads a closed right-angle loop of whole lines, joining pieces on
// the same carrier so the clearance gate measures the actual side length.
func plateEdges(loop sectionrecord.LoopRecord) ([]plateEdge, bool) {
	var edges []plateEdge
	for _, segment := range loop.Segments {
		line, ok := segment.(sectionrecord.LineSeg)
		if !ok {
			return nil, false
		}
		a, b := line.Start, line.End
		switch {
		case line.TStart == 0 && line.TEnd == 1:
		case line.TStart == 1 && line.TEnd == 0:
			a, b = b, a
		default:
			return nil, false
		}
		if (a.U == b.U) == (a.V == b.V) {
			return nil, false
		}
		var n sectionrecord.Point2
		switch {
		case a.U < b.U:
			n.V = 1
		case a.U > b.U:
			n.V = -1
		case a.V < b.V:
			n.U = -1
		default:
			n.U = 1
		}
		if len(edges) != 0 {
			last := &edges[len(edges)-1]
			if last.to != a {
				return nil, false
			}
			if last.inward == n {
				last.to = b
				continue
			}
		}
		edges = append(edges, plateEdge{from: a, to: b, inward: n})
	}
	if len(edges) < 4 || edges[len(edges)-1].to != edges[0].from {
		return nil, false
	}
	if last := edges[len(edges)-1]; last.inward == edges[0].inward {
		edges[0].from = last.from
		edges = edges[:len(edges)-1]
	}
	return edges, len(edges) >= 4
}

// insetPlateLoop offsets each edge towards the material on its left. At a
// left turn the exact offset carriers meet at a miter. At a right turn the
// two offset endpoints share a quarter circle about the original corner.
func insetPlateLoop(edges []plateEdge, t, orientation float64) (sectionrecord.LoopRecord, bool) {
	var out sectionrecord.LoopRecord
	first := sectionrecord.Point2{}
	end := sectionrecord.Point2{}
	turns := 0.0
	for i, edge := range edges {
		prev := edges[(i+len(edges)-1)%len(edges)].inward
		next := edge.inward
		turn := prev.U*next.V - prev.V*next.U
		turns += turn
		p := edge.from
		a := sectionrecord.Point2{U: p.U + prev.U*t, V: p.V + prev.V*t}
		b := sectionrecord.Point2{U: p.U + next.U*t, V: p.V + next.V*t}
		if turn == 0 || proofbound.ExactSumRound(a.U, p.U, prev.U*t) != 0 ||
			proofbound.ExactSumRound(a.V, p.V, prev.V*t) != 0 ||
			proofbound.ExactSumRound(b.U, p.U, next.U*t) != 0 ||
			proofbound.ExactSumRound(b.V, p.V, next.V*t) != 0 {
			return out, false
		}
		if turn > 0 {
			a = sectionrecord.Point2{U: p.U + (prev.U+next.U)*t, V: p.V + (prev.V+next.V)*t}
			b = a
		}
		if i == 0 {
			first = a
		} else {
			out.Segments = append(out.Segments, lineTo(end, a))
		}
		if turn < 0 {
			out.Segments = append(out.Segments, brepgeom.ArcPiece(p, a, b, false))
		}
		end = b
	}
	out.Segments = append(out.Segments, lineTo(end, first))
	return out, turns == 4*orientation
}

// orthogonalBossInset admits only offsets whose nonlocal features cannot meet.
// A boss must be inside the material, with its whole footprint strictly clear
// of every boundary edge's t-neighborhood.
func orthogonalBossInset(ctx context.Context, plate momentinput.Profile, bosses []prismshell.BossRect,
	t float64) (momentinput.Profile, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	var inset momentinput.Profile
	var previous []plateEdge
	for k, loop := range append([]sectionrecord.LoopRecord{plate.Outer}, plate.Holes...) {
		edges, ok := plateEdges(loop)
		if !ok {
			return inset, false, nil
		}
		for i, edge := range edges {
			if err := budget.Step(); err != nil {
				return inset, false, err
			}
			box := edge.box()
			if max(box.Width(), box.Height()) <= 2*t {
				return inset, false, nil
			}
			for j := i + 2; j < len(edges); j++ {
				if err := budget.Step(); err != nil {
					return inset, false, err
				}
				if i == 0 && j == len(edges)-1 {
					continue
				}
				if !plateBoxesApart(box, edges[j].box(), 2*t) {
					return inset, false, nil
				}
			}
			for _, other := range previous {
				if err := budget.Step(); err != nil {
					return inset, false, err
				}
				if !plateBoxesApart(box, other.box(), 2*t) {
					return inset, false, nil
				}
			}
		}
		orientation := -1.0
		if k == 0 {
			orientation = 1
		}
		rounded, ok := insetPlateLoop(edges, t, orientation)
		if !ok {
			return inset, false, nil
		}
		if k == 0 {
			inset.Outer = rounded
		} else {
			inset.Holes = append(inset.Holes, rounded)
		}
		previous = append(previous, edges...)
	}
	for _, boss := range bosses {
		inside := false
		for _, edge := range previous {
			if err := budget.Step(); err != nil {
				return inset, false, err
			}
			if !plateBoxesApart(boss, edge.box(), t) {
				return inset, false, nil
			}
			if edge.from.U > boss.U0 && (edge.from.V > boss.V0) != (edge.to.V > boss.V0) {
				inside = !inside
			}
		}
		if !inside {
			return inset, false, nil
		}
	}
	return inset, true, nil
}
