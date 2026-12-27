package stackedunion

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/circularbounds"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// exactBox encloses a region's outer loop in exact rationals, low corner then high.
type exactBox struct{ u, v proofbound.RatInterval }

// boxesProveApart reports whether every two of regions have outer loops in
// boxes that stand apart on one axis, which proves their closures disjoint. An
// arc is boxed over its own range, so two pieces of one circle on either side of
// a slot separate. It only proves: false says nothing, and the caller asks
// sketch (proveApart).
func boxesProveApart(budget *proofbound.WorkBudget, regions []profileRecord) (bool, error) {
	boxes := make([]exactBox, len(regions))
	for i, region := range regions {
		box, ok, err := exactLoopBox(budget, region.Outer)
		if err != nil || !ok {
			return false, err
		}
		boxes[i] = box
	}
	apart := func(a, b proofbound.RatInterval) bool { return a.Hi.Cmp(b.Lo) < 0 || b.Hi.Cmp(a.Lo) < 0 }
	for i := range boxes {
		for j := i + 1; j < len(boxes); j++ {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if !apart(boxes[i].u, boxes[j].u) && !apart(boxes[i].v, boxes[j].v) {
				return false, nil
			}
		}
	}
	return true, nil
}

// exactLoopBox is the exact box of a loop of lines, circles and arcs; ok is
// false for another segment or a coordinate that is not finite.
func exactLoopBox(budget *proofbound.WorkBudget, loop sectionrecord.LoopRecord) (exactBox, bool, error) {
	var box exactBox
	set := false
	add := func(u, v proofbound.RatInterval) {
		if !set {
			box, set = exactBox{u: u, v: v}, true
			return
		}
		box.u = proofbound.Interval(proofbound.RatMin(box.u.Lo, u.Lo), proofbound.RatMax(box.u.Hi, u.Hi))
		box.v = proofbound.Interval(proofbound.RatMin(box.v.Lo, v.Lo), proofbound.RatMax(box.v.Hi, v.Hi))
	}
	point := func(x float64) (proofbound.RatInterval, bool) {
		if math.IsNaN(x) || math.IsInf(x, 0) {
			return proofbound.RatInterval{}, false
		}
		return proofbound.PointInterval(new(big.Rat).SetFloat64(x)), true
	}
	for _, segment := range loop.Segments {
		if err := budget.Step(); err != nil {
			return box, false, err
		}
		switch s := segment.(type) {
		case sectionrecord.LineSeg:
			for _, p := range []sectionrecord.Point2{s.Start, s.End} {
				u, okU := point(p.U)
				v, okV := point(p.V)
				if !okU || !okV {
					return box, false, nil
				}
				add(u, v)
			}
		case sectionrecord.CircleSeg:
			u, v, ok := circularbounds.CircleBox(circularbounds.CircleSeg{Center: circularbounds.Point2(s.Center),
				Radius: s.Radius, CCW: s.CCW, TStart: s.TStart, TEnd: s.TEnd})
			if !ok {
				return box, false, nil
			}
			add(u, v)
		case sectionrecord.ArcSeg:
			u, v, ok := circularbounds.ArcBox(circularbounds.ArcSeg{Center: circularbounds.Point2(s.Center),
				Start: circularbounds.Point2(s.Start), End: circularbounds.Point2(s.End), TStart: s.TStart, TEnd: s.TEnd})
			if !ok {
				return box, false, nil
			}
			add(u, v)
		default:
			return box, false, nil
		}
	}
	return box, set, nil
}
