package prismcells

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/sketch"
)

// MaxCircleArrangementSegments is CircleSceneLimit's segment cap: 64 whole
// circles.
const MaxCircleArrangementSegments = 4 * MaxArrangementSegments

// maxArrangementPairs is the most segment pairs MaxArrangementSegments
// segments make.
const maxArrangementPairs = MaxArrangementSegments * (MaxArrangementSegments - 1) / 2

// SceneLimit bounds one private arrangement by its densified segments, counted
// apart: the pieces of whole circles, and every other segment (a line, or a
// piece of an arc).
type SceneLimit int

const (
	// StandardSceneLimit admits MaxArrangementSegments segments of any kind.
	StandardSceneLimit SceneLimit = iota
	// CircleSceneLimit also admits up to MaxCircleArrangementSegments segments
	// while the pairs that hold a segment of no whole circle stay within
	// maxArrangementPairs, the pairs StandardSceneLimit admits. The arranger
	// works on the pairs whose boxes overlap. Long lines can make every pair
	// one, which is 1.1 GB at 16,384 segments. The pieces of two whole
	// circles overlap only near the circles' crossings
	// (agent-docs/prism-boolean-design.md §10).
	CircleSceneLimit
	// BudgetedSceneLimit is CircleSceneLimit up to MaxBudgetedArrangementSegments
	// segments. Its caller must arrange the scene with an ArrangementBudget: that
	// many circles may cross in more places than CircleSceneLimit's can.
	BudgetedSceneLimit
)

// admits reports whether a scene of other segments and circle pieces is within
// the limit.
func (l SceneLimit) admits(other, circle int) bool {
	total := other + circle
	return total <= MaxArrangementSegments || l != StandardSceneLimit && total <= l.maximum() &&
		other*(other-1)/2+other*circle <= maxArrangementPairs
}

// maximum is the segment cap a refusal under the limit names.
func (l SceneLimit) maximum() int {
	switch l {
	case CircleSceneLimit:
		return MaxCircleArrangementSegments
	case BudgetedSceneLimit:
		return MaxBudgetedArrangementSegments
	}
	return MaxArrangementSegments
}

// RegionsWithinSceneLimit counts the densified segments over every region a
// private scene will hold, as RegionsWithinSegmentCap does, and reports whether
// they stay within limit.
func RegionsWithinSceneLimit(budget *proofbound.WorkBudget, limit SceneLimit, profiles ...momentinput.Profile) (int, bool, error) {
	other, circle := 0, 0
	for _, profile := range profiles {
		for _, loop := range append([]momentinput.LoopRecord{profile.Outer}, profile.Holes...) {
			for _, seg := range loop.Segments {
				if err := budget.Step(); err != nil {
					return other + circle, false, err
				}
				switch s := seg.(type) {
				case momentinput.LineSeg:
					other++
				case momentinput.CircleSeg:
					if WholeSegmentRange(s.TStart, s.TEnd) {
						circle += arcTurnSegments
					} else {
						other += CircularSegmentCount(s)
					}
				case momentinput.ArcSeg:
					other += CircularSegmentCount(s)
				default:
					return other + circle, false, nil // G4 already excluded this case.
				}
				if !limit.admits(other, circle) {
					return other + circle, false, nil
				}
			}
		}
	}
	return other + circle, true, nil
}

// CheckSceneWithinLimit is CheckSceneWithinCap under limit.
func CheckSceneWithinLimit(s *sketch.Sketch, limit SceneLimit) error {
	n := SketchSceneSegments(s)
	if n <= MaxArrangementSegments {
		return nil
	}
	circle := 0
	for _, ent := range s.Entities() {
		if _, ok := ent.(*sketch.Circle); ok {
			circle += arcTurnSegments
		}
	}
	if limit.admits(n-circle, circle) {
		return nil
	}
	return WithWorkLimit(fmt.Errorf(
		`%w: the scene's arranged entities densify to %d arranger segments against this evaluator's cap of %d; combine the sections into one profile instead of applying this op once per feature`,
		decaderr.ErrUnsupported, n, limit.maximum()), n)
}
