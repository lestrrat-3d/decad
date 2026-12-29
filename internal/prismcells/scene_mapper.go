package prismcells

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// Reexpression maps operand B's recorded section into operand A's frame.
// Delta accumulates the largest rounding allowance of any mapped point.
// Identity copies the record without computing new coordinates. A reflection
// reverses loop winding, so callers must rewind B's scene before classifying it.
type Reexpression struct {
	relative  prismplacement.Relative
	Identity  bool
	Reflected bool
	Delta     float64
	// exact states that every mapped point of B is proven its exact position
	// (NewChargedReexpression). Delta keeps its allowance all the same, except
	// where unrounded is set or resolveUnion's shared-wall restatement drops it.
	exact bool
	// unrounded states that mapping a point charges nothing: the analytic Cut
	// sets it from exact, since the allowance covers a rounding that the proof
	// shows did not happen.
	unrounded bool
}

// NewCutTranslationReexpression constructs the proven same-basis Cut map.
func NewCutTranslationReexpression(relative prismplacement.Relative) *Reexpression {
	return &Reexpression{relative: relative, Identity: relative.Identity, Reflected: relative.Reflection}
}

// NewReexpression composes the two placements once, so each recorded point
// rounds at the operands' relative offset rather than at their world position.
func NewReexpression(a, b prismplacement.Operand) (*Reexpression, error) {
	relative, err := prismplacement.Compose(a, b)
	if err != nil {
		return nil, err
	}
	return &Reexpression{
		relative:  relative,
		Identity:  relative.Identity,
		Reflected: relative.Reflection,
	}, nil
}

// NewChargedReexpression is NewReexpression that also charges how far the
// composed map puts b's points from their exact positions, for a pair
// ExactInPlane admits whose whole B record is lines and whole circles
// (agent-docs/prism-boolean-design.md §7). The charge is the largest such
// distance over b's mapped points, carried as the map's TransError. Every other
// pair is returned as NewReexpression maps it: one with an arc, whose sweep its
// mapped points do not bound, one with a line whose mapped ends coincide or a
// point or charge that is not finite, and one whose map is already exact. Where
// every mapped point is its exact position, the result records that. The
// solve and each segment take one budget step.
func NewChargedReexpression(budget *proofbound.WorkBudget, a, b prismrecord.Payload) (*Reexpression, error) {
	re, err := NewReexpression(a.PlacementOperand(), b.PlacementOperand())
	if err != nil || re.Identity {
		return re, err
	}
	if err := budget.Step(); err != nil {
		return nil, err
	}
	exact, ok := prismplacement.ExactInPlane(a.PlacementOperand(), b.PlacementOperand())
	if !ok {
		return re, nil
	}
	off, charged, err := positionCharge(budget, re.relative, exact, b.Profile)
	if err != nil {
		return nil, err
	}
	if charged {
		// Every mapped point was compared with its exact place, and the two lifts share one linear map, so this
		// distance replaces the bound over the whole section.
		re.relative.TransError, re.relative.TurnError, re.exact = off, 0, off == 0
	}
	return re, nil
}

// positionCharge is the largest distance of profile's mapped points from their
// exact positions. It reports false, with a zero distance, where the record is
// outside the charged class.
func positionCharge(budget *proofbound.WorkBudget, relative prismplacement.Relative,
	exact *prismplacement.InPlaneShift, profile momentinput.Profile) (float64, bool, error) {
	off, rounding := 0.0, 0.0
	// image maps one point and adds its distance to off.
	image := func(u, v float64) sectionrecord.Point2 {
		p := sectionrecord.Point2{U: u, V: v}
		held := prismplacement.Point(relative, &rounding, p)
		off = math.Max(off, exact.Residual(p, held))
		return held
	}
	for _, loop := range append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...) {
		for _, segment := range loop.Segments {
			if err := budget.Step(); err != nil {
				return 0, false, err
			}
			w, err := boundarywalk.WalkOf(segment, nil)
			if err != nil {
				return 0, false, nil //nolint:nilerr // a segment with no walk is not charged; the scene build reports it
			}
			switch {
			case w.IsLine():
				if image(w.StartU, w.StartV) == image(w.EndU, w.EndV) {
					return 0, false, nil
				}
			case w.IsCircular() && w.Closed:
				image(w.CU, w.CV)
			default:
				return 0, false, nil
			}
		}
	}
	if !proofbound.FiniteVec(r3.NewVec(off, proofbound.AbsSumUpper(rounding, off), 0)) {
		return 0, false, nil
	}
	return off, true, nil
}

// Reflection reports whether the relative map reverses loop winding.
func (re *Reexpression) Reflection() bool { return re.Reflected }

// MapPoint maps one plane-local point and charges the coordinate rounding.
// The composed map rounds at the relative offset, avoiding separate trips
// through world coordinates. prismplacement.Point charges RigidRoundAllow at
// the input coordinate and composed translation, covering both composition
// and application: roughly 48 ulps of input and 40 of translation remain below
// its allowances of roughly 110 and 55 ulps, respectively.
func (re *Reexpression) MapPoint(p sectionrecord.Point2) sectionrecord.Point2 {
	return re.place(&re.Delta, p)
}

// place is MapPoint with the rounding charged to delta, which keeps its running
// maximum. An identity keeps p, and may hold no relative map: a caller that
// proved it needs none (movedHoleCut).
func (re *Reexpression) place(delta *float64, p sectionrecord.Point2) sectionrecord.Point2 {
	if re.Identity {
		return p
	}
	if re.unrounded {
		unused := 0.0
		return prismplacement.Point(re.relative, &unused, p)
	}
	return prismplacement.Point(re.relative, delta, p)
}

// Rewind maps a reflected region and reverses each loop's walk order.
// Outer and hole indices stay fixed. RewindLoop preserves the per-kind walk
// rules, and a narrowed line's walked endpoints add their own charge.
func (re *Reexpression) Rewind(budget *proofbound.WorkBudget, region SceneProfile) (SceneProfile, float64, error) {
	rewind := func(loop LoopRecord) (LoopRecord, float64, error) {
		for _, seg := range loop.Segments {
			if c, ok := seg.(CircleSeg); ok {
				re.MapPoint(circleReach(c.Center.U, c.Center.V, c.Radius.Base()))
			}
		}
		joined, joinCharge, err := sceneLoop(loop)
		if err != nil {
			return LoopRecord{}, 0, err
		}
		rewound, charge, err := RewindLoop(budget, joined, func(p sectionrecord.Point2) (sectionrecord.Point2, error) { return re.MapPoint(p), nil })
		return rewound, math.Max(charge, joinCharge), err
	}
	outer, charge, err := rewind(region.Outer)
	if err != nil {
		return SceneProfile{}, 0, err
	}
	result := SceneProfile{Outer: outer}
	for _, hole := range region.Holes {
		rewoundHole, holeCharge, err := rewind(hole)
		if err != nil {
			return SceneProfile{}, 0, err
		}
		charge = math.Max(charge, holeCharge)
		result.Holes = append(result.Holes, rewoundHole)
	}
	return result, charge, nil
}
