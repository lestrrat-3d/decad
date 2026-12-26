package tessellation

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// Disc is the closed disc a whole-circle loop bounds. Radius is an upper bound.
type Disc struct {
	Center sectionrecord.Point2
	Radius float64
}

// LoopShape is what the builder of a chorded loop knows of it beyond its
// samples. Loop is the builder's own key for the loop, Tol the tolerance it was
// chorded at and SagOf the sagitta of each outgoing chord, or nil. Disc is nil
// for any loop but a whole circle. Slack bounds how far a held sample, and the
// curve the loop denotes, lie from the recorded curve.
type LoopShape struct {
	Loop  int
	Tol   float64
	SagOf []float64
	Disc  *Disc
	Slack float64
}

// Shape is the loop's shape under the builder's key, for samples stored within
// store of the points they denote on a section displaced by at most delta.
func (c ChordSamples[F]) Shape(loop int, tol float64, store []float64, delta float64) LoopShape {
	slack := 0.0
	for _, s := range store {
		slack = math.Max(slack, s)
	}
	return LoopShape{Loop: loop, Tol: tol, SagOf: c.SagOf, Disc: c.Disc, Slack: proofbound.AbsSumUpper(slack, delta)}
}

// LoopLimits holds the tolerance each named loop must be chorded at, by the
// builder's key. A loop it does not name keeps the tolerance of its mesh.
type LoopLimits map[int]float64

// Chord is the tolerance to chord loop at in a mesh of tolerance chord.
func (l LoopLimits) Chord(loop int, chord float64) float64 {
	if limit, ok := l[loop]; ok {
		return min(chord, limit)
	}
	return chord
}

func (l LoopLimits) lower(loop int, limit float64) {
	if held, ok := l[loop]; !ok || limit < held {
		l[loop] = limit
	}
}

// RequireShapesClear is RequireLoopClearance for loops of known shapes, shape i
// being that of loop i. Its refusal names the tolerance each loop of every
// failing pair needs, so the pair order does not decide them.
func RequireShapesClear(shapes []LoopShape) func(context.Context, []SectionPoint, [][]int, []float64) error {
	return func(ctx context.Context, pts []SectionPoint, loopIdx [][]int, loopSag []float64) error {
		failures, err := loopClearanceFailures(ctx, pts, loopIdx, loopSag, shapes)
		if err != nil || len(failures) == 0 {
			return err
		}
		refusal := loopClearanceRefusal(failures[0])
		refusal.Limits = LoopLimits{}
		for _, f := range failures {
			refusal.AnyChord = refusal.AnyChord || f.ChordGate == 0
			a, b := shapes[f.LoopA], shapes[f.LoopB]
			if limit := nestedLimit(a, b, f.Floor); limit > 0 {
				refusal.Limits.lower(a.Loop, limit)
			} else if limit := nestedLimit(b, a, f.Floor); limit > 0 {
				refusal.Limits.lower(b.Loop, limit)
			} else {
				refusal.Limits.lower(a.Loop, a.Tol/2)
				refusal.Limits.lower(b.Loop, b.Tol/2)
			}
		}
		return refusal
	}
}

// nestedLimit is a tolerance finer than outer's own at which outer's chords stay
// clear of the disc of inner, or zero when there is none.
func nestedLimit(outer, inner LoopShape, floor float64) float64 {
	if outer.Disc == nil || inner.Disc == nil {
		return 0
	}
	spare := outer.Disc.Radius - proofbound.AbsSumUpper(inner.Disc.Radius, centerDistance(outer, inner),
		outer.Slack, inner.Slack, floor, floor)
	// A sixteenth of the spare pays for the rounding of the chords' distances.
	limit := freeform.DownRound(spare * 15 / 16)
	if !(limit > 0 && limit < outer.Tol) {
		return 0
	}
	return limit
}

func centerDistance(a, b LoopShape) float64 {
	return math.Hypot(a.Disc.Center.U-b.Disc.Center.U, a.Disc.Center.V-b.Disc.Center.V)
}

// shapesApart reports a proof that loops i and j stay apart while every arc
// moves straight to its chord. False decides nothing.
func shapesApart(ctx context.Context, pts []SectionPoint, a, b []int, sa, sb LoopShape, floor float64) (bool, error) {
	if sa.Disc != nil && sb.Disc != nil &&
		centerDistance(sa, sb) > proofbound.AbsSumUpper(sa.Disc.Radius, sb.Disc.Radius, sa.Slack, sb.Slack, floor) {
		return true, nil
	}
	if clear, err := discClear(ctx, pts, b, sa, sb, floor); clear || err != nil {
		return clear, err
	}
	return discClear(ctx, pts, a, sb, sa, floor)
}

// discClear reports whether the disc of round meets no chord of the other loop,
// nor any point an arc of it passes on the way to its chord. Those points lie
// within the chord's sagitta. On a whole circle they lie across the chord's line
// from the circle's center, so a disc centered on the center's side is no nearer
// to them than to the chord.
func discClear(ctx context.Context, pts []SectionPoint, loop []int, round, other LoopShape, floor float64) (bool, error) {
	if round.Disc == nil || other.Disc == nil && len(other.SagOf) != len(loop) || len(loop) < 3 {
		return false, nil
	}
	budget := pairBudget(ctx)
	c := round.Disc.Center
	gate := proofbound.AbsSumUpper(round.Disc.Radius, round.Slack, other.Slack, floor)
	for k, vertex := range loop {
		if err := budget.Step(); err != nil {
			return false, err
		}
		p, q := pts[vertex], pts[loop[(k+1)%len(loop)]]
		d := sectionPointSegmentDistance(c, p, q)
		if !(d > gate) {
			return false, nil
		}
		if other.Disc != nil && sectionTurn(p, q, c)*sectionTurn(p, q, other.Disc.Center) > 0 {
			continue
		}
		if len(other.SagOf) != len(loop) || !(d > proofbound.AbsSumUpper(gate, other.SagOf[k])) {
			return false, nil
		}
	}
	return true, nil
}
