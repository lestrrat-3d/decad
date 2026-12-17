package prismcells

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/sketch"
)

// cornersProven reports whether the scene proves a straight span that was found
// at stated vertices (lineCorners). Both records must hold it (recordedLineSpan).
// Each end must be a recorded corner of one of the two lines, and the cut Sketch
// made there must be that corner (cutAtCorner). That holds for a vertex equal to
// the corner too, because another cut can round to the same floats. It only
// takes a found partner back.
func cornersProven(budget *proofbound.WorkBudget, tags map[sketch.Entity]Origin, span CoincidentSpan) (bool, error) {
	named, okNamed := span.Named.(*sketch.Line)
	losing, okLosing := span.Losing.(*sketch.Line)
	if !okNamed || !okLosing || !recordedLineSpan(named, losing, span) {
		return false, nil
	}
	a, b, _ := recordedEnds(named, losing, span)
	for i, corner := range [2][2]float64{a, b} {
		if !naturalEnd(span.NamedT[i]) && !naturalEnd(span.LosingT[i]) {
			return false, nil
		}
		if ok, err := cutAtCorner(budget, tags, corner); err != nil || !ok {
			return false, err
		}
	}
	return true, nil
}

// naturalEnd reports whether a line's parameter t is one of its own ends.
func naturalEnd(t float64) bool { return t == 0 || t == 1 }

// cutAtCorner reports whether every cut that Sketch can have joined with the
// recorded corner p lies at p. A vertex is one point for all cuts within
// Sketch's joining distance, so a line that ends at the vertex of p can be cut
// beside p by a third entity. The corner is the cut where each entity of the
// scene either is farther than weldReach from p or is a straight line through p
// whose own ends are p or farther than that. Any event of those lines near p is
// then p itself. An arc near p, and a distance that cannot be read, refuse.
// tags must hold every entity of the scene. It spends one step per entity
// before it looks at the first one, so the work does not depend on their order.
func cutAtCorner(budget *proofbound.WorkBudget, tags map[sketch.Entity]Origin, p [2]float64) (bool, error) {
	if _, err := budget.StepN(uint64(len(tags))); err != nil {
		return false, err
	}
	reach, ok := weldReach(tags)
	corner, okCorner := floatRats(p[0], p[1])
	if !ok || !okCorner {
		return false, nil
	}
	for ent := range tags {
		if !clearOfCorner(ent, corner, reach) {
			return false, nil
		}
	}
	return true, nil
}

// weldReach is a distance no smaller than the one between a recorded corner and
// a cut that shares its vertex. Sketch joins points within 1e-7 of the scene's
// extent (geom/arrange.go, "a.merge = a.scale * 1e-7"), and the corner and the
// cut are each that close to the vertex. The extent is at most twice the largest
// coordinate, so both together are 4e-7 of that coordinate. The factor 1e-6 also
// covers the 1e-9 of a line's length within which Sketch keeps one of two cuts,
// and the rounding of a cut. ok is false for a scene with a free-form entity.
func weldReach(tags map[sketch.Entity]Origin) (*big.Rat, bool) {
	far := 0.0
	for ent := range tags {
		switch e := ent.(type) {
		case *sketch.Line:
			g := e.Geometry()
			far = max(far, math.Abs(g.Start.X), math.Abs(g.Start.Y), math.Abs(g.End.X), math.Abs(g.End.Y))
		case *sketch.Circle:
			g := e.Geometry()
			far = max(far, math.Abs(g.Center.X)+g.Radius, math.Abs(g.Center.Y)+g.Radius)
		case *sketch.Arc:
			g := e.Geometry()
			r := math.Hypot(g.Start.X-g.Center.X, g.Start.Y-g.Center.Y)
			far = max(far, math.Abs(g.Center.X)+r, math.Abs(g.Center.Y)+r)
		default:
			return nil, false
		}
	}
	reach, ok := floatRats(1e-6 * far)
	if !ok {
		return nil, false
	}
	return reach[0], true
}

// clearOfCorner is cutAtCorner's rule for one entity: it is farther than reach
// from p, or a line through p with each end at p or farther than reach.
func clearOfCorner(ent sketch.Entity, p []*big.Rat, reach *big.Rat) bool {
	line, ok := ent.(*sketch.Line)
	if !ok {
		return circleClearOf(ent, p, reach)
	}
	g := line.Geometry()
	ends, ok := floatRats(g.Start.X, g.Start.Y, g.End.X, g.End.Y)
	if !ok {
		return false
	}
	a, b := ends[:2], ends[2:]
	far := new(big.Rat).Mul(reach, reach)
	toA, toB, length := squaredGap(p, a), squaredGap(p, b), squaredGap(a, b)
	if length.Sign() == 0 {
		return toA.Cmp(far) > 0
	}
	// along is (p-a)·(b-a), and across is (p-a)×(b-a).
	px, py := new(big.Rat).Sub(p[0], a[0]), new(big.Rat).Sub(p[1], a[1])
	dx, dy := new(big.Rat).Sub(b[0], a[0]), new(big.Rat).Sub(b[1], a[1])
	along := new(big.Rat).Add(new(big.Rat).Mul(px, dx), new(big.Rat).Mul(py, dy))
	across := new(big.Rat).Sub(new(big.Rat).Mul(px, dy), new(big.Rat).Mul(py, dx))
	endClear := func(gap *big.Rat) bool { return gap.Sign() == 0 || gap.Cmp(far) > 0 }
	switch {
	case along.Sign() < 0:
		return toA.Cmp(far) > 0
	case along.Cmp(length) > 0:
		return toB.Cmp(far) > 0
	case across.Sign() == 0:
		return endClear(toA) && endClear(toB)
	}
	return across.Mul(across, across).Cmp(far.Mul(far, length)) > 0
}

// circleClearOf reports whether the whole circle that carries an arc or a circle
// is farther than reach from p, and so is every chord Sketch can put in its
// place. Where Sketch cannot certify a crossing of two curves, it cuts them at
// the crossings of their chords. It draws at least 256 chords to a turn
// (geom/arrange.go, sampleParams), and the middle of such a chord lies 7.6e-5 of
// the radius inside the circle. A thousandth of the radius is left on both
// sides, which covers 71 chords to a turn or more. An arc's radius is read at
// both of its ends.
func circleClearOf(ent sketch.Entity, p []*big.Rat, reach *big.Rat) bool {
	cx, cy, radii, ok := circleCarrier(ent)
	if !ok {
		return false
	}
	gap := squaredGap(p, []*big.Rat{cx, cy})
	for _, r2 := range radii {
		lo, okLo := floatRats(proofbound.RatSqrtDown(r2))
		hi, okHi := floatRats(proofbound.RatSqrtUp(r2))
		if !okLo || !okHi {
			return false
		}
		chord := new(big.Rat).Mul(hi[0], big.NewRat(1, 1000))
		outer, inner := hi[0].Add(hi[0], reach), lo[0].Sub(lo[0], reach)
		outer, inner = outer.Add(outer, chord), inner.Sub(inner, chord)
		outside := gap.Cmp(outer.Mul(outer, outer)) > 0
		inside := inner.Sign() > 0 && gap.Cmp(inner.Mul(inner, inner)) < 0
		if !outside && !inside {
			return false
		}
	}
	return true
}

// squaredGap is the squared distance of two points, exactly.
func squaredGap(p, q []*big.Rat) *big.Rat {
	dx, dy := new(big.Rat).Sub(p[0], q[0]), new(big.Rat).Sub(p[1], q[1])
	return dx.Add(dx.Mul(dx, dx), dy.Mul(dy, dy))
}
