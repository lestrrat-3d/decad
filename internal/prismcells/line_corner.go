package prismcells

import (
	"errors"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/sketch"
	"github.com/lestrrat-3d/sketch/geom"
)

// exactLineLoop restates a merged loop of lines as whole lines between exact
// points (agent-docs/prism-boolean-design.md §4.2). It needs every shared span on
// one exact line and every operand undisplaced; shared may be empty. Each
// junction of the loop is then one of three kinds:
//
//   - Two whole ends: one recorded corner of both lines, where no other cut can
//     have been joined (cutAtCorner).
//   - A cut end and a whole end: the recorded corner of the whole one, exactly
//     on the cut line, where no other cut can have been joined. The cut Sketch
//     certified there is that corner.
//   - Two cut ends of two lines: a line crossing Sketch certifies at one binary64 point.
//
// A cut inside one line, where the loop runs straight on, is no junction:
// joinLinePieces takes it out first.
//
// ok=false (err nil) leaves the caller its fragments and their cut charge.
// tags must hold every entity of scene.
func exactLineLoop(budget *proofbound.WorkBudget, scene *sketch.Sketch, tags map[sketch.Entity]Origin,
	shared CoincidentReading, chain []sketch.BoundaryEdge,
	segments []sectionrecord.CurveSegment) ([]sectionrecord.CurveSegment, bool, error) {
	exact, _, ok, err := ExactLineLoop(budget, scene, tags, shared, chain, segments)
	return exact, ok, err
}

// ExactLineLoop is exactLineLoop for a caller that names the faces of the loop.
// pieces lists, for each segment of the result, the indices in chain of the
// edges it stands for, in walk order: more than one where the loop runs
// straight on through a cut.
func ExactLineLoop(budget *proofbound.WorkBudget, scene *sketch.Sketch, tags map[sketch.Entity]Origin,
	shared CoincidentReading, chain []sketch.BoundaryEdge,
	segments []sectionrecord.CurveSegment) (exact []sectionrecord.CurveSegment, pieces [][]int, ok bool, err error) {
	if ok, err := shared.ExactLineCarriers(budget); err != nil || !ok {
		return nil, nil, false, err
	}
	runs, joined, err := joinLinePieces(budget, chain, segments)
	if err != nil {
		return nil, nil, false, err
	}
	edges := make([]sketch.BoundaryEdge, len(runs))
	for i, r := range runs {
		edges[i] = r.edge
	}
	var stop error
	certify := func(left, right int) ([2]float64, bool) {
		// One step per entity covers the certificate's revision scan.
		if _, stop = budget.StepN(uint64(len(tags))); stop != nil {
			return [2]float64{}, false
		}
		return scene.CertifyLineLineJunction(chain[runs[left].last], chain[runs[right].first])
	}
	corner := func(p sectionrecord.Point2) bool {
		var ok bool
		ok, stop = cutAtCorner(budget, tags, [2]float64{p.U, p.V})
		return ok && stop == nil
	}
	exact, ok = reparameterizeExactCurveLoop(certify, corner, edges, joined)
	if !ok || stop != nil {
		return nil, nil, false, stop
	}
	pieces = make([][]int, len(runs))
	for i, r := range runs {
		for k := r.first; ; k = (k + 1) % len(chain) {
			pieces[i] = append(pieces[i], k)
			if k == r.last {
				break
			}
		}
	}
	return exact, pieces, true, nil
}

// linePiecesRun is consecutive chain edges of one line, from chain index first
// to last, as one edge.
type linePiecesRun struct {
	edge        sketch.BoundaryEdge
	first, last int
}

// joinLinePieces joins each run of consecutive pieces of one line that meet at
// one parameter, and returns the runs beside their joined segments. The loop is
// the same point set either way. It starts at a junction, so no run crosses the
// end of the slices; a loop with no junction is returned as given.
func joinLinePieces(budget *proofbound.WorkBudget, chain []sketch.BoundaryEdge,
	segments []sectionrecord.CurveSegment) ([]linePiecesRun, []sectionrecord.CurveSegment, error) {
	n := len(chain)
	// continues reports whether edge j runs straight on from edge i.
	continues := func(i, j int) bool {
		a, okA := segments[i].(sectionrecord.LineSeg)
		b, okB := segments[j].(sectionrecord.LineSeg)
		return okA && okB && chain[i].Entity == chain[j].Entity && a.TEnd == b.TStart &&
			(a.TStart < a.TEnd) == (b.TStart < b.TEnd)
	}
	start := 0
	for start < n && continues((start+n-1)%n, start) {
		start++
	}
	start %= n
	var runs []linePiecesRun
	var joined []sectionrecord.CurveSegment
	for k := range n {
		if err := budget.Step(); err != nil {
			return nil, nil, err
		}
		i := (start + k) % n
		if k == 0 || !continues((i+n-1)%n, i) {
			runs = append(runs, linePiecesRun{edge: chain[i], first: i, last: i})
			joined = append(joined, segments[i])
			continue
		}
		r := &runs[len(runs)-1]
		r.last = i
		r.edge.Partial, r.edge.TExact = true, r.edge.TExact && chain[i].TExact
		line, isLine := joined[len(joined)-1].(sectionrecord.LineSeg)
		piece, isPiece := segments[i].(sectionrecord.LineSeg)
		if !isLine || !isPiece {
			return nil, nil, errors.New("prismcells: a joined run of one line holds another kind of segment")
		}
		line.TEnd = piece.TEnd
		joined[len(joined)-1] = line
	}
	return runs, joined, nil
}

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
	reachUp := proofbound.RatFloatUp(reach)
	var arcs []cornerArc
	for ent := range tags {
		if clearOfCorner(ent, p, corner, reach, reachUp) {
			continue
		}
		arc, isArc := ent.(*sketch.Arc)
		if !isArc {
			return false, nil
		}
		at, near, ok := arcAtCorner(arc, p, corner, reach)
		if !ok {
			return false, nil
		}
		if near {
			arcs = append(arcs, at)
		}
	}
	if len(arcs) == 0 {
		return true, nil
	}
	return arcsMeetAtCorner(budget, tags, arcs, p, corner, reach, reachUp)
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
// from p, or a line through p with each end at p or farther than reach. at holds
// p as floats, and reachUp is a float no smaller than reach.
func clearOfCorner(ent sketch.Entity, at [2]float64, p []*big.Rat, reach *big.Rat, reachUp float64) bool {
	line, ok := ent.(*sketch.Line)
	if !ok {
		return circleClearOf(ent, p, reach)
	}
	g := line.Geometry()
	if boxClearOf(g, at, reachUp) {
		return true
	}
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

// boxClearOf reports whether the box around a line is farther than reach from p
// along one axis. It settles most lines without exact arithmetic. A float
// difference is within a factor of two of the exact one, so a difference above
// twice the reach is above the reach.
func boxClearOf(g *geom.Line, p [2]float64, reach float64) bool {
	gap := max(min(g.Start.X, g.End.X)-p[0], p[0]-max(g.Start.X, g.End.X),
		min(g.Start.Y, g.End.Y)-p[1], p[1]-max(g.Start.Y, g.End.Y))
	return gap > 2*reach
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
