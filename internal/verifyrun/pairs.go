package verifyrun

import (
	"context"
	"fmt"
	"math"
	"sync"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/verifiedmesh"
	vocab "github.com/lestrrat-3d/decad/report"

	"github.com/lestrrat-3d/decad/internal/boundaryaudit"

	"github.com/lestrrat-3d/decad/internal/booleaneval"
	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/clearance/pairkernel"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/pointquery"
	"github.com/lestrrat-3d/decad/internal/prismcells"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/tolerance"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/turnedoutline"
	"github.com/lestrrat-3d/decad/internal/turnedtouch"
	"github.com/lestrrat-3d/decad/internal/verifyoption"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file is Verify's pair partition (agent-docs/interference-design.md §2):
// the per-pair proof walk. Every pair's proof reads only its two operands
// and caches each body fills the same way whoever asks first, so a pair's
// outcome does not depend on which other pairs ran before it or beside it.
// Verify runs the jobs through internal/orderedwork and folds outcomes in
// pair order.
// verifyPairJob is one unordered pair, in Document.Bodies() order, that box
// separation alone does not finish.
type verifyPairJob struct {
	a, b      *topo.Body
	boxProven bool
}

// verifyPairOutcome is what one pair adds to the report, in the order the
// pair walk appends it.
type verifyPairOutcome struct {
	interferences []Interference
	clearances    []Clearance
	diagnostics   []Diagnostic
	touches       []vocab.TouchOf[*topo.Body]
	undecided     bool
}

// verifyPairJobs lists the pairs of proven-valid bodies that need more than
// box separation, in i < j order. A pair it leaves out adds nothing to the
// report: separated boxes settle it and no gap was asked for, or both
// operands are sheets with separated boxes. The context is polled once per
// pair, as the pair walk always has.
func verifyPairJobs(ctx context.Context, bodies []*BodyReport, cfg verifyConfig, skip pairSkips) ([]verifyPairJob, error) {
	var jobs []verifyPairJob
	for i := range bodies {
		for j := i + 1; j < len(bodies); j++ {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
			a, b := bodies[i].Body, bodies[j].Body
			if skip.has(a, b) {
				continue
			}
			boxProven := measurement.BoxesDisjoint(bodies[i].Bounds.Box, bodies[j].Bounds.Box)
			if boxProven {
				sheetPair := a.Kind == topo.BodySheet && b.Kind == topo.BodySheet
				if sheetPair || !cfg.Clearances {
					continue
				}
			}
			jobs = append(jobs, verifyPairJob{a: a, b: b, boxProven: boxProven})
		}
	}
	return jobs, nil
}

// pairSkips is the set of unordered body pairs the caller left out of pair
// work (verification §1.3), keyed in both orders.
type pairSkips map[[2]*topo.Body]struct{}

func newPairSkips(pairs []verifyoption.SkippedPair) pairSkips {
	if len(pairs) == 0 {
		return nil
	}
	skip := make(pairSkips, 2*len(pairs))
	for _, p := range pairs {
		skip[[2]*topo.Body{p.A, p.B}] = struct{}{}
		skip[[2]*topo.Body{p.B, p.A}] = struct{}{}
	}
	return skip
}

func (s pairSkips) has(a, b *topo.Body) bool {
	_, ok := s[[2]*topo.Body{a, b}]
	return ok
}

// inOrder lists the skipped pairs among bodies once each, in the i < j pair
// order of bodies, or nil when nothing was skipped.
func (s pairSkips) inOrder(bodies []*topo.Body) []vocab.DiagnosticPairOf[*topo.Body] {
	if len(s) == 0 {
		return nil
	}
	out := []vocab.DiagnosticPairOf[*topo.Body]{}
	for i, a := range bodies {
		for _, b := range bodies[i+1:] {
			if s.has(a, b) {
				out = append(out, vocab.DiagnosticPairOf[*topo.Body]{A: a, B: b})
			}
		}
	}
	return out
}

// proveVerifyPair runs agent-docs/interference-design.md §2's walk over one pair:
// a pair holding a sheet operand takes agent-docs/surface-design.md §9.3's
// procedure; a solid pair takes the analytic pair kernel, then containment,
// equality and read-only intersection measurement. geomCache and meshes must be
// safe for concurrent use.
func proveVerifyPair(ctx context.Context, job verifyPairJob, cfg verifyConfig, geomCache *pairkernel.Cache, meshes booleaneval.OperandMesher, mesher verifiedmesh.Mesher, alloc topo.Alloc, history boolchain.Source) (verifyPairOutcome, error) {
	var out verifyPairOutcome
	a, b, boxProven := job.a, job.b, job.boxProven

	// A sheet operand encloses no region, so the interference relation §1
	// decides is not the question for this pair (agent-docs/surface-design.md
	// §9.3). A sheet-sheet pair offers no closed boundary to cast against, so
	// it takes only box separation: separated boxes contribute nothing (the
	// job list already dropped them), and boxes that meet stay
	// DiagUnsupportedPairSheet regardless of WithClearances(). A
	// sheet-against-solid pair is decided by pairkernel.SheetSolid
	// into a proven crossing, a proven containment or separation with a
	// measured gap, or the undecided code when the kernel cannot settle it —
	// run whenever the boxes meet (crossing must always be checked, asked or
	// not), and also when the boxes are separated but a gap was requested,
	// exactly as the solid-solid path below runs pairkernel.Pair in that same
	// second case.
	if a.Kind == topo.BodySheet || b.Kind == topo.BodySheet {
		if a.Kind == topo.BodySheet && b.Kind == topo.BodySheet {
			out.diagnostics = append(out.diagnostics,
				PairDiagNone(a, b, vocab.DiagUnsupportedPairSheet,
					"both operands are sheet bodies, and neither offers a closed boundary to cast the other against"))
			out.undecided = true
			return out, nil
		}
		sheet, solid := a, b
		if b.Kind == topo.BodySheet {
			sheet, solid = b, a
		}
		sres, err := pairkernel.SheetSolid(ctx, sheet, solid, boxProven, geomCache)
		if err != nil {
			return verifyPairOutcome{}, err
		}
		switch sres.Verdict {
		case boundaryaudit.SheetSolidCrossing:
			out.diagnostics = append(out.diagnostics, Diagnostic{
				Code:    vocab.DiagSheetSolidCrossing,
				Status:  vocab.Interfering,
				Pair:    &DiagnosticPair{A: a, B: b},
				Reading: vocab.ReadingNone,
				Message: "the sheet crosses the solid's boundary; no Interference row is emitted because a sheet encloses no region and there is no overlap volume to report",
			})
		case boundaryaudit.SheetSolidContained, boundaryaudit.SheetSolidOutside:
			if cfg.Clearances {
				pr := pairkernel.Result{Lo: sres.Lo, Hi: sres.Hi, Exact: sres.Exact, Diam: sres.Diam}
				out.appendClearance(a, b, pr, cfg.Rel)
			}
		case boundaryaudit.SheetSolidUndecided:
			if boxProven {
				// Box separation already proves the sheet lies outside the
				// solid; only the requested gap itself is unmeasured, the
				// same shape of gap as an unmeasured solid-solid clearance
				// below.
				out.diagnostics = append(out.diagnostics,
					PairDiagNone(a, b, vocab.DiagUndecidedClearance,
						"the pair is proven disjoint but the requested clearance gap is unmeasured"))
			} else {
				out.diagnostics = append(out.diagnostics,
					PairDiagNone(a, b, vocab.DiagUnsupportedPairSheet,
						"the clearance kernel could not settle this sheet-against-solid pair"))
			}
			out.undecided = true
		}
		return out, nil
	}

	// Two bodies of one record are one solid, and it overlaps itself by all of its volume.
	if volume, ok := cfg.Same[[2]*topo.Body{a, b}]; ok {
		return out, out.appendOverlap(ctx, a, b, volume, cfg.Rel)
	}

	res, fast := pairkernel.AxisBoxes(a, b)
	// A cut body's gap read from the body it was cut from is final where it meets the requested tolerance. One wider than
	// that is kept to be compared with the kernel's reading of the body's own faces.
	var cut *pairkernel.Result
	if !fast && cfg.Clearances {
		found, ok, err := cutPairGap(ctx, history, a, b, geomCache)
		if err != nil {
			return verifyPairOutcome{}, err
		}
		if ok {
			if pass, _, _ := gapTolerance(pairkernel.GapMeasurement(found), found.Diam, cfg.Rel); pass {
				res, fast = found, true
			} else {
				cut = &found
			}
		}
	}
	if !fast {
		if !cfg.Clearances && drilledBorePair(history, a, b) {
			return out, nil
		}
		var err error
		res, err = pairkernel.Pair(ctx, a, b, boxProven, geomCache)
		if err != nil {
			return verifyPairOutcome{}, err
		}
	}
	// Two round parts about one line or parallel ones are read by their outlines, without a mesh: what the kernel leaves open, and the
	// volume of an overlap it proves without containment.
	overlapping := res.Verdict == boundaryaudit.PairOverlapping && res.Containment == nil
	if overlapping || res.Verdict == boundaryaudit.PairUndecided {
		read, ok, err := turnedoutline.Between(ctx, a, b)
		if err != nil {
			return verifyPairOutcome{}, err
		}
		// A reading whose bound misses the tolerance replaces nothing that the caller asked for: the later routes still
		// get their chance at it.
		if ok && read.Overlap {
			volume := vocab.Measurement{
				Value:     units.CubicMillimeters(read.Volume),
				Exactness: measurement.ExactnessOf(read.Bound),
				Bound:     units.CubicMillimeters(read.Bound),
			}
			pairD, err := pairkernel.PairGateDiameter(ctx, a, b, nil)
			if err != nil {
				return verifyPairOutcome{}, err
			}
			if pass, _, _ := InterferenceToleranceRef(volume, a, b, pairD, cfg.Rel); pass {
				return out, out.appendOverlap(ctx, a, b, volume, cfg.Rel)
			}
		}
		if ok && !read.Overlap && !overlapping {
			diam, err := pairkernel.PairGateDiameter(ctx, a, b, nil)
			if err != nil {
				return verifyPairOutcome{}, err
			}
			found := pairkernel.Result{
				Verdict: boundaryaudit.PairDisjoint, Lo: read.Lo, Hi: read.Hi, Exact: read.Lo == read.Hi, Diam: diam,
			}
			if pass, _, _ := gapTolerance(pairkernel.GapMeasurement(found), diam, cfg.Rel); pass || !cfg.Clearances {
				res = found
			}
		}
	}
	// Two prisms on one direction are read outline against outline: what is left open, and a gap the kernel holds only
	// wider than asked.
	wide := false
	if cfg.Clearances && res.Verdict == boundaryaudit.PairDisjoint {
		pass, _, _ := gapTolerance(pairkernel.GapMeasurement(res), res.Diam, cfg.Rel)
		wide = !pass
	}
	if res.Verdict == boundaryaudit.PairUndecided || wide {
		found, ok, err := sectionPairGap(ctx, a, b)
		if err != nil {
			return verifyPairOutcome{}, err
		}
		if ok {
			if wide {
				res = bothGaps(res, found)
			} else {
				res = found
			}
		}
	}
	if cut != nil {
		switch res.Verdict {
		case boundaryaudit.PairUndecided:
			res = *cut
		case boundaryaudit.PairDisjoint:
			res = bothGaps(res, *cut)
		}
	}
	if cfg.Clearances && (res.Verdict == boundaryaudit.PairUndecided || wide && res.Verdict == boundaryaudit.PairDisjoint) {
		found, ok, err := joinedBallPairGap(ctx, history, a, b)
		if err != nil {
			return verifyPairOutcome{}, err
		}
		if ok {
			if res.Verdict == boundaryaudit.PairUndecided {
				res = found
			} else if found.Verdict == boundaryaudit.PairDisjoint {
				res = bothGaps(res, found)
			}
		}
	}
	if res.Verdict == boundaryaudit.PairUndecided && !cfg.Clearances {
		apart, err := cutTurnedBorePair(ctx, history, a, b)
		if err != nil || apart {
			return out, err
		}
	}
	walked := false // historySeparated has already left the pair open
	// A carried budget also pays for the planar arm and its refusal is the caller's, so under one the arm stays.
	if res.Verdict == boundaryaudit.PairUndecided && proofbound.CarriedWork(ctx) == nil {
		// Two records of one set need no mesh: the planar arm could only call them overlapping or leave them open, and
		// either way the row takes a's volume (agent-docs/interference-design.md §4.1).
		same, err := analyticBodiesEqual(proofbound.NewWorkBudget(ctx), a, b)
		if err != nil {
			return verifyPairOutcome{}, err
		}
		if same {
			if err := ctx.Err(); err != nil {
				return verifyPairOutcome{}, err
			}
			return out, out.appendOverlap(ctx, a, b, a.Volume, cfg.Rel)
		}
		// Without an asked gap, a pair the histories prove apart needs no reading: the planar arm below could only
		// agree or leave it open, and it meshes both bodies twice to do so.
		if !cfg.Clearances && history != nil {
			separated, err := historySeparated(ctx, history, a, b)
			if err != nil || separated {
				return out, err
			}
			walked = true
		}
	}
	if res.Verdict == boundaryaudit.PairUndecided {
		// The exact planar relation (internal/verifyrun/clearance.go) answers what the
		// analytic kernel left open — a pair an operand has no carrier model
		// in, or one its enumeration could not settle — and only ever adds a
		// verdict, never replaces one (interference design §3.2).
		planar, ok, err := PlanarPairVerdict(ctx, mesher, a, b, cfg.Clearances)
		if err != nil {
			return verifyPairOutcome{}, err
		}
		if ok {
			res = planar
		}
	} else if cfg.Clearances && !fast && (pairkernel.OfSeveralRecords(a) || pairkernel.OfSeveralRecords(b) ||
		pairkernel.HasPairedSection(a) || pairkernel.HasPairedSection(b)) {
		// The kernel's range is wide where it cannot place a point on a face. A pair of plain prisms and Revolves keeps
		// that range, which costs no mesh.
		var err error
		if res, err = narrowerGap(ctx, res, cfg.Rel, func() (pairkernel.Result, bool, error) {
			return PlanarPairVerdict(ctx, mesher, a, b, true)
		}); err != nil {
			return verifyPairOutcome{}, err
		}
	}
	if cfg.Clearances && !fast {
		var err error
		if res, err = besideGap(ctx, res, a, b, boxProven, geomCache, cfg.Rel); err != nil {
			return verifyPairOutcome{}, err
		}
	}
	if err := ctx.Err(); err != nil {
		return verifyPairOutcome{}, err
	}

	// Box separation already proves the partition. The analytic kernel runs
	// only to supply an asked gap; failure to measure that gap is Suspect
	// (DiagUndecidedClearance) but never sends a proven-disjoint pair to
	// intersection.
	if boxProven {
		if res.Verdict == boundaryaudit.PairDisjoint || res.Verdict == boundaryaudit.PairTouching {
			out.appendClearance(a, b, res, cfg.Rel)
			return out, nil
		}
		return out, out.appendGapApart(ctx, geomCache, a, b, cfg.Rel,
			"the pair is proven disjoint but the requested clearance gap is unmeasured")
	}

	if res.Verdict == boundaryaudit.PairDisjoint || res.Verdict == boundaryaudit.PairTouching {
		if cfg.Clearances {
			out.appendClearance(a, b, res, cfg.Rel)
		}
		return out, nil
	}

	if history != nil && res.Verdict == boundaryaudit.PairUndecided {
		proven, err := cutToolPair(ctx, history, a, b)
		if err != nil {
			return verifyPairOutcome{}, err
		}
		if proven {
			if cfg.Clearances {
				return out, out.appendGapApart(ctx, geomCache, a, b, cfg.Rel,
					"the Cut result and its tool are proven non-overlapping but the requested clearance gap is unmeasured")
			}
			return out, nil
		}
	}

	if res.Verdict == boundaryaudit.PairUndecided {
		// A circular cylinder that separates the interiors (coaxial.go), or a
		// Cut whose tool holds the other body (csg.go), proves the pair
		// non-overlapping where coincident faces leave every mesh undecided.
		separated, err := coaxialSeparated(ctx, history, a, b)
		if err != nil {
			return verifyPairOutcome{}, err
		}
		if !separated && history != nil && !walked {
			separated, err = historySeparated(ctx, history, a, b)
			if err != nil {
				return verifyPairOutcome{}, err
			}
		}
		if !separated {
			// Two bodies placed by one shared delta are decided on their sources (placed_sources.go).
			separated, err = placedSourcesSeparated(ctx, alloc, a, b, meshes, mesher)
			if err != nil {
				return verifyPairOutcome{}, err
			}
		}
		if separated {
			if cfg.Clearances {
				return out, out.appendGapApart(ctx, geomCache, a, b, cfg.Rel,
					"the pair's interiors are proven disjoint, but the requested clearance gap is unmeasured")
			}
			return out, nil
		}
	}

	volume, outcome, err := MeasuredInterference(ctx, alloc, a, b, res, meshes)
	if err != nil {
		return verifyPairOutcome{}, err
	}
	if outcome == boundaryaudit.InterferenceProvenDisjoint {
		if cfg.Clearances {
			return out, out.appendGapApart(ctx, geomCache, a, b, cfg.Rel,
				"the pair's interiors are proven disjoint, but the requested clearance gap is unmeasured")
		}
		return out, nil
	}
	if outcome != boundaryaudit.InterferenceMeasured {
		if touched, err := out.appendTouch(ctx, history, geomCache, a, b, cfg.Clearances); err != nil || touched {
			return out, err
		}
		d := UndecidedPairDiag(a, b, a, b, res.Verdict, outcome)
		if reach, thin, err := thinWallOverlap(ctx, a, b); err != nil {
			return verifyPairOutcome{}, err
		} else if thin {
			d.Message = fmt.Sprintf("the walls of the two bodies overlap or touch within rounding as stored: "+
				"move one body away from the other by more than %.1g mm, or join them", 2*reach)
		}
		out.diagnostics = append(out.diagnostics, d)
		out.undecided = true
		return out, nil
	}
	return out, out.appendOverlap(ctx, a, b, volume, cfg.Rel)
}

// touchShare is the widest touch that is listed, as a share of the pair's diameter.
const touchShare = 1e-9

// boxDiagonal is no less than the diameter of any points of the two bodies, short of rounding that the margin covers.
func boxDiagonal(a, b measurement.Box) float64 {
	lo := r3.Vec{X: math.Min(a.Min.X, b.Min.X), Y: math.Min(a.Min.Y, b.Min.Y), Z: math.Min(a.Min.Z, b.Min.Z)}
	hi := r3.Vec{X: math.Max(a.Max.X, b.Max.X), Y: math.Max(a.Max.Y, b.Max.Y), Z: math.Max(a.Max.Z, b.Max.Z)}
	d := hi.Sub(lo)
	return (math.Sqrt(d.Dot(d)) + boundsPad(a, b)) * (1 + 1e-6)
}

// boundsPad is how much the two boxes' errors can move a distance between points of the two bodies.
func boundsPad(a, b measurement.Box) float64 {
	pad := 0.0
	for _, bound := range []units.Value{a.Bound, b.Bound} {
		if x, err := bound.In(units.Millimeter); err == nil {
			pad += 2 * math.Sqrt(3) * x
		}
	}
	return pad
}

// appendTouch lists a pair that is left open as touching within a width, where the width is proven and is no more
// than a rounding error of the pair's size. The pair stays undecided. With clearances it also gets its gap, which lies
// within that width of zero.
func (o *verifyPairOutcome) appendTouch(ctx context.Context, history boolchain.Source, cache *pairkernel.Cache,
	a, b *topo.Body, clearances bool) (bool, error) {
	limit := touchShare * boxDiagonal(a.Bounds, b.Bounds)
	width, ok, err := turnedtouch.Width(ctx, history, a, b, limit)
	if err == nil && !ok && a.Solid && b.Solid {
		if moves, read := history.(pointquery.History); read {
			width, ok, err = pointquery.CoaxialTouchWidth(ctx, moves, a, b, limit)
		}
	}
	if err == nil && !ok && a.Solid && b.Solid {
		pa, aok := a.Payload.(prismrecord.Payload)
		pb, bok := b.Payload.(prismrecord.Payload)
		if aok && bok {
			width, ok, err = pointquery.PrismCapTouchWidth(ctx, pa, pb, limit)
		}
	}
	if err != nil || !ok {
		return false, err
	}
	diam, err := pairkernel.PairGateDiameter(ctx, a, b, cache)
	// A mesh body's points lie within its bounds' error of the body, so the diameter gives that up, and both steps of
	// the limit round down: no width above the exact share passes.
	diam -= boundsPad(a.Bounds, b.Bounds)
	if err != nil || !(width <= math.Nextafter(math.Nextafter(touchShare, 0)*diam, 0)) {
		return false, err
	}
	value := units.Millimeters(width)
	o.touches = append(o.touches, vocab.TouchOf[*topo.Body]{A: a, B: b, Width: value})
	o.diagnostics = append(o.diagnostics, PairDiagNone(a, b, vocab.DiagTouchWithinWidth, fmt.Sprintf(
		"the two bodies touch within %.2g mm: no point inside both is farther than that from either boundary", width)))
	if clearances {
		o.clearances = append(o.clearances, Clearance{A: a, B: b, Gap: vocab.Measurement{
			Value: units.Millimeters(0), Exactness: measurement.ExactnessOf(width), Bound: value,
		}})
	}
	o.undecided = true
	return true, nil
}

// besideGap is res, or the kernel's second reading (pairkernel.PairBeside) of a pair whose gap every route before it
// left open or wider than the tolerance rel. Two gaps keep the interval they share.
func besideGap(ctx context.Context, res pairkernel.Result, a, b *topo.Body, boxProven bool,
	cache *pairkernel.Cache, rel float64) (pairkernel.Result, error) {
	again := func() (pairkernel.Result, error) { return pairkernel.PairBeside(ctx, a, b, boxProven, cache) }
	switch res.Verdict {
	case boundaryaudit.PairUndecided:
		found, err := again()
		if err != nil || found.Verdict != boundaryaudit.PairDisjoint {
			return res, err
		}
		return found, nil
	case boundaryaudit.PairDisjoint:
		return narrowerGap(ctx, res, rel, func() (pairkernel.Result, bool, error) {
			found, err := again()
			return found, true, err
		})
	default:
		return res, nil
	}
}

// sectionPairGap is pointquery.PrismPairGap of two plain prisms, as the kernel states a gap.
func sectionPairGap(ctx context.Context, a, b *topo.Body) (pairkernel.Result, bool, error) {
	pa, ok := a.Payload.(prismrecord.Payload)
	pb, okB := b.Payload.(prismrecord.Payload)
	if !ok || !okB {
		return pairkernel.Result{}, false, nil
	}
	lo, hi, ok, err := pointquery.PrismPairGap(ctx, pa, pb)
	if err != nil || !ok {
		return pairkernel.Result{}, false, err
	}
	diam, err := pairkernel.PairGateDiameter(ctx, a, b, nil)
	if err != nil {
		return pairkernel.Result{}, false, err
	}
	return pairkernel.Result{Verdict: boundaryaudit.PairDisjoint, Lo: lo, Hi: hi, Exact: lo == hi, Diam: diam}, true, nil
}

// appendOverlap records a proven overlap of a and b with its volume, and the diagnostic of a volume whose bound is
// beyond the relative tolerance rel.
func (out *verifyPairOutcome) appendOverlap(ctx context.Context, a, b *topo.Body, volume vocab.Measurement,
	rel float64) error {
	out.interferences = append(out.interferences, Interference{A: a, B: b, Volume: volume})
	pairD, err := pairkernel.PairGateDiameter(ctx, a, b, nil)
	if err != nil {
		return err
	}
	obs := volume
	out.diagnostics = append(out.diagnostics, Diagnostic{
		Code:     vocab.DiagInterference,
		Status:   vocab.Interfering,
		Pair:     &DiagnosticPair{A: a, B: b},
		Reading:  vocab.ReadingOverlapVolume,
		Observed: &obs,
		Message:  "the pair is proven to overlap",
	})
	pass, ref, haveRef := InterferenceToleranceRef(volume, a, b, pairD, rel)
	if !pass {
		beyond := Diagnostic{
			Code:     vocab.DiagMeasurementBeyondTolerance,
			Status:   vocab.Suspect,
			Pair:     &DiagnosticPair{A: a, B: b},
			Reading:  vocab.ReadingOverlapVolume,
			Observed: &obs,
			Message:  fmt.Sprintf("the overlap-volume reading's bound %s is beyond the relative tolerance", volume.Bound),
		}
		if haveRef {
			beyond.Required = tolerance.RequiredThreshold(rel*ref, volume.Value)
		}
		out.diagnostics = append(out.diagnostics, beyond)
		out.undecided = true
	}
	return nil
}

// thinWallOverlap reports whether two prisms of one direction share levels and have sections that only the exact numbers
// show to overlap, with the distance that parts them clearly. It words an undecided pair and decides nothing.
func thinWallOverlap(ctx context.Context, a, b *topo.Body) (float64, bool, error) {
	pa, okA := a.Payload.(prismrecord.Payload)
	pb, okB := b.Payload.(prismrecord.Payload)
	if !okA || !okB {
		return 0, false, nil
	}
	off, ok := liftOffset(pa, pb)
	if !ok {
		return 0, false, nil
	}
	alo, ahi := levels(pa, nil)
	blo, bhi := levels(pb, off.dz)
	moved, ok := off.profile(pb.Profile)
	if !ok || ahi.Cmp(blo) <= 0 || bhi.Cmp(alo) <= 0 {
		return 0, false, nil
	}
	return prismcells.ThinOverlap(ctx, proofbound.NewWorkBudget(ctx),
		[]momentinput.Profile{pa.Profile}, []momentinput.Profile{moved})
}

// cutToolPair proves that a public Cut result cannot overlap its consumed tool.
func cutToolPair(ctx context.Context, history boolchain.Source, a, b *topo.Body) (bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	for _, pair := range [][2]*topo.Body{{a, b}, {b, a}} {
		op, inputs, ok := boolchain.Expandable(history, pair[0])
		if !ok || op != meshbool.OpCut || len(inputs) != 2 {
			continue
		}
		equal, err := analyticBodiesEqual(budget, inputs[1], pair[1])
		if err != nil || equal {
			return equal, err
		}
	}
	return false, nil
}

// appendGapApart answers the asked gap of a pair whose interiors are proven apart and whose gap no route measured:
// exactly zero where the two bodies are proven to share a point, and otherwise unmeasured, as message says.
func (o *verifyPairOutcome) appendGapApart(ctx context.Context, cache *pairkernel.Cache, a, b *topo.Body, rel float64,
	message string) error {
	shared, err := pairkernel.SharedPoint(ctx, a, b, cache)
	if err != nil {
		return err
	}
	if !shared {
		o.diagnostics = append(o.diagnostics, PairDiagNone(a, b, vocab.DiagUndecidedClearance, message))
		o.undecided = true
		return nil
	}
	diam, err := pairkernel.PairGateDiameter(ctx, a, b, cache)
	if err != nil {
		return err
	}
	o.appendClearance(a, b, pairkernel.Result{Verdict: boundaryaudit.PairTouching, Exact: true, Diam: diam}, rel)
	return nil
}

// appendClearance records the pair's Clearance row and, when the gap misses
// the tolerance gate, its diagnostic (verify.go's appendClearance).
func (o *verifyPairOutcome) appendClearance(a, b *topo.Body, res pairkernel.Result, rel float64) {
	scratch := Report{}
	if d := appendClearance(&scratch, a, b, res, rel); d != nil {
		o.diagnostics = append(o.diagnostics, *d)
		o.undecided = true
	}
	o.clearances = append(o.clearances, scratch.Clearances...)
}

// verifyMeshCache meshes each body once per Verify call, at one chord for
// every pair it takes part in (agent-docs/interference-design.md §5.3). The chord is
// the tightest one any of the body's candidate pairs would have asked for:
// the least booloperand.PairChord over the solid pairs whose boxes meet, which
// are the only pairs that can reach the mesh path. The entries are fixed
// before the worker pool starts and only read after it, and each entry's mesh
// is built under its own sync.Once, so one Verify call meshes and audits a
// body once however many workers ask for it at the same time.
//
// A body whose tessellation restates a held mesh (a faceted Boolean result,
// a mitred sweep; booloperand.HeldFloor) chords nothing, so there is nothing to share:
// it has no entry, and every pair meshes it as the public booleans do, at the
// pair's own tolerance raised to its held floor, and gates the facets that
// pair touches at the pair's own tolerance (agent-docs/api-design.md §8 "The chain
// depth", agent-docs/faceted-vertex-bounds-design.md §5).
type verifyMeshCache struct {
	entries map[*topo.Body]*verifyMeshEntry
	mesher  verifiedmesh.Mesher
	operand booleaneval.OperandMesher
}

// verifyMeshEntry is one body's shared mesh: the chord it is meshed at, and
// the outcome of the one tessellation that builds it.
type verifyMeshEntry struct {
	chord float64
	// shared says more than one pair reads this mesh.
	shared bool
	once   sync.Once
	mesh   *topo.Mesh
	err    error
}

// newVerifyMeshCache fixes every body's chord from the pair jobs. A pair with
// no chord tolerance contributes nothing here: if it reaches the mesh path
// anyway, booloperand.PairChord refuses it there exactly as it would without
// the cache. The context is polled once per job.
func newVerifyMeshCache(ctx context.Context, h Hooks, jobs []verifyPairJob) (*verifyMeshCache, error) {
	cache := &verifyMeshCache{entries: map[*topo.Body]*verifyMeshEntry{}, mesher: h.Mesher, operand: h.Operand}
	shares := map[*topo.Body]meshbool.ChordOperand{}
	paired := map[*topo.Body]int{}
	share := func(b *topo.Body) meshbool.ChordOperand {
		s, ok := shares[b]
		if !ok {
			s = booloperand.ChordShare(ctx, b)
			shares[b] = s
		}
		return s
	}
	for _, job := range jobs {
		if err := ctx.Err(); err != nil {
			return nil, err
		}
		if job.boxProven || job.a.Kind == topo.BodySheet || job.b.Kind == topo.BodySheet {
			continue
		}
		for _, b := range [2]*topo.Body{job.a, job.b} {
			// A faceted body's every pair prepares the arrays its payload holds.
			paired[b]++
			if pl, held := b.Payload.(facetedrecord.Payload); held && paired[b] == 2 {
				meshbool.KeepCover(ctx, pl.Verts, pl.Tris)
			}
		}
		tol, diameter, ok := meshbool.PairChordFrom(share(job.a), share(job.b))
		if !ok {
			continue
		}
		for _, b := range [2]*topo.Body{job.a, job.b} {
			// A body that restates a held mesh chords nothing, so one mesh at
			// one chord cannot serve its pairs.
			if _, restating := booloperand.HeldFloor(b); restating {
				continue
			}
			chord := meshbool.OperandChord(tol, diameter, share(b).Floor, false)
			e, ok := cache.entries[b]
			if !ok {
				cache.entries[b] = &verifyMeshEntry{chord: chord}
				continue
			}
			e.shared = true
			e.chord = math.Min(e.chord, chord)
		}
	}
	return cache, nil
}

// operandMesh returns b's shared mesh, building it on the first call. A body
// with no entry is meshed as pairMeshes meshes it. A body with an entry
// restates no held mesh, so its pairs never gate it. A failed build is kept
// like a mesh: the build is deterministic, so every pair would fail the same
// way, and each pair maps the error to its own operand index.
func (c *verifyMeshCache) TessellateOperand(ctx context.Context, node *topo.Body, pairTol float64) (*topo.Mesh, bool, error) {
	e, ok := c.entries[node]
	if !ok {
		return c.operand.TessellateOperand(ctx, node, pairTol)
	}
	e.once.Do(func() {
		e.mesh, e.err = c.mesher.VerifyAll(ctx, node, e.chord)
		if e.err == nil && e.shared {
			meshbool.KeepCover(ctx, e.mesh.Vertices, e.mesh.Triangles)
		}
	})
	if e.err != nil {
		return nil, false, e.err
	}
	return e.mesh, false, nil
}
