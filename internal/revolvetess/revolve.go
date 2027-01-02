package revolvetess

import (
	"context"
	"errors"
	"fmt"
	"math"
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/keptmesh"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolvemesh"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/revolveproof"
	"github.com/lestrrat-3d/decad/internal/revolvesampling"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/sweeprecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"

	"github.com/lestrrat-3d/decad/internal/survey2d"

	"github.com/lestrrat-3d/decad/internal/proofbound"

	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/r3"
)

type revolvePayload = revolveplan.Payload
type loopRecord = sectionrecord.LoopRecord
type revolveWalks = revolveaxis.ResolvedWalks

const wallAxis = revolveaxis.WallAxis

// This file is agent-docs/tessellation-design.md §13's increments T2 and T3
// (agent-docs/tessellation-reach-design.md §6, R3 and R4): revolve tessellation. It
// assembles the meridian samples, global angular sequence, rings, cells, poles
// and caps. internal/revolveproof computes envelopes, budgets, cell area slack
// and volume bounds. internal/revolvemesh/revolve_proof.go checks the angular
// sequence and axis basis. internal/tessellation audits vertex links.
// internal/revolvesampling forms certified meridian junctions and stations.
//
// A Tier A free-form meridian with proven axis clearance uses certified
// dyadic stations. Its cells carry conservative boundary-area and occupied-
// volume allowances; a station chain that reaches the axis is refused.
//
// Three structural facts shape everything below, and all three are
// agent-docs/tessellation-design.md §8's and §9's:
//
//   - The angular sequence is GLOBAL. Every off-axis ring in every loop uses
//     the same angles, so adjacent generator faces share their whole latitude
//     edge, a full turn closes with no seam ring, and the partial caps sit
//     exactly on the wall vertices at φ0 and φ1.
//   - Samples are stored UNPLACED and placed once, so the two coordinate
//     stages — construction and placement — are measured apart from one
//     another (deltaC and deltaR) rather than folded into one figure.
//   - The meridian is chorded and the angles are chorded, and the tolerance is
//     split between them BEFORE either count is chosen. Refinement may only
//     make a count larger, never smaller: a failed proof refines the first
//     failing meridian walk in payload order, or the one global angular count,
//     and refuses when the fixed budget runs out. It never snaps, welds, drops
//     a facet, or rounds a near-axis ring onto the axis (§12).

// maxRevolveRefinements caps how many times one call may refine a count and
// rebuild (agent-docs/tessellation-design.md §3: refinement is deterministic and
// bounded, and exhausting it refuses). The cumulative facet-work and pair-test
// counters do NOT reset across those attempts, so this is the second of two
// independent ceilings and whichever binds first ends the call.
const maxRevolveRefinements = 6

// revLoopMesh is one recorded loop's meridian polyline plus the resolution it
// came from, held together because the cells read both.
type revLoopMesh struct {
	resolved revolveWalks
	samples  []revolvemesh.RevMeridian
}

// revolveWork is the pair of cumulative ceilings agent-docs/tessellation-design.md §3
// forbids a refinement retry from resetting: every facet assembled across every
// attempt, and every candidate facet pair charged across all of them.
type revolveWork struct {
	facets uint64
	pairs  revolvemesh.PairWork
}

// revolveRefineError is a refusal a finer chording may still answer. The
// orchestrator retries it against maxRevolveRefinements and the cumulative work
// ceilings; the wrapped error is what a caller sees once those run out, so the
// refusal a user reads is the one the last attempt actually hit.
type revolveRefineError struct {
	err   error
	retry revolveplan.Refinement
}

func (e *revolveRefineError) Error() string { return e.err.Error() }
func (e *revolveRefineError) Unwrap() error { return e.err }

// revolvePlan is one revolve's count-independent resolution beside the counts
// the current attempt is building at. Everything above the counts is computed
// once; the counts and the two chording displacements below them are what a
// refinement moves.
type revolvePlan struct {
	body      *topo.Body
	rp        revolvePayload
	basis     revolvemesh.RevolveBasis
	ideal     revolvemesh.RevolveBasis3Iv
	loops     []loopRecord
	resolved  []revolveWalks
	junctions [][]revolvemesh.RevMeridian
	faceOf    func(string) (*topo.Face, error)
	work      *revolveWork

	revolveplan.Counts

	deltaCPrior float64
	deltaRPrior float64
	samplePrior float64
	coordMax    float64
	chord       float64
	// section is the payload's own section-displacement charge
	// (revolveaxis.ChargeOf): the mesh is chorded from the RECORDED meridian,
	// so every face bound, the area slack and the occupied-volume bound carry
	// the distance from it to the meridian the record denotes. Zero for every
	// payload no construction displaced.
	section revolveaxis.SectionCharge
	// keep says that the mesh leaves its parts for the mesh of the same record under another placement (keptRevolve).
	keep bool
	// verify is how much of agent-docs/tessellation-design.md §1's proof this build
	// runs: below VerifyBoundary the facet-contact audit is left out, and at or
	// above it the audit is a held check (tessaudit.Leave). Below VerifyAll the per-cell
	// area slack and occupied-volume terms are never composed. Every other
	// audit, and the face bounds, run at each level.
	verify Level
	// turn holds the section gaps of the attempt at the current counts, once a direct read has measured them. direct
	// says that a direct read alone admits the attempt (keptRevolve.direct), and uncounted that its facet
	// pairs were not counted against theirs.
	turn      *turnGaps
	direct    bool
	uncounted bool
}

// TessellateRevolve meshes a revolved body (agent-docs/tessellation-design.md §§8-10).
func TessellateRevolve(ctx context.Context, b *topo.Body, rp revolvePayload, chord float64, verify Level) (*topo.Mesh, error) {
	if rp.MeshChord > 0 { // an axial clip is meshed no more coarsely than the Boolean it stands for
		chord = math.Min(chord, rp.MeshChord)
	}
	return TessellateRevolveWithRoles(ctx, b, rp, chord, verify, nil)
}

// TessellateRevolveWithRoles reads a reduced revolve's analytic roles through
// the live body's role vocabulary. A one-span arc sweep prefixes its wall
// roles and may exchange its cap roles, while every geometric proof remains
// the reduction's own.
func TessellateRevolveWithRoles(ctx context.Context, b *topo.Body, rp revolvePayload, chord float64, verify Level, roleOf func(string) string) (*topo.Mesh, error) {
	return TessellateRevolveWithCountFloor(ctx, b, rp, chord, verify, roleOf, nil, 0)
}

// TessellateRevolveWithCountFloor keeps a composite sweep's shared meridian counts.
func TessellateRevolveWithCountFloor(ctx context.Context, b *topo.Body, rp revolvePayload,
	chord float64, verify Level, roleOf func(string) string, floor [][]int, freeformTarget float64) (*topo.Mesh, error) {
	return tessellateRevolve(ctx, b, rp, chord, verify, roleOf, floor, freeformTarget, 0)
}

// TessellateRevolveWithAngularCount meshes a composite sweep's axial span at
// the angular station count its neighbours' circle sections share
// (agent-docs/sweep-design.md §19.4). The count never refines, because the
// neighbours' stations do not move with it.
func TessellateRevolveWithAngularCount(ctx context.Context, b *topo.Body, rp revolvePayload,
	chord float64, verify Level, roleOf func(string) string, angular int) (*topo.Mesh, error) {
	return tessellateRevolve(ctx, b, rp, chord, verify, roleOf, nil, 0, angular)
}

func tessellateRevolve(ctx context.Context, b *topo.Body, rp revolvePayload,
	chord float64, verify Level, roleOf func(string) string, floor [][]int, freeformTarget float64,
	angular int) (*topo.Mesh, error) {
	var plan *revolvePlan
	var err error
	if floor == nil && angular == 0 {
		plan, err = planRevolveWithRoles(ctx, b, rp, chord, verify, roleOf)
	} else {
		plan, err = planRevolveWithRoleCountFloor(ctx, b, rp, chord, verify, roleOf, floor, freeformTarget, angular)
	}
	if err != nil {
		return nil, err
	}
	plan.keep = !plan.hasFreeform()
	if k, ok := b.KeptMesh.(*keptRevolve); ok && plan.keep && floor == nil && angular == 0 {
		mesh, placed, err := k.place(ctx, plan)
		if placed || err != nil {
			return mesh, err
		}
	}
	for attempt := 0; ; attempt++ {
		mesh, err := buildRevolveMesh(ctx, plan)
		if err == nil {
			return mesh, nil
		}
		var refine *revolveRefineError
		if !errors.As(err, &refine) {
			// Past a facet ceiling at the chord's own counts, a finer chord, which takes no smaller counts, is past it
			// too. A direct read can admit a mesh past the per-mesh ceiling, so it is not marked.
			if attempt == 0 && revolveproof.IsFacetCeiling(err) && !topo.DirectRead(ctx) {
				err = tessellation.FinerTooLarge(err)
			}
			return nil, err
		}
		// The refinement wrapper is this file's own bookkeeping: a caller that
		// runs out of attempts reads the refusal the last attempt actually hit,
		// with nothing of the retry machinery in its chain.
		if attempt >= maxRevolveRefinements {
			return nil, refine.err
		}
		if floor != nil && refine.retry.Loop >= 0 {
			return nil, sharedCountRefusal(refine, plan.Sagittas)
		}
		if angular > 0 && refine.retry.Loop < 0 {
			return nil, fmt.Errorf(`%w: a shared sweep section needs a higher common angular count`, decaderr.ErrUnsupported)
		}
		if rerr := plan.Refine(plan.resolved, refine.retry); rerr != nil {
			return nil, refine.err
		}
		plan.keep = false
	}
}

// sharedCountRefusal tells the sweep that owns the meridian counts which profile
// loops to chord finer: those the clearance refusal names, or the one loop the
// revolve would have refined itself.
func sharedCountRefusal(refine *revolveRefineError, sagittas [][]float64) error {
	refusal := tessellation.NewExpectedError(
		fmt.Errorf(`%w: a shared sweep profile needs a higher common meridian count`, decaderr.ErrUnsupported))
	if named, ok := errors.AsType[*tessellation.ExpectedError](refine.err); ok {
		refusal.Limits = named.Limits
	}
	if len(refusal.Limits) == 0 {
		loop := refine.retry.Loop
		refusal.Limits = tessellation.LoopLimits{loop: slices.Max(sagittas[loop]) / 2}
	}
	return refusal
}

// ResolveRevolve adapts the payload's private axis and profile records to
// the shared count-independent revolve mesh resolution.
func ResolveRevolve(ctx context.Context, rp revolvePayload) (*revolveplan.Resolution, error) {
	return ResolveRevolveWithLimit(ctx, rp, revolveplan.WorkLimit(rp.Profile))
}

// ResolveRevolveWithLimit applies the composite sweep's shared work ceiling.
func ResolveRevolveWithLimit(ctx context.Context, rp revolvePayload, workLimit uint64) (*revolveplan.Resolution, error) {
	return revolveplan.Resolve(ctx, revolveplan.ResolveInput{
		Lift: rp.Lift(), Loops: append([]loopRecord{rp.Profile.Outer}, rp.Profile.Holes...),
		Charge: rp.ChargedWalk, SnapTol: rp.Ax.SnapTol, RadialLower: rp.Ax.RadialLower, FreeformLower: rp.Ax.FreeformLower,
		Transform: rp.Xform, Corners: rp.AxisCorners(), WorkLimit: workLimit,
	})
}

// planRevolveWithRoles resolves the payload once and spends agent-docs/tessellation-design.md
// §8's tolerance split in its stated order: both coordinate stages are reserved
// against count-independent ceilings, the meridian takes half of what is left
// and chords every circular walk, and the angular sequence takes the remainder.
func planRevolveWithRoles(ctx context.Context, b *topo.Body, rp revolvePayload, chord float64, verify Level, roleOf func(string) string) (*revolvePlan, error) {
	return planRevolveWithRoleCountFloor(ctx, b, rp, chord, verify, roleOf, nil, 0, 0)
}

func planRevolveWithRoleCountFloor(ctx context.Context, b *topo.Body, rp revolvePayload,
	chord float64, verify Level, roleOf func(string) string, floor [][]int, freeformTarget float64,
	angular int) (*revolvePlan, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	byRole := topobuild.FacesByRole(b)
	faceOf := func(role string) (*topo.Face, error) {
		if roleOf != nil {
			role = roleOf(role)
		}
		f, ok := byRole[role]
		if !ok {
			return nil, fmt.Errorf(`%w: the body carries no face for role %q`, decaderr.ErrDegenerate, role)
		}
		return f, nil
	}

	workLimit := revolveplan.WorkLimit(rp.Profile)
	if freeformTarget > 0 {
		workLimit = max(workLimit, sweeprecord.CompositeFitWorkLimit)
	}
	res, err := ResolveRevolveWithLimit(ctx, rp, workLimit)
	if err != nil {
		return nil, err
	}
	sectionWork := freeform.NewFreeformWork()
	sectionWork.RaiseLimit(workLimit)
	section, err := revolveaxis.ChargeOf(rp.Profile, rp.Ax, rp.ReadingDelta(), sectionWork)
	if err != nil {
		return nil, err
	}
	counts, err := revolveplan.PlanCounts(revolveplan.CountInput{
		Resolution: res, Chord: chord, SectionDelta: rp.ReadingDelta(),
		Phi0: rp.Phi0, Phi1: rp.Phi1, Full: rp.Full,
		MeridianFloor: floor, FreeformTarget: freeformTarget, WorkLimit: workLimit, AngularFloor: angular,
	})
	if err != nil {
		return nil, err
	}

	return &revolvePlan{
		body: b, rp: rp, basis: res.Basis, ideal: res.Ideal, loops: res.Loops, resolved: res.Resolved,
		junctions: res.Junctions, faceOf: faceOf, work: &revolveWork{}, Counts: counts,
		deltaCPrior: res.DeltaCPrior, deltaRPrior: res.DeltaRPrior, samplePrior: res.SamplePrior,
		coordMax: res.CoordMax, chord: chord,
		section: section, verify: verify,
	}, nil
}

// buildRevolveMesh is one attempt at the whole mesh, at the plan's current
// counts. A failure a finer chording could still answer is wrapped in a
// revolveRefineError naming what to refine; every other failure is final.
func buildRevolveMesh(ctx context.Context, p *revolvePlan) (*topo.Mesh, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	rp := p.rp
	// sheet is agent-docs/surface-design.md §4.1's own flag, read once: a surface
	// result omits both caps from a partial sweep's wall build
	// (internal/revolveplan/build.go), and every arm below that would otherwise emit a
	// cap, charge a cap-only facet or a cap-only slack term, publish an
	// occupied-volume proof, or run the orientation check that decides
	// nothing on an open mesh reads it to skip that half of the work rather
	// than fault a role this evaluator's own reach never minted. A full
	// revolution mints no cap in either kind for a solid either, so most
	// arms below key on rp.Full alone; sheet is its own separate condition
	// wherever a solid's full-turn behavior and a sheet's differ.
	sheet := rp.SurfaceResult
	p.turn, p.direct, p.uncounted = nil, false, false
	mesh := &topo.Mesh{}
	loopMesh := make([]revLoopMesh, len(p.resolved))
	meridianSamples := make([][]revolvemesh.RevMeridian, len(p.resolved))
	sampleGap := 0.0
	for li := range p.resolved {
		samples, gap, err := revolvesampling.MeridianSamples(
			rp.Lift(), p.loops[li], p.resolved[li], p.junctions[li], p.Meridian[li], p.Sagittas[li],
			p.Freeform[li])
		if err != nil {
			return nil, err
		}
		sampleGap = math.Max(sampleGap, gap)
		loopMesh[li] = revLoopMesh{resolved: p.resolved[li], samples: samples}
		meridianSamples[li] = samples
	}
	if sampleGap > p.samplePrior {
		return nil, fmt.Errorf(`%w: a revolve meridian sample sits farther from the axis coordinates its record denotes than the tolerance split reserved for it`, decaderr.ErrUnsupported)
	}
	if li, k, erased := revolvesampling.OffAxisWalk(p.resolved, meridianSamples); erased {
		return nil, &revolveRefineError{
			err:   fmt.Errorf(`%w: a circular revolve generator chords to a polyline lying entirely on the axis, which sweeps no face`, decaderr.ErrUnsupported),
			retry: revolveplan.Refinement{Loop: li, Walk: k},
		}
	}

	// agent-docs/tessellation-design.md §9's meridian section proof, run for a full
	// and a partial sweep alike and BEFORE any three-dimensional cell is
	// formed: every loop simple and correctly nested, and every non-adjacent
	// chord pair — across loops and WITHIN one loop — clear of the two sagitta
	// tubes the analytic-to-chord homotopy moves inside.
	sectionPts, sectionLoops, sectionSag := revolvesampling.SectionPoints(meridianSamples)
	loopSag := revolveproof.LoopMaxSagitta(sectionSag)
	shapes := make([]tessellation.LoopShape, len(loopSag))
	for li, sag := range loopSag {
		shapes[li] = tessellation.LoopShape{Loop: li, Tol: sag}
	}
	if err := tessellation.RequireShapesClear(shapes)(ctx, sectionPts, sectionLoops, loopSag); err != nil {
		return nil, revolveSectionRetry(loopMesh, err)
	}
	if err := tessellation.RequireWalkClearance(ctx, sectionPts, sectionLoops, sectionSag); err != nil {
		return nil, revolveSectionRetry(loopMesh, err)
	}

	charged := p.work.facets
	// A direct read admits a full turn past the per-mesh ceiling where the section proves it apart at the coordinate
	// allowance reserved for it, which its stored vertices stay within.
	var large func() (bool, error)
	if rp.Full && topo.DirectRead(ctx) {
		large = func() (bool, error) {
			g, err := p.turnGaps(ctx, meridianSamples)
			if err != nil || !g.apart(meridianSamples, p.Angular, proofbound.AbsSumUpper(p.deltaCPrior, p.deltaRPrior)) {
				return false, err
			}
			p.direct = true
			topo.MarkDirectAdmission(ctx)
			return true, nil
		}
	}
	if err := revolvePreflightFacets(loopMesh, p.Angular, rp.Full, sheet, p.work, large); err != nil {
		return nil, err
	}
	facetCount := p.work.facets - charged
	angular, err := revolvemesh.AngularSequence(revolvemesh.AngularInput{
		Phi0: rp.Phi0, Phi1: rp.Phi1, Full: rp.Full, Den: rp.Den,
	}, p.Angular)
	if err != nil {
		return nil, err
	}

	// Rings share their meridian samples with the cell builder, so the
	// emitted vertex indices stay attached to the same samples.
	budget := proofbound.NewWorkBudget(ctx)
	emit := revolvemesh.EmitPlacedRings
	if !p.keep {
		emit = func(loops [][]revolvemesh.RevMeridian, angular revolvemesh.RevolveAngular, basis revolvemesh.RevolveBasis,
			ideal revolvemesh.RevolveBasis3Iv, xform r3.Transform, full bool, budget *proofbound.WorkBudget) (placed, unplaced []r3.Vec, deltaC, deltaR float64, err error) {
			placed, deltaC, deltaR, err = revolvemesh.EmitRings(loops, angular, basis, ideal, xform, full, budget)
			return placed, nil, deltaC, deltaR, err
		}
	}
	vertices, unplaced, deltaC, deltaR, err := emit(
		meridianSamples, angular, p.basis, p.ideal, rp.Xform, rp.Full, budget)
	if err != nil {
		return nil, err
	}
	mesh.Vertices = vertices
	if deltaC > p.deltaCPrior || deltaR > p.deltaRPrior {
		return nil, fmt.Errorf(`%w: this revolve's stored coordinates sit farther from the samples they denote than the tolerance split reserved for them`, decaderr.ErrUnsupported)
	}
	deltaR = math.Min(deltaR, proofbound.RigidRoundAllow(proofbound.AbsSumUpper(p.coordMax, deltaC), proofbound.VecMaxAbs(rp.Xform.Translation())))
	coord := proofbound.AbsSumUpper(deltaC, deltaR)
	mesh.CoordBound = coord

	// Walls, cell by cell. Both rings off the axis give a planar quad on the
	// fixed diagonal; exactly one on the axis gives a fan; both on the axis is
	// a wall only an axis line may erase (agent-docs/tessellation-design.md §9).
	// agent-docs/tessellation-design.md §11's angular homotopy factor, proven ONCE:
	// rotating a cell about the axis is an isometry, so the same reading
	// answers for every cell and every angular interval of it. A sheet
	// publishes no occupied-volume proof at all (agent-docs/surface-design.md §10),
	// so it skips this factor and the per-cell swept volume below rather than
	// prove a figure publishRevolveProof will never read. A level below
	// VerifyAll skips both for the same reason: it publishes neither the area
	// slack nor the occupied-volume bound, so nothing reads either term.
	proofs := p.verify >= VerifyAll
	var angularHomotopy float64
	if proofs && !sheet {
		factor, err := revolvemesh.RevolveAngularHomotopyFactor(angular.Step)
		if err != nil {
			return nil, err
		}
		angularHomotopy = proofbound.RatFloatUp(factor)
	}
	var frame revolvemesh.CellFrame
	if proofs {
		frame = revolvemesh.NewCellFrame(p.ideal, angular)
	}
	faceCells := map[*topo.Face]revFaceExtent{}
	cellSlack := 0.0
	cellVolume := 0.0
	var chords []errorCell
	var shares []topo.SlackRun
	var faces []faceRun
	walls := map[*topo.Face]string{}
	mesh.Triangles = make([][3]int, 0, facetCount)
	mesh.Source = make([]*topo.Face, 0, facetCount)
	for li := range loopMesh {
		lm := loopMesh[li]
		n := len(lm.samples)
		for j := range lm.samples {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			lo, hi := lm.samples[j], lm.samples[(j+1)%n]
			k := lo.Walk
			if lm.resolved.Kinds[k] == wallAxis {
				continue
			}
			if lo.OnAxis && hi.OnAxis {
				return nil, fmt.Errorf(`%w: a revolve generator with both ends on the axis sweeps no face, yet the recorded walk is not an axis line`, decaderr.ErrUnsupported)
			}
			role := fmt.Sprintf("side(%d,%d)", li, lm.resolved.Walks[k].Segs[0])
			face, err := p.faceOf(role)
			if err != nil {
				return nil, err
			}
			walls[face] = role
			first := len(mesh.Triangles)
			revolvemesh.EmitCellTriangles(lo, hi, p.Angular, func(tri [3]int) {
				topobuild.AddTriangle(mesh, tri, face)
			})
			faces = append(faces, faceRun{role: role, end: len(mesh.Triangles)})
			cur := faceCells[face]
			cur.rho = math.Max(cur.rho, math.Max(lo.Rho, hi.Rho))
			cur.sag = math.Max(cur.sag, lo.Sag)
			faceCells[face] = cur
			if !proofs {
				continue
			}
			slack, err := revolveproof.CellSlack(frame, lo, hi, coord)
			if err != nil {
				return nil, err
			}
			cellSlack = proofbound.AbsSumUpper(cellSlack, proofbound.ProductUpper(float64(p.Angular), slack))
			// A circular cell's slack is the integral of the two area densities' absolute difference
			// (revolvemesh.RevolveArcCellSlack), so it holds for any part of one angular interval.
			if lo.Arc != nil {
				shares = append(shares, topo.SlackRun{First: first, Size: (len(mesh.Triangles) - first) / p.Angular,
					Count: p.Angular, Each: slack})
			}
			if !sheet {
				swept := revolvemesh.RevolveCellSweptVolume(lo, hi, angularHomotopy)
				cellVolume = proofbound.AbsSumUpper(cellVolume, swept)
				chords = append(chords, errorCell{loop: li, lo: lo, hi: hi, swept: swept})
			}
		}
	}
	// Σ_cells Icell: one meridian cell's reading answers for each of the nPhi
	// angular intervals it spans.
	if proofs && !sheet {
		cellVolume = proofbound.ProductUpper(cellVolume, float64(p.Angular))
	}

	// Partial caps: one shared triangulation of the meridian region in the
	// (z, ρ) plane, mapped onto the wall vertices at φ0 and φ1. Pole vertices
	// are ordinary samples there, so an on-axis line's edge is shared by both.
	// Their curved trim omits one circular segment per meridian chord, per
	// cap. A surface-result sheet omits both caps (agent-docs/surface-design.md
	// Table W) and so drops this whole term rather than triangulating one:
	// every per-cell wall term above survives, and this cap-only addition is
	// the only term a sheet's area slack drops — the mirror of the prism
	// sheet's own cap slack drop (tessellate.go). A full revolution mints no
	// cap in either kind: the walls already close.
	switch {
	case rp.Full:
		// no cap in either kind.
	case sheet:
		// revolvemesh.EmitCapTriangles' triangulation call is what would
		// otherwise refuse a loop chording to fewer than three meridian
		// samples ("a cap needs at least three boundary samples",
		// triangulate.go); a sheet mints no cap to carry that refusal, so it
		// is restated here directly. requireWalkClearance's own `m < 4`
		// branch (tessellate.go) SKIPS, rather than refuses, a small loop,
		// so it is not a substitute for this check.
		if len(sectionLoops) == 0 || len(sectionLoops[0]) < 3 {
			return nil, fmt.Errorf(`%w: a surface-result revolve wall loop needs at least three meridian samples`, decaderr.ErrDegenerate)
		}
	default:
		capStart, err := p.faceOf(provenance.RoleCapStart)
		if err != nil {
			return nil, err
		}
		capEnd, err := p.faceOf(provenance.RoleCapEnd)
		if err != nil {
			return nil, err
		}
		if err := revolvemesh.EmitCapTriangles(ctx, meridianSamples, sectionPts, sectionLoops,
			angular.Samples-1, func(end, start [3]int) {
				topobuild.AddTriangle(mesh, end, capEnd)
				topobuild.AddTriangle(mesh, start, capStart)
				faces = append(faces, faceRun{role: provenance.RoleCapEnd, end: len(mesh.Triangles) - 1},
					faceRun{role: provenance.RoleCapStart, end: len(mesh.Triangles)})
			}); err != nil {
			return nil, err
		}
		if proofs {
			capSlack, err := revolvesampling.CapSegmentArea(p.resolved, p.Meridian, p.Freeform)
			if err != nil {
				return nil, err
			}
			cellSlack = proofbound.AbsSumUpper(cellSlack,
				proofbound.ProductUpper(2, capSlack))
		}
	}
	if len(mesh.Triangles) == 0 {
		return nil, fmt.Errorf(`%w: this revolve's recorded section sweeps no face`, decaderr.ErrDegenerate)
	}

	// A reflected placement flips handedness, turning every counter-clockwise
	// winding clockwise; reversing them restores outward orientation.
	if rp.Reflected() {
		for i := range mesh.Triangles {
			mesh.Triangles[i][1], mesh.Triangles[i][2] = mesh.Triangles[i][2], mesh.Triangles[i][1]
		}
	}

	// A BodySolid keeps the closed-mesh audit plus its own pole-vertex safety
	// net (tessellation.RequireVertexLinks, §9); a BodySheet runs
	// agent-docs/tessellation-design.md §1.2's manifold-with-boundary audit plus
	// its own cycle-or-path vertex-link safety net in their place
	// (requireMeshAudit, tessellate.go — the same dispatch the prism sheet
	// path already reaches). A full revolution's sheet carries no free edge
	// at all, so topobuild.RequireSheetMesh agrees with tessellation.RequireClosedMesh with no arm
	// of its own (agent-docs/surface-design.md §14).
	if sheet {
		if err := topobuild.RequireSheetMesh(ctx, p.body, mesh); err != nil {
			return nil, err
		}
	} else {
		if err := tessellation.RequireClosedMesh(mesh.Triangles); err != nil {
			return nil, fmt.Errorf(`%w: this revolve's cells do not close into a watertight boundary`, decaderr.ErrUnsupported)
		}
		if err := tessellation.RequireVertexLinks(ctx, len(mesh.Vertices), mesh.Triangles); err != nil {
			return nil, err
		}
	}
	// Every facet keeps a positive area under the displacement this mesh
	// carries, at every verification level (agent-docs/tessellation-design.md §1's
	// Geometry row, §9's own paragraph): a zero-area facet has no normal, so a
	// renderer and the boolean both need it.
	room := coord
	if p.keep {
		room = keptmesh.RoomFor(coord, proofbound.AbsSumUpper(p.coordMax, deltaC), rp.Xform)
	}
	facets, err := checkFacets(ctx, p, mesh.Vertices, mesh.Triangles, meridianSamples, coord, room)
	if err != nil {
		return nil, err
	}
	// The signed-volume orientation check decides nothing on an open mesh:
	// the sum is anchor-dependent when nothing pins where the missing
	// material would have been (agent-docs/tessellation-design.md §1.2). A
	// partial-sweep sheet is open and skips it; a solid, or a full-turn
	// sheet — which carries no free edge at all — is closed and keeps it.
	volume := 0.0
	if !sheet || rp.Full {
		anchor := rp.Xform.Apply(p.basis.A3)
		if !proofbound.FiniteVec(anchor) {
			return nil, errRevolveOrientation
		}
		sign, size := tessellation.SixfoldVolume(mesh.Vertices, mesh.Triangles, anchor)
		if sign <= 0 {
			return nil, errRevolveOrientation
		}
		volume = math.Max(0, freeform.DownRound(size/6))
	}

	area, freeformVolume, err := publishRevolveProof(budget, mesh, faceCells, p, deltaC, deltaR, cellSlack, shares, cellVolume, heldFacets{mesh})
	if err != nil {
		return nil, err
	}
	if mesh.SymDiffOK {
		if err := locate(budget, mesh, p, chords, area, freeformVolume, deltaC, deltaR); err != nil {
			return nil, err
		}
	}
	if p.keep {
		kept := &keptRevolve{
			record: rp, verify: p.verify, counts: p.Counts, samples: meridianSamples,
			unplaced: unplaced, triangles: slices.Clone(mesh.Triangles), faces: faces, walls: make(map[string]revFaceExtent, len(faceCells)),
			deltaC: deltaC, deltaR: deltaR, facets: facets, volume: volume, area: area,
			cellSlack: cellSlack, shares: shares, cellVolume: cellVolume, chords: chords, direct: p.direct,
		}
		for face, extent := range faceCells {
			kept.walls[walls[face]] = extent
		}
		if facets.Check != nil {
			facets.Admits = spanAdmitted(kept.unplaced, kept.triangles, p.coordMax, deltaC)
		}
		mesh.Kept = kept
	}
	p.limitReaders(mesh, coord)
	return mesh, nil
}

var errRevolveOrientation = fmt.Errorf(`%w: this revolve's assembled cells do not enclose a positive volume`, decaderr.ErrUnsupported)

// revFaceExtent is what one source face's own §10.1 bound reads: the largest
// radius any of its cells reaches, which sets its angular displacement, and the
// largest meridian sagitta any of them carries.
type revFaceExtent struct {
	rho, sag float64
}

// revolveSectionRetry turns a section-proof refusal into the deterministic
// refinement agent-docs/tessellation-design.md §3 names: the FIRST FAILING meridian
// walk in payload order.
//
// A within-loop gate names the two chords it refused, so the walk one of them
// belongs to is the one refined. A cross-loop gate names no walk, so it falls
// back to the first circular walk in payload order. Either way only a CIRCULAR
// walk is worth refining: a straight generator chords nothing along the
// meridian and its tube is already zero, so a section of straight generators
// alone states a refusal that is final and is returned unchanged. A refusal
// that is not the clearance gate's — a canceled context, an exhausted work
// budget — is returned unchanged too.
func revolveSectionRetry(loops []revLoopMesh, err error) error {
	if !errors.Is(err, decaderr.ErrDegenerate) {
		return err
	}
	var named *tessellation.SectionClearanceError
	if errors.As(err, &named) && named.Loop < len(loops) {
		lm := loops[named.Loop]
		for _, j := range [2]int{named.A, named.B} {
			if j < 0 || j >= len(lm.samples) {
				continue
			}
			k := lm.samples[j].Walk
			if lm.resolved.Walks[k].IsCircular() {
				return &revolveRefineError{err: err, retry: revolveplan.Refinement{Loop: named.Loop, Walk: k}}
			}
		}
	}
	for li, lm := range loops {
		for k, w := range lm.resolved.Walks {
			if w.IsCircular() {
				return &revolveRefineError{err: err, retry: revolveplan.Refinement{Loop: li, Walk: k}}
			}
		}
	}
	return err
}

type revolveWalkView []revolveWalks

func (loops revolveWalkView) Len() int                        { return len(loops) }
func (loops revolveWalkView) Walks(i int) []survey2d.SideWalk { return loops[i].Walks }

// revolvePreflightFacets adapts the builder's loops to the facet budget.
func revolvePreflightFacets(loops []revLoopMesh, nPhi int, full, sheet bool, work *revolveWork,
	large func() (bool, error)) error {
	state := revolveproof.FacetWork{Facets: work.facets, Proven: large}
	if err := revolveproof.PreflightFacets(revolveFacetLoops(loops), nPhi, full, sheet, &state); err != nil {
		return err
	}
	work.facets = state.Facets
	return nil
}

type revolveFacetLoops []revLoopMesh

func (loops revolveFacetLoops) Len() int                                { return len(loops) }
func (loops revolveFacetLoops) Samples(i int) []revolvemesh.RevMeridian { return loops[i].samples }
func (loops revolveFacetLoops) AxisWalk(i, walk int) bool {
	return loops[i].resolved.Kinds[walk] == wallAxis
}

// publishRevolveProof writes agent-docs/tessellation-design.md §2's proof record for
// the assembled mesh: §10.1's per-face two-sided displacement, §10.2's area
// slack, and §11's occupied-volume bound.
//
// A wall face carries its own meridian and angular displacement, each computed
// at the largest figure its own cells reach rather than at the mesh's, plus
// both coordinate stages; a partial cap carries the mesh's meridian
// displacement and the coordinate stages, since a cap's own trim is exact
// wherever the meridian is straight. volSymDiff composes §11's four stages
// (revolve_volume.go) rather than bound × held area, which §11
// forbids outright, and only that composition sets symDiffOK.
//
// A [BodySheet] encloses no region, so there is no occupied volume to prove
// (agent-docs/surface-design.md §10): it publishes the face bounds and area slack
// above, unchanged, and then returns before touching volSymDiff or
// symDiffOK at all, leaving both their permanent zero/false values — the
// same permanent absence the prism sheet path documents (tessellate.go).
// cellVolume stays at the zero buildRevolveMesh started it from and is never read. It returns its bound on the
// mesh's area with every vertex moved by deltaC + deltaR and the free-form
// meridian's term of the volume error, both 0 for a sheet. Each facet and each
// free-form cell those read charges budget. facets reads the sums over the facets.
func publishRevolveProof(budget *proofbound.WorkBudget, m *topo.Mesh, faceCells map[*topo.Face]revFaceExtent, p *revolvePlan, deltaC, deltaR, cellSlack float64,
	shares []topo.SlackRun, cellVolume float64, facets facetAreas) (area, freeform float64, err error) {
	coord := proofbound.AbsSumUpper(deltaC, deltaR)
	// moved is the section displacement every face reads beside its chording
	// and coordinate stages (revolvePlan.section); zero folds nothing.
	moved := func(bound float64) float64 {
		if delta := p.rp.ReadingDelta(); delta > 0 {
			return proofbound.AbsSumUpper(bound, delta)
		}
		return bound
	}
	if proofbound.UpRound(moved(proofbound.AbsSumUpper(p.MeridianDelta, p.AngularDelta, coord))) > p.chord {
		// The chording component must stay inside the requested tolerance, and
		// revolvemesh.RevolveBudget already reserved both coordinate stages out of it
		// before the counts were chosen. Reaching here would mean the
		// reservation did not hold, which is a proof failure rather than a
		// coarser mesh (agent-docs/tessellation-design.md §8).
		return 0, 0, fmt.Errorf(`%w: this revolve mesh's chording exceeds the tolerance its own budget reserved for it`, decaderr.ErrUnsupported)
	}
	for f, ext := range faceCells {
		bound := proofbound.UpRound(moved(proofbound.AbsSumUpper(ext.sag, tessellation.ChordSagitta(ext.rho, p.Sweep, p.Angular), coord)))
		if proofbound.IsNonFinite(bound) {
			return 0, 0, fmt.Errorf(`%w: a revolve wall face's composed displacement is not finite`, decaderr.ErrUnsupported)
		}
		topobuild.SetFaceBound(m, f, bound)
	}
	capBound := proofbound.UpRound(moved(proofbound.AbsSumUpper(p.MeridianDelta, coord)))
	for _, f := range m.Source {
		if _, ok := m.FaceBound[f]; !ok {
			topobuild.SetFaceBound(m, f, capBound)
		}
	}
	if proofbound.IsNonFinite(m.Bound) {
		return 0, 0, fmt.Errorf(`%w: this revolve mesh states no finite displacement bound`, decaderr.ErrUnsupported)
	}
	if p.verify < VerifyAll {
		// The face bounds above are complete and published; §10.2's area slack
		// and §11's occupied-volume bound were never composed, so neither is
		// stated (tessellateContext's withholdProofs drops the zeroes they
		// would otherwise leave behind).
		return 0, 0, nil
	}
	slack := proofbound.AbsSumUpper(cellSlack, facets.moved(coord))
	if allow := revolveaxis.SectionAreaAllow(p.rp.ReadingDelta(), p.Sweep, p.rp.Sweep().Bound,
		p.resolved, !p.rp.Full && !p.rp.SurfaceResult, p.section); allow > 0 {
		slack = proofbound.AbsSumUpper(slack, allow)
	}
	if proofbound.IsNonFinite(slack) {
		return 0, 0, fmt.Errorf(`%w: this revolve mesh states no finite area slack`, decaderr.ErrUnsupported)
	}
	m.AreaSlack = slack
	m.SetSlackRuns(shares)
	if p.rp.SurfaceResult {
		return 0, 0, nil
	}
	area, err = facets.area(budget, coord)
	if err != nil {
		return 0, 0, err
	}
	freeform, err = revolveproof.FreeformMeridianMoment(budget, p.Freeform, revolveWalkView(p.resolved), p.Sweep, p.rp.Full)
	if err != nil {
		return 0, 0, err
	}
	sym, err := revolveSymDiff(area, freeform, p, cellVolume, deltaC, deltaR)
	if err != nil {
		return 0, 0, err
	}
	if allow := revolveaxis.SectionVolumeAllow(p.rp.ReadingDelta(), p.Sweep, p.rp.Sweep().Bound, p.section); allow > 0 {
		sym = proofbound.AbsSumUpper(sym, allow)
	}
	m.VolSymDiff = sym
	m.SymDiffOK = true
	return area, freeform, nil
}

// ArcRole maps the revolve reduction's source roles to those minted by
// sweeprecord.FinishArc. A reversed axis exchanges only the two cap names.
func ArcRole(reverseCaps bool) func(string) string {
	return func(role string) string {
		if suffix, ok := strings.CutPrefix(role, "side("); ok {
			return "side(0," + suffix
		}
		if reverseCaps {
			switch role {
			case provenance.RoleCapStart:
				return provenance.RoleCapEnd
			case provenance.RoleCapEnd:
				return provenance.RoleCapStart
			}
		}
		return role
	}
}

// FitChord is the first of chord, 2·chord and so on, doubled at most rungs times, at which the mesh of rp on b stays
// within the facet ceiling. ok is false where none does. rp's meridian must lie clear of the axis.
func FitChord(ctx context.Context, b *topo.Body, rp revolvePayload, chord float64, rungs int) (float64, bool, error) {
	for range rungs + 1 {
		err := preflightChord(ctx, b, rp, chord)
		var limit *proofbound.WorkLimitError
		switch {
		case err == nil:
			return chord, true, nil
		case !errors.As(err, &limit):
			return 0, false, ctx.Err()
		}
		chord *= 2
	}
	return 0, false, nil
}

// preflightChord is the facet ceiling check of buildRevolveMesh's first attempt at chord, for a meridian clear of the
// axis, where every chord of every walk sweeps two facets per angular step. It samples no meridian.
func preflightChord(ctx context.Context, b *topo.Body, rp revolvePayload, chord float64) error {
	p, err := planRevolveWithRoles(ctx, b, rp, chord, VerifyAll, nil)
	if err != nil {
		return err
	}
	loops := make([]revLoopMesh, len(p.resolved))
	for li := range p.resolved {
		loops[li].resolved = p.resolved[li]
		for k, n := range p.Meridian[li] {
			loops[li].samples = append(loops[li].samples, slices.Repeat([]revolvemesh.RevMeridian{{Walk: k}}, n)...)
		}
	}
	return revolvePreflightFacets(loops, p.Angular, rp.Full, rp.SurfaceResult, p.work, nil)
}
