package capblend

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/capband"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/filletband"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stationbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/tessellation"
)

// LoopMesh is one recorded loop's complete chording: the walks the
// build resolved, the offset joins the cap contour is trimmed at, the ONE chord
// count per walk every level of that loop reads, and the plane-local samples
// and mesh vertices that count produced.
//
// A loop chamfered on either cap carries a cap contour ring as well as its side
// ring. The contour does not depend on WHICH cap the loop is chamfered on — the
// in-plane offset is the same either way (MixedOffsetProfile) —
// so the samples are resolved once and lifted to whichever cap level(s) the
// selection named.
type LoopMesh struct {
	LoopIndex int
	Loop      sectionrecord.LoopRecord
	Walks     []survey2d.SideWalk
	// Joins is the per-corner offset join capband.OffsetJoins resolves, nil for an
	// unchamfered loop and for the one cornerless closed circle (Whole).
	Joins          []offset2d.Join
	Whole          bool
	OnStart, OnEnd bool
	Chamfered      bool
	ZLo, ZHi       proofbound.BoundedScalar
	Count          []int     // the shared chord count of walk i
	SideSag        []float64 // walk i's own side-directrix sagitta at that count
	CapSag         []float64 // walk i's cap-directrix sagitta at that count
	CapRadius      []float64
	CapTh0, CapTh1 []float64
	ArcCount       []int // a reflex corner's connector-arc chord count, 0 elsewhere
	ArcSag         []float64
	ArcTh0, ArcTh1 []float64
	LocusGap       []float64 // corner i's ruling-versus-locus gap, both caps alike
	SidePts        []sectionrecord.Point2
	SideBound      []proofbound.WalkEndBound
	SideStart      []int // walk i's first side sample
	CapPts         []sectionrecord.Point2
	CapBound       []proofbound.WalkEndBound
	CapWallStart   []int // walk i's first cap sample
	// CapMotion is each cap sample's plane-local displacement from the point
	// agent-docs/tessellation-reach-design.md §7's ideal polyhedron B1 places there,
	// filled by CapMotion only when the occupied-volume proof is built.
	// It answers a different question from CapBound — a station's gap from the
	// held offset circle — and never replaces it.
	CapMotion      []float64
	CapArcStart    []int // corner i's first connector-arc sample, −1 when not reflex
	SideLo, SideHi []int // mesh vertices of each side sample at ZLo and ZHi
	CapLoV, CapHiV []int // mesh vertices of each cap sample at z0 and z1
	// The fields below are set only on a loop with trimmed wall strips
	// (strips.go). CapCount is walk i's number of cap samples where it differs
	// from Count, and CapChords the number of equal chords that bounds its cap
	// ring. SeamPts, SeamS (offset over dc) and SeamBound are the seam points,
	// with SeamLo and SeamHi their mesh vertices at z0 and z1.
	CapCount       []int
	CapChords      []int
	SeamPts        []sectionrecord.Point2
	SeamS          []float64
	SeamBound      []float64
	SeamLo, SeamHi []int
	strips         [][][3]stripRef
	stripSag       []float64
	// pairedBound and pairedGap are lower bounds on the departure the
	// index-paired cells of each strip wall charge its face and its area slack,
	// and pairedCells their counts (HoldStrips). charges is what EmitBand then
	// charged the strips.
	pairedBound, pairedGap []float64
	pairedCells            []int
	charges                []stripCharge
}

// Proof passes the numeric loop record without copying its walk or sample slices.
func (lm *LoopMesh) Proof() tessellation.CapBlendLoopProof {
	return tessellation.CapBlendLoopProof{
		Walks: lm.Walks, Count: lm.Count,
		SideSag: lm.SideSag, CapSag: lm.CapSag,
		CapRadius: lm.CapRadius, CapTh0: lm.CapTh0, CapTh1: lm.CapTh1,
		CapChords: lm.CapChords,
		ArcCount:  lm.ArcCount, ArcSag: lm.ArcSag,
		ArcTh0: lm.ArcTh0, ArcTh1: lm.ArcTh1,
		ZLo: lm.ZLo, ZHi: lm.ZHi,
		Chamfered: lm.Chamfered, OnStart: lm.OnStart, OnEnd: lm.OnEnd,
	}
}

// connectorsAdmitted reports whether the payload's mesh charges a reflex
// corner's apex fan: a prism cap-loop chamfer. A draft, a fillet and a
// loft-source band keep every connector station unbounded, so a reflex corner
// there stays refused by the admission (cornerClass).
func connectorsAdmitted(cbp Payload) bool {
	return !cbp.Draft && !cbp.Fillet && cbp.LoftSource == nil
}

// CapMotion reads the loop's numeric record through internal/tessellation, and
// circle turns through ctx's station caches.
func CapMotion(ctx context.Context, budget *proofbound.WorkBudget, cbp Payload, lm *LoopMesh) error {
	// A restated arc moves every connector station by at most its shift, which
	// the connector's order check charges (§7.1).
	shift := 0.0
	if _, restate := cbp.cornerClass(); restate {
		terms, ok := capband.OffRadiusLoop(lm.Loop, cbp.loopReach(lm))
		if !ok {
			return fmt.Errorf(`%w: this %s's restated arcs state no finite shift`, decaderr.ErrUnsupported, cbp.Noun())
		}
		shift = terms.Shift
	}
	in := tessellation.CapBlendMotionInput{
		RestateShift:      shift,
		CapBlendLoopProof: lm.Proof(),
		Loop:              lm.LoopIndex, Segments: lm.Loop.Segments,
		CapPts: slices.Clone(lm.CapPts), CapWallStart: lm.CapWallStart, CapCount: lm.CapCount,
		Whole: lm.Whole, D: cbp.LoopOffset(lm.LoopIndex), DDelta: cbp.LoopSetback(lm.LoopIndex).DcDelta,
		Amounts:    cbp.WalkAmounts(lm.LoopIndex, lm.Walks, cbp.LoopOffset(lm.LoopIndex)),
		Connectors: connectorsAdmitted(cbp),
		Joins:      SampleJoins(lm.Joins), CapArcStart: lm.CapArcStart, CapBound: lm.CapBound,
		SideBound: lm.SideBound, SideStart: lm.SideStart,
	}
	in.BandDelta[0], in.HasBandDelta[0] = cbp.BandDelta[BandKey{Loop: lm.LoopIndex, Start: true}]
	in.BandDelta[1], in.HasBandDelta[1] = cbp.BandDelta[BandKey{Loop: lm.LoopIndex, Start: false}]
	offsetBound := stationbound.CapOffsetStationBoundFunc(ctx)
	stationBound := offsetBound
	if cbp.Fillet {
		// An LF9′ arc's cap stations all sit on its pole, the stated contour
		// there (filletband.PoleStationCentre).
		stationBound = func(seg sectionrecord.CurveSegment, k, n int, off *big.Rat, heldU, heldV float64) proofbound.WalkEndBound {
			if c, ok := filletband.PoleStationCentre(seg, off); ok {
				cu, cv := proofarith.FloatRat(c.U), proofarith.FloatRat(c.V)
				return proofbound.WalkEndBound{
					U: proofbound.IntervalFloatError(proofbound.PointInterval(cu), heldU),
					V: proofbound.IntervalFloatError(proofbound.PointInterval(cv), heldV),
				}
			}
			return offsetBound(seg, k, n, off, heldU, heldV)
		}
	}
	motion, err := tessellation.CapBlendCapMotion(budget, in, stationBound)
	if err != nil {
		return err
	}
	lm.CapMotion = motion
	return nil
}

// ChordVolume adapts the resolved loops to the slice-wise proof. Every
// lm.CapMotion must be filled first (CapMotion): the connector term reads it.
func ChordVolume(cbp Payload, lms []LoopMesh) float64 {
	loops := make([]tessellation.CapBlendLoopProof, len(lms))
	for i := range lms {
		loops[i] = lms[i].Proof()
	}
	height := [2]float64{
		proofbound.AbsSumUpper(cbp.Start.Ds, cbp.Start.DsDelta),
		proofbound.AbsSumUpper(cbp.End.Ds, cbp.End.DsDelta),
	}
	if cbp.Draft {
		h := cbp.DraftBandHeightUpper()
		height = [2]float64{h, h}
	}
	total := tessellation.CapBlendChordVolume(height, loops)
	if !connectorsAdmitted(cbp) {
		return total
	}
	for i := range lms {
		total = proofbound.AbsSumUpper(total, ConnectorVolume(cbp, &lms[i], height))
	}
	return total
}

// ConnectorsProven reports whether lm, if it has a reflex connector, states a finite motion for every cap station: the
// connectors' own, and those of the walls beside them, where each fan ends. The stations of a connector whose order the
// proof cannot decide have none (tessellation.CapBlendCapMotion), and such a mesh proves no occupied volume.
// lm.CapMotion must be filled first (CapMotion).
func ConnectorsProven(lm *LoopMesh) bool {
	if !slices.ContainsFunc(lm.CapArcStart, func(start int) bool { return start >= 0 }) {
		return true
	}
	return !slices.ContainsFunc(lm.CapMotion, proofbound.IsNonFinite)
}

// ConnectorVolume is the chord term of the apex fans of one loop's reflex connectors, a part of Mchord
// (agent-docs/tessellation-reach-design.md §7, "Reflex connector"). height is each cap's band height, and
// lm.CapMotion must be filled first (CapMotion).
func ConnectorVolume(cbp Payload, lm *LoopMesh, height [2]float64) float64 {
	in := tessellation.CapBlendMotionInput{
		CapBlendLoopProof: lm.Proof(), CapWallStart: lm.CapWallStart, CapArcStart: lm.CapArcStart,
	}
	return tessellation.CapBlendConnectorVolume(
		height, in, lm.CapPts, lm.CapMotion, cbp.LoopOffset(lm.LoopIndex), cbp.LoopSetback(lm.LoopIndex).DcDelta)
}

// NearTangentVolume is agent-docs/modify-design.md Part D §9.1.1's corner charge for a
// draft view's or a cap-loop chamfer's mesh: over the band's height, every
// near-tangent line–arc join's disc πρ²/4, for every straight walk with a
// near-tangent end the strip 3ελ, and for every near-tangent join of two arcs
// ρλ + 2.08ρ² (its last cell's twist and the curvilinear triangle between the
// two radial feet and the true corner, or the segment the chamfer's connector
// arc closes there), with λ the loop's held span plus twice its largest
// vertex motion and restatement shift (OffRadiusMotion) and twice its largest
// ρ. A draft's height is its whole sweep; a chamfer loop's is the sum of its
// bands' axial setbacks, since its trimmed wall meets every corner at the
// recorded point. It is zero for a payload whose mesh charges no near-tangent
// join (cornerClass) and for a band with none, so such a band's proof is
// unchanged, and a band with no join of two arcs sums only its line–arc
// terms. lms must carry CapMotion.
func NearTangentVolume(budget *proofbound.WorkBudget, cbp Payload, lms []LoopMesh) (float64, error) {
	sharp, restate := cbp.cornerClass()
	if sharp == nil {
		return 0, nil
	}
	// 0.79 > π/4 and 2.08 > (1 + π)/2.
	const quarterPiUpper, twoArcSquareUpper = 0.79, 2.08
	total := 0.0
	for li := range lms {
		lm := &lms[li]
		if !lm.Chamfered || lm.Whole {
			continue
		}
		height := cbp.bandHeightUpper(lm)
		amounts, amountDelta := sharp(lm.LoopIndex, lm.Walks)
		// A reflex corner's connector is charged by ChordVolume and CapMotion,
		// not here: only a chamfer (restate) admits it.
		var reflex []bool
		if restate && lm.Joins != nil {
			reflex = make([]bool, len(lm.Joins))
			for k, j := range lm.Joins {
				reflex[k] = j.Arc
			}
		}
		charges, err := capband.NearTangentCharges(budget, lm.Loop, lm.Walks, amounts, amountDelta, restate, reflex)
		if err != nil {
			return 0, err
		}
		shift := 0.0
		if restate {
			terms, ok := capband.OffRadiusLoop(lm.Loop, cbp.loopReach(lm))
			if !ok {
				return 0, fmt.Errorf(`%w: this %s's restated arcs state no finite shift`, decaderr.ErrUnsupported, cbp.Noun())
			}
			shift = terms.Shift
		}
		rhoMax, discs, arcRho, arcSquares := 0.0, 0.0, 0.0, 0.0
		for _, c := range charges {
			rhoMax = math.Max(rhoMax, c.Rho)
			if c.TwoArcs {
				arcRho = proofbound.AbsSumUpper(arcRho, c.Rho)
				arcSquares = proofbound.AbsSumUpper(arcSquares, proofbound.ProductUpper(twoArcSquareUpper, proofbound.ProductUpper(c.Rho, c.Rho)))
				continue
			}
			discs = proofbound.AbsSumUpper(discs, proofbound.ProductUpper(quarterPiUpper, proofbound.ProductUpper(c.Rho, c.Rho)))
		}
		n := len(lm.Walks)
		epsSum := 0.0
		for i, w := range lm.Walks {
			if w.IsCircular() {
				continue
			}
			epsSum = proofbound.AbsSumUpper(epsSum, math.Max(charges[i].Eps, charges[(i+1)%n].Eps))
		}
		if discs == 0 && epsSum == 0 && arcRho == 0 {
			continue
		}
		lambda := proofbound.AbsSumUpper(loopSpanUpper(lm), 2*proofbound.AbsSumUpper(loopMotionUpper(lm), shift), 2*rhoMax)
		strips := proofbound.ProductUpper(3, proofbound.ProductUpper(epsSum, lambda))
		slice := proofbound.AbsSumUpper(discs, strips)
		if arcRho > 0 {
			// Only a loop with a near-tangent join of two arcs adds this, so
			// every other loop sums exactly its line–arc terms.
			slice = proofbound.AbsSumUpper(slice, proofbound.ProductUpper(arcRho, lambda), arcSquares)
		}
		total = proofbound.AbsSumUpper(total, proofbound.ProductUpper(height, slice))
	}
	if proofbound.IsNonFinite(total) {
		return 0, fmt.Errorf(`%w: this %s's near-tangent corner charge is not finite`, decaderr.ErrUnsupported, cbp.Noun())
	}
	return total, nil
}

// loopSpanUpper bounds the diameter of a loop's held side and cap samples in
// the plane: the diagonal of their bounding box.
func loopSpanUpper(lm *LoopMesh) float64 {
	minU, minV := math.Inf(1), math.Inf(1)
	maxU, maxV := math.Inf(-1), math.Inf(-1)
	for _, pts := range [][]sectionrecord.Point2{lm.SidePts, lm.CapPts} {
		for _, p := range pts {
			minU, maxU = math.Min(minU, p.U), math.Max(maxU, p.U)
			minV, maxV = math.Min(minV, p.V), math.Max(maxV, p.V)
		}
	}
	if minU > maxU {
		return 0
	}
	return proofbound.Radius2D(proofbound.UpRound(maxU-minU), proofbound.UpRound(maxV-minV))
}

// loopMotionUpper is the largest plane-local distance between a loop's held
// sample and the ideal polyhedron's point it stands for: each side sample's
// own bound and each cap sample's CapMotion.
func loopMotionUpper(lm *LoopMesh) float64 {
	worst := 0.0
	for _, b := range lm.SideBound {
		worst = math.Max(worst, proofbound.WalkEndBoundAllow(b))
	}
	for _, m := range lm.CapMotion {
		worst = math.Max(worst, m)
	}
	return worst
}

// ChordLoop resolves ONE loop's walks the way capblend.BuildBand does and
// chords each of them ONCE, at the single count every level of that loop then
// reads (agent-docs/tessellation-reach-design.md §7).
//
// For a circular wall of a chamfered loop the count is the larger of what the
// wall's own arc needs and what its cap-level offset arc needs, so the side
// ring, the band patch and the cap contour all carry the same number of
// stations and the band's strips meet along shared vertices rather than along
// two independently sampled polylines. A straight wall needs one sample; a
// reflex corner's connector arc is a directrix of its own and chords with its
// own count.
func ChordLoop(ctx context.Context, budget *proofbound.WorkBudget, cbp Payload, li int, loop sectionrecord.LoopRecord, chord float64, work *freeform.FreeformWork) (LoopMesh, error) {
	return ChordLoopAtLeast(ctx, budget, cbp, li, loop, chord, nil, work)
}

// ChordLoopAtLeast is ChordLoop with no fewer than least[i] chords on the circular wall of walk i. A nil least asks for
// none. A band takes it where another band chords the same wall more finely.
func ChordLoopAtLeast(ctx context.Context, budget *proofbound.WorkBudget, cbp Payload, li int, loop sectionrecord.LoopRecord, chord float64, least []int, work *freeform.FreeformWork) (LoopMesh, error) {
	lm, err := countLoop(ctx, budget, cbp, li, loop, chord, least, work)
	if err != nil {
		return LoopMesh{}, err
	}
	if err := emitSamples(ctx, budget, cbp, &lm); err != nil {
		return LoopMesh{}, err
	}
	return lm, nil
}

// countLoop is ChordLoopAtLeast without the samples, which emitSamples adds.
func countLoop(ctx context.Context, budget *proofbound.WorkBudget, cbp Payload, li int, loop sectionrecord.LoopRecord, chord float64, least []int, work *freeform.FreeformWork) (LoopMesh, error) {
	if err := ctx.Err(); err != nil {
		return LoopMesh{}, err
	}
	cl, err := OneLoopCornerLoop(budget, loop, work)
	if err != nil {
		return LoopMesh{}, err
	}
	walks := cl.Walks
	n := len(walks)
	lm := LoopMesh{
		LoopIndex: li,
		Loop:      loop,
		Walks:     walks,
		Whole:     n == 1 && walks[0].Closed,
		OnStart:   cbp.StartLoops[li],
		OnEnd:     cbp.EndLoops[li],
	}
	lm.Chamfered = lm.OnStart || lm.OnEnd

	lm.ZLo = proofbound.MeasuredScalar(cbp.Z0, cbp.Z0Delta)
	lm.ZHi = proofbound.MeasuredScalar(cbp.Z1, cbp.Z1Delta)
	if lm.OnStart {
		lm.ZLo = proofbound.BoundedAdd(lm.ZLo, proofbound.MeasuredScalar(cbp.Start.Ds, cbp.Start.DsDelta))
	}
	if lm.OnEnd {
		lm.ZHi = proofbound.BoundedSub(lm.ZHi, proofbound.MeasuredScalar(cbp.End.Ds, cbp.End.DsDelta))
	}
	if cbp.Draft {
		// A draft band's side level is the near cap itself, and no trimmed
		// wall separates two side rings.
		lm.ZLo = cbp.DraftNearLevel()
		lm.ZHi = lm.ZLo
	}

	if lm.Chamfered && !lm.Whole {
		lm.Joins, err = cbp.OffsetJoins(budget, li, cl, cbp.LoopOffset(li))
		if err != nil {
			return LoopMesh{}, err
		}
	}

	if err := lm.chordCounts(budget, cbp, chord, least); err != nil {
		return LoopMesh{}, err
	}
	return lm, nil
}

// chordCounts chooses lm's chord counts and reads the sagittas, windows and
// corner gaps they leave.
func (lm *LoopMesh) chordCounts(budget *proofbound.WorkBudget, cbp Payload, chord float64, least []int) error {
	li := lm.LoopIndex
	chords, err := tessellation.ChordCapBlendLoop(tessellation.CapBlendChordInput{
		Walks: lm.Walks, Segments: lm.Loop.Segments, Joins: SampleJoins(lm.Joins),
		Whole: lm.Whole, Chamfered: lm.Chamfered, D: cbp.LoopOffset(li), Chord: chord,
		Setback: ProofSetback(cbp.LoopSetback(li)), FootDelta: cbp.LoopBandDelta(li), Least: least,
	}, budget, func(w survey2d.SideWalk, d float64) (float64, error) {
		// A collapsed walk, an LF9 sphere or an LF9′ arc, has no cap
		// segment. Every LF9′ candidate reaching the mesh passed PoleRead when
		// the band was built (filletband.OffsetJoins refuses the rest).
		if cbp.Fillet && (filletband.SphereWalk(w, d) || filletband.PoleCandidate(w, d)) {
			return 0, nil
		}
		// A subset draft's kept wall keeps its own radius (offset2d.DraftWalkAmounts).
		if cbp.Draft {
			return capband.WallRadius(w, offset2d.DraftWalkAmounts(cbp.DraftKept, li, []survey2d.SideWalk{w}, d)[0], offset2d.ShellTol)
		}
		return capband.BandRadius(w, d, offset2d.ShellTol)
	}, capband.WallSweep)
	if err != nil {
		return err
	}
	lm.Count, lm.SideSag, lm.CapSag = chords.Count, chords.SideSag, chords.CapSag
	lm.CapRadius, lm.CapTh0, lm.CapTh1 = chords.CapRadius, chords.CapTh0, chords.CapTh1
	lm.ArcCount, lm.ArcSag = chords.ArcCount, chords.ArcSag
	lm.ArcTh0, lm.ArcTh1, lm.LocusGap = chords.ArcTh0, chords.ArcTh1, chords.LocusGap
	return nil
}

// emitSamples adapts the resolved offset joins to the shared sampler.
func emitSamples(ctx context.Context, budget *proofbound.WorkBudget, cbp Payload, lm *LoopMesh) error {
	return sampleLoop(ctx, budget, cbp, lm, false)
}

// sampleLoop is emitSamples, without the stations' bounds where pointsOnly is set.
func sampleLoop(ctx context.Context, budget *proofbound.WorkBudget, cbp Payload, lm *LoopMesh, pointsOnly bool) error {
	samples, err := tessellation.SampleCapBlend(tessellation.CapBlendSampleInput{
		Walks: lm.Walks, Segments: lm.Loop.Segments, Joins: SampleJoins(lm.Joins),
		Count: lm.Count, CapRadius: lm.CapRadius, CapTh0: lm.CapTh0, CapTh1: lm.CapTh1,
		ArcCount: lm.ArcCount, ArcTh0: lm.ArcTh0, ArcTh1: lm.ArcTh1,
		Whole: lm.Whole, Chamfered: lm.Chamfered, D: cbp.LoopOffset(lm.LoopIndex), PointsOnly: pointsOnly,
	}, budget, stationbound.ChordStationBoundFunc(ctx))
	if err != nil {
		return err
	}
	lm.SidePts, lm.SideBound, lm.SideStart = slices.Clone(samples.SidePts), samples.SideBound, samples.SideStart
	lm.CapPts, lm.CapBound = slices.Clone(samples.CapPts), samples.CapBound
	lm.CapWallStart, lm.CapArcStart = samples.CapWallStart, samples.CapArcStart
	return nil
}

func SampleJoins(joins []offset2d.Join) []tessellation.CapBlendJoin {
	if joins == nil {
		return nil
	}
	out := make([]tessellation.CapBlendJoin, len(joins))
	for i, j := range joins {
		out[i] = tessellation.CapBlendJoin{
			Arc: j.Arc, G1: j.G1, Standing: j.Standing, VU: j.VertU, VV: j.VertV, M: j.M, PA: j.PA, PB: j.PB,
		}
	}
	return out
}

func ProofSetback(s Setback) tessellation.CapBlendSetback {
	return tessellation.CapBlendSetback{
		AxialUpper: s.AxialUpper(), Dc: s.Dc, DcDelta: s.DcDelta,
		Ds: s.Ds, DsDelta: s.DsDelta,
	}
}
