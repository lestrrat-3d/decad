package tessellation

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/capcontour"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/r3"
)

// CapBlendLoopProof is the numeric part of one resolved cap-blend loop.
// Its slices share the caller's walk and sample order without copying them.
type CapBlendLoopProof struct {
	Walks                     []survey2d.SideWalk
	Count                     []int
	SideSag, CapSag           []float64
	CapRadius, CapTh0, CapTh1 []float64
	// CapChords, when set, is each walk's number of equal chords over its cap
	// window, none shorter than a chord of its cap ring, in place of Count.
	CapChords                 []int
	ArcCount                  []int
	ArcSag, ArcTh0, ArcTh1    []float64
	ZLo, ZHi                  proofbound.BoundedScalar
	Chamfered, OnStart, OnEnd bool
}

// CapBlendChordVolume bounds the slice-wise circular-segment volume between
// the denoted body and the ideal chord polyhedron. bandHeight holds a proven
// upper bound on the start and the end cap's own side setback ds, the axial
// extent of every band on that cap.
func CapBlendChordVolume(bandHeight [2]float64, loops []CapBlendLoopProof) float64 {
	total := 0.0
	for li := range loops {
		lm := &loops[li]
		trim := proofbound.BoundedSub(lm.ZHi, lm.ZLo)
		hTrimUpper := proofbound.AbsSumUpper(math.Abs(trim.Value), trim.Bound)
		sideSegs, bandSegs := 0.0, 0.0
		for i, w := range lm.Walks {
			if !w.IsCircular() {
				continue
			}
			sideSegs = proofbound.AbsSumUpper(sideSegs, WalkSegmentArea(w.SegmentWalk, lm.Count[i]))
			if !lm.Chamfered {
				continue
			}
			bandSegs = proofbound.AbsSumUpper(bandSegs, WalkSegmentArea(survey2d.SegmentWalk{
				Kind: survey2d.WalkCircular, Radius: math.Max(w.Radius, lm.CapRadius[i]),
				Th0: w.Th0, Th1: w.Th1, Closed: w.Closed,
			}, lm.Count[i]))
		}
		total = proofbound.AbsSumUpper(total, proofbound.ProductUpper(hTrimUpper, sideSegs))
		for c, chamfered := range []bool{lm.OnStart, lm.OnEnd} {
			if chamfered {
				total = proofbound.AbsSumUpper(total, proofbound.ProductUpper(bandHeight[c], bandSegs))
			}
		}
	}
	return total
}

// CapBlendRingSagitta is the largest side or contour sagitta on one loop.
func CapBlendRingSagitta(lm CapBlendLoopProof, contour bool) float64 {
	worst := 0.0
	for i := range lm.Walks {
		s := lm.SideSag[i]
		if contour {
			s = lm.CapSag[i]
		}
		worst = math.Max(worst, s)
	}
	if !contour {
		return worst
	}
	for i := range lm.ArcSag {
		worst = math.Max(worst, lm.ArcSag[i])
	}
	return worst
}

// CapBlendRingSegmentArea sums the circular segments omitted by one cap ring.
func CapBlendRingSegmentArea(lm CapBlendLoopProof, contour bool, d float64) float64 {
	total := 0.0
	for i, w := range lm.Walks {
		if !w.IsCircular() {
			continue
		}
		if !contour {
			total = proofbound.AbsSumUpper(total, WalkSegmentArea(w.SegmentWalk, lm.Count[i]))
			continue
		}
		// (x - sin x)/x rises with x, so uneven chords omit no more area
		// than equal ones as long as the longest of them.
		count := lm.Count[i]
		if lm.CapChords != nil {
			count = lm.CapChords[i]
		}
		total = proofbound.AbsSumUpper(total, WalkSegmentArea(survey2d.SegmentWalk{
			Kind: survey2d.WalkCircular, Radius: lm.CapRadius[i],
			Th0: lm.CapTh0[i], Th1: lm.CapTh1[i], Closed: w.Closed,
		}, count))
	}
	if !contour {
		return total
	}
	for i, count := range lm.ArcCount {
		if count == 0 {
			continue
		}
		total = proofbound.AbsSumUpper(total, WalkSegmentArea(survey2d.SegmentWalk{
			Kind: survey2d.WalkCircular, Radius: d, Th0: lm.ArcTh0[i], Th1: lm.ArcTh1[i],
		}, count))
	}
	return total
}

// CapBlendMotionInput names the exact side-window station of each cap sample.
// D is the loop's in-plane setback and DDelta the rounding its unit
// conversion committed, zero for a setback stated in millimetres. Amounts,
// when non-nil, is each walk's own setback in place of D: a subset draft's
// kept wall reads zero (agent-docs/modify-design.md Part D §10.2), exactly, with no DDelta.
type CapBlendMotionInput struct {
	CapBlendLoopProof
	Loop         int
	Segments     []sectionrecord.CurveSegment
	CapPts       []sectionrecord.Point2
	CapWallStart []int
	// CapCount, when set, is each walk's number of cap samples in place of
	// Count. Such a sample is no numbered station, and its bound only covers
	// the distance to some station of the walk.
	CapCount     []int
	Whole        bool
	D, DDelta    float64
	Amounts      []float64
	BandDelta    [2]float64
	HasBandDelta [2]bool
	// Connectors admits a reflex corner's apex fan to the proof
	// (agent-docs/tessellation-reach-design.md §7, "Reflex connector"). The
	// fields below are read only then. Joins, CapArcStart, CapBound,
	// SideBound and SideStart are the loop's sample record
	// (SampleCapBlend), which names each connector station and the gap of
	// each held sample from its offset circle.
	Connectors bool
	// RestateShift is the loop's largest arc restatement shift
	// (capband.OffRadiusLoop), zero when nothing is restated.
	RestateShift float64
	Joins        []CapBlendJoin
	CapArcStart  []int
	CapBound     []proofbound.WalkEndBound
	SideBound    []proofbound.WalkEndBound
	SideStart    []int
}

// CapBlendCapMotion bounds each cap sample against the ideal chord
// polyhedron's matching point. A reflex connector's stations retain an
// infinite bound unless in.Connectors admits them (connectorMotion).
func CapBlendCapMotion(budget *proofbound.WorkBudget, in CapBlendMotionInput,
	stationBound func(sectionrecord.CurveSegment, int, int, *big.Rat, float64, float64) proofbound.WalkEndBound,
) ([]float64, error) {
	capMotion := make([]float64, len(in.CapPts))
	for j := range capMotion {
		capMotion[j] = math.Inf(1)
	}
	if !in.Chamfered {
		return capMotion, nil
	}
	n := len(in.Walks)
	if in.Amounts != nil && len(in.Amounts) != n {
		return nil, fmt.Errorf(`%w: %d setbacks for the %d walks of loop %d`, decaderr.ErrDegenerate, len(in.Amounts), n, in.Loop)
	}
	amount := func(i int) float64 {
		if in.Amounts != nil {
			return in.Amounts[i]
		}
		return in.D
	}
	offset := func(i int) *big.Rat { return capcontour.CapWallRadiusOffset(in.Walks[i], amount(i)) }
	// A circular wall's sample is bounded against the offset circle at its
	// setback. The denoted circle sits within DDelta of it radially, so a
	// setback whose unit conversion rounded charges that on top; a kept wall's
	// zero setback is exact.
	circular := func(i int, b proofbound.WalkEndBound) float64 {
		allow := proofbound.WalkEndBoundAllow(b)
		if in.DDelta > 0 && amount(i) != 0 {
			allow = proofbound.AbsSumUpper(allow, in.DDelta)
		}
		return allow
	}
	if in.Whole {
		w := in.Walks[0]
		seg := in.Segments[w.Segs[0]]
		off := offset(0)
		for k := range in.Count[0] {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			p := in.CapPts[k]
			capMotion[k] = circular(0, stationBound(seg, k, in.Count[0], off, p.U, p.V))
		}
		return capMotion, nil
	}
	// The contour displacement bounds each line-line miter at either cap.
	miter := 0.0
	for _, start := range []bool{true, false} {
		if (start && !in.OnStart) || (!start && !in.OnEnd) {
			continue
		}
		idx := 1
		if start {
			idx = 0
		}
		delta, ok := in.BandDelta[idx], in.HasBandDelta[idx]
		if !ok {
			return nil, fmt.Errorf(`%w: the payload states no contour displacement for the chamfer band on loop %d`, decaderr.ErrDegenerate, in.Loop)
		}
		miter = math.Max(miter, delta)
	}
	for i, w := range in.Walks {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		base := in.CapWallStart[i]
		if !w.IsCircular() {
			prev := in.Walks[(i+n-1)%n]
			if in.Joins != nil && in.Joins[i].Arc {
				// The sample is this wall's own foot at the reflex corner, not
				// the end of the previous wall's station across the connector.
				capMotion[base] = miter
				continue
			}
			if !prev.IsCircular() {
				capMotion[base] = miter
				continue
			}
			p := in.CapPts[base]
			prevIdx := (i + n - 1) % n
			prevSeg := in.Segments[prev.Segs[0]]
			cnt := in.Count[prevIdx]
			capMotion[base] = circular(prevIdx, stationBound(prevSeg, cnt, cnt, offset(prevIdx), p.U, p.V))
			continue
		}
		seg := in.Segments[w.Segs[0]]
		off := offset(i)
		count := in.Count[i]
		if in.CapCount != nil {
			count = in.CapCount[i]
		}
		for k := range count {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			p := in.CapPts[base+k]
			capMotion[base+k] = circular(i, stationBound(seg, min(k, in.Count[i]), in.Count[i], off, p.U, p.V))
		}
	}
	if in.Connectors {
		if err := connectorMotion(budget, in, miter, capMotion); err != nil {
			return nil, err
		}
	}
	return capMotion, nil
}

// CapBlendNextCapSample selects a connector's first cap station when present.
func CapBlendNextCapSample(arcStart, wallStart []int, i int) int {
	if arcStart != nil && arcStart[i] >= 0 {
		return arcStart[i]
	}
	return wallStart[i]
}

// CapBlendTwiceAreaSq is the exact squared length of (b-a)×(c-a).
func CapBlendTwiceAreaSq(a, b, c r3.Vec) *big.Rat {
	sub := func(p, q r3.Vec) [3]*big.Rat {
		return [3]*big.Rat{
			new(big.Rat).Sub(proofarith.FloatRat(p.X), proofarith.FloatRat(q.X)),
			new(big.Rat).Sub(proofarith.FloatRat(p.Y), proofarith.FloatRat(q.Y)),
			new(big.Rat).Sub(proofarith.FloatRat(p.Z), proofarith.FloatRat(q.Z)),
		}
	}
	u, v := sub(b, a), sub(c, a)
	cross := [3]*big.Rat{
		new(big.Rat).Sub(new(big.Rat).Mul(u[1], v[2]), new(big.Rat).Mul(u[2], v[1])),
		new(big.Rat).Sub(new(big.Rat).Mul(u[2], v[0]), new(big.Rat).Mul(u[0], v[2])),
		new(big.Rat).Sub(new(big.Rat).Mul(u[0], v[1]), new(big.Rat).Mul(u[1], v[0])),
	}
	out := new(big.Rat)
	for _, k := range cross {
		out.Add(out, new(big.Rat).Mul(k, k))
	}
	return out
}

// ComposeCapBlendBounds returns agent-docs/tessellation-design.md §2's sourceBound
// for every face the mesh names: the face's own accumulated trim, band and
// axial terms in extra plus the largest store displacement its own vertices
// carry. Every source face is present by construction — the walk is over
// source itself — and a face whose composed displacement is not finite
// refuses with ErrUnsupported rather than publishing an infinite bound.
func ComposeCapBlendBounds[F comparable](
	source []F, tris [][3]int, extra map[F]float64, store []float64, noun string,
) (map[F]float64, error) {
	faceStore := map[F]float64{}
	for i, f := range source {
		for _, v := range tris[i] {
			faceStore[f] = math.Max(faceStore[f], store[v])
		}
	}
	out := make(map[F]float64, len(faceStore))
	for f, s := range faceStore {
		bound := proofbound.UpRound(extra[f] + s)
		if proofbound.IsNonFinite(bound) {
			return nil, fmt.Errorf(`%w: a %s face's composed displacement is not finite, so this mesh can state no bound for it`, decaderr.ErrUnsupported, noun)
		}
		out[f] = bound
	}
	return out, nil
}

// RequireCapBlendFacetAreas refuses a mesh carrying a zero-area triangle
// (agent-docs/tessellation-design.md §12) with ErrUnsupported. A proven float
// filter skips exact arithmetic for ordinary triangles; uncertain triangles
// use the exact rational squared cross product, so a sliver is judged by its
// own coordinates rather than by a tolerance.
func RequireCapBlendFacetAreas(verts []r3.Vec, tris [][3]int, noun string) error {
	for i, tri := range tris {
		a, b, c := verts[tri[0]], verts[tri[1]], verts[tri[2]]
		if !proofarith.TriangleOpenFloat(a, b, c) && CapBlendTwiceAreaSq(a, b, c).Sign() <= 0 {
			return fmt.Errorf(`%w: facet %d of this %s mesh has zero area`, decaderr.ErrUnsupported, i, noun)
		}
	}
	return nil
}
