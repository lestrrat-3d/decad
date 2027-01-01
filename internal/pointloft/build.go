package pointloft

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/triangulation"
	"github.com/lestrrat-3d/r3"
)

// Build reuses the certified two-sided station generator with
// the same authenticated record on both sides. Only its station proof is
// reused: this evaluator builds one apex, one far ring, and one cap. The second
// result is the source-curve clearance and crossing audits, left unrun.
func Build(ctx context.Context, record facetedrecord.PointSectionRecord, frame r3.Frame,
	area float64, work0, work1 *freeform.FreeformWork, ref provenance.Producer) (facetedrecord.Payload, *topo.HeldCheck, error) {
	walkSet, err := momentinput.ResolveProfileWalks(record.Profile, work0)
	if err != nil {
		return facetedrecord.Payload{}, nil, err
	}
	walks := [][]survey2d.SegmentWalk{walkSet.Outer}
	offsets := []int{0}
	target, err := loftmesh.StationCapGate(record.Profile, record.Profile,
		[2]float64{area, area}, offsets, walks, walks)
	if err != nil {
		return facetedrecord.Payload{}, nil, err
	}
	target, err = fullCircleTarget(record.Profile, walks, target)
	if err != nil {
		return facetedrecord.Payload{}, nil, err
	}
	pairs, sectionDelta, matchedDelta, stationRound, err := loftmesh.PairRecords(
		record.Profile, record.Profile, offsets, walks, walks, target, work0, work1, ctx.Err)
	if err != nil {
		return facetedrecord.Payload{}, nil, err
	}
	if len(pairs) != 1 || len(pairs[0].W) < 3 {
		return facetedrecord.Payload{}, nil, fmt.Errorf("%w: a point loft needs one closed ring of at least three stations", decaderr.ErrDegenerate)
	}
	pair := pairs[0]
	if len(pair.W) > loftmesh.StationCapCeiling {
		return facetedrecord.Payload{}, nil, fmt.Errorf("%w: a point loft exceeds its station cap", decaderr.ErrUnsupported)
	}
	idx := make([]int, len(pair.W))
	for i := range idx {
		idx[i] = i
	}
	clearance := make([]float64, len(pair.MatchedDelta))
	for i, gap := range pair.MatchedDelta {
		clearance[i] = proofbound.AbsSumUpper(gap, stationRound)
	}
	capTriangles, err := triangulation.Triangulate(ctx, pair.W, [][]int{idx})
	if err != nil {
		return facetedrecord.Payload{}, nil, triangulation.WrapLoftError(err)
	}
	verts := make([]r3.Vec, len(pair.W)+1)
	verts[0] = record.Apex
	maxLocal := 0.0
	for j, pt := range pair.W {
		if err := ctx.Err(); err != nil {
			return facetedrecord.Payload{}, nil, err
		}
		maxLocal = max(maxLocal, math.Abs(pt.U), math.Abs(pt.V))
		verts[j+1] = frame.ToWorldUV(pt.U, pt.V)
		if !proofbound.FiniteVec(verts[j+1]) {
			return facetedrecord.Payload{}, nil, loftmesh.ErrPointUnrepresentable("far section vertex")
		}
	}
	tris := make([][3]int, 0, len(pair.W)+len(capTriangles))
	src := make([]int, 0, len(pair.W)+len(capTriangles))
	groups := make([]facetedrecord.Group, len(record.Profile.Outer.Segments)+1)
	for j, seg := range record.Profile.Outer.Segments {
		_, planar := seg.(sectionrecord.LineSeg)
		groups[j] = facetedrecord.Group{Origins: []provenance.Ref{{Producer: ref,
			Role: fmt.Sprintf("side(0,%d)", j)}}, Planar: planar}
	}
	capGroup := len(groups) - 1
	groups[capGroup] = facetedrecord.Group{Origins: []provenance.Ref{{Producer: ref, Role: provenance.RoleCapEnd}}, Planar: true}
	if center, proved := facetedrecord.PointFarCapCentroid(record.Profile, record.Plane); proved {
		groups[capGroup].Centroid, groups[capGroup].HasCentroid = center, true
	}
	for j := range pair.W {
		jn := (j + 1) % len(pair.W)
		tris = append(tris, [3]int{0, jn + 1, j + 1})
		src = append(src, pair.Segment[j])
	}
	for _, tri := range capTriangles {
		tris = append(tris, [3]int{tri[0] + 1, tri[1] + 1, tri[2] + 1})
		src = append(src, capGroup)
	}
	sign := tessellation.OrientationSign(verts, tris, record.Apex)
	if sign == 0 {
		return facetedrecord.Payload{}, nil, fmt.Errorf("%w: the point loft encloses no volume", decaderr.ErrDegenerate)
	}
	if sign < 0 {
		for i := range tris {
			tris[i][1], tris[i][2] = tris[i][2], tris[i][1]
		}
	}
	held := heldChecks(pair.W, idx, clearance, verts, tris)
	// Match the far chord to its source curve in the section plane, then
	// charge the frame lift separately. The apex is a recorded world point.
	sectionGap := proofbound.AbsSumUpper(sectionDelta, stationRound, matchedDelta)
	record.SourceStationRound = stationRound
	basisU := proofbound.DvLenUpper(proofbound.HeldDelta(record.Plane.U, r3.Vec{}))
	basisV := proofbound.DvLenUpper(proofbound.HeldDelta(record.Plane.V, r3.Vec{}))
	basisUpper := proofbound.AbsSumUpper(basisU, basisV)
	record.SourceArcUpper = make([]float64, len(pair.ArcUpperW))
	record.SourceMatched = make([]float64, len(pair.MatchedDelta))
	record.SourceStation = make([]sectionrecord.Point2, len(pair.W))
	for j := range pair.ArcUpperW {
		record.SourceStation[j] = sectionrecord.Point2{U: pair.W[j].U, V: pair.W[j].V}
		record.SourceArcUpper[j] = proofbound.ProductUpper(pair.ArcUpperW[j], basisUpper)
		record.SourceMatched[j] = proofbound.ProductUpper(
			proofbound.AbsSumUpper(pair.MatchedDelta[j], stationRound, sectionDelta), basisUpper)
	}
	record.SourceStationIssued = slices.Clone(record.SourceStation)
	record.SourceRoundIssued = record.SourceStationRound
	record.SourceBox = [4]float64{math.Inf(1), math.Inf(-1), math.Inf(1), math.Inf(-1)}
	for _, pt := range pair.W {
		record.SourceBox[0] = min(record.SourceBox[0], pt.U)
		record.SourceBox[1] = max(record.SourceBox[1], pt.U)
		record.SourceBox[2] = min(record.SourceBox[2], pt.V)
		record.SourceBox[3] = max(record.SourceBox[3], pt.V)
	}
	for _, i := range []int{0, 2} {
		record.SourceBox[i] = math.Nextafter(record.SourceBox[i]-sectionGap, math.Inf(-1))
		record.SourceBox[i+1] = math.Nextafter(record.SourceBox[i+1]+sectionGap, math.Inf(1))
	}
	record.SourceBoxIssued = record.SourceBox
	liftGap := loftmesh.FrameLiftRoundAllow(frame, maxLocal)
	meshBound := proofbound.AbsSumUpper(
		proofbound.ProductUpper(sectionGap, proofbound.AbsSumUpper(basisU, basisV)), liftGap)
	if proofbound.IsNonFinite(meshBound) {
		return facetedrecord.Payload{}, nil, fmt.Errorf("%w: the point loft has no finite boundary bound", decaderr.ErrUnsupported)
	}
	vertexBound := make([]float64, len(verts))
	for j := 1; j < len(vertexBound); j++ {
		vertexBound[j] = meshBound
	}
	perimeter := loftmesh.PerimeterUpper(record.Profile, walks)
	sectionArea := proofbound.SectionDisplacementArea(sectionGap, len(pair.W), perimeter)
	record.SourceAreaDelta = sectionArea
	jacobian := proofbound.CrossProductUpper(record.Plane.U, record.Plane.V)
	// The volume and the far cap are charged the region between the section and
	// its chords, which is tighter than the tube of the whole displacement.
	spline := make([]bool, len(walks[0]))
	for i, walk := range walks[0] {
		spline[i] = walk.Kind == survey2d.WalkFreeform
	}
	regionArea := sectionArea
	near, chorded := chordRegionArea(record.Profile.Outer.Segments, spline, pair.Segment, pair.ArcUpperW,
		pair.MatchedDelta, stationRound, perimeter)
	if chorded {
		regionArea = min(regionArea, near.area)
	}
	capArea := proofbound.ProductUpper(regionArea, jacobian)
	lift := newConeLift(record.Plane, record.Apex)
	height := min(lift.heightUpper, proofbound.DvLenUpper(proofbound.HeldDelta(record.Apex, record.Plane.Origin)))
	conedGap := proofbound.ProductUpper(proofbound.ProductUpper(capArea, height),
		math.Nextafter(1.0/3.0, math.Inf(1)))
	areaUpper, err := proofbound.PerturbedAreaUpperContext(ctx, verts, tris, liftGap)
	if err != nil {
		return facetedrecord.Payload{}, nil, err
	}
	liftSwept := proofbound.SweptVolumeAllow(liftGap, areaUpper)
	volumeGap := proofbound.AbsSumUpper(conedGap, liftSwept)
	gaps := facetedrecord.PointGaps{Wall: make([]float64, len(pair.W)), Lean: make([]float64, len(pair.W)), Region: capArea, Cone: conedGap,
		Lift: liftGap, Swept: liftSwept, Height: height}
	// A wall's corners are stations on the source curve, off it by rounding only. meshBound is the chords' gap too.
	endBound := proofbound.AbsSumUpper(proofbound.ProductUpper(stationRound, basisUpper), liftGap)
	wallGap := 0.0
	for j := range pair.W {
		if j%256 == 0 {
			if err := ctx.Err(); err != nil {
				return facetedrecord.Payload{}, nil, err
			}
		}
		jn := (j + 1) % len(pair.W)
		d0 := proofbound.DvLenUpper(proofbound.HeldDelta(verts[j+1], record.Apex))
		d1 := proofbound.DvLenUpper(proofbound.HeldDelta(verts[jn+1], record.Apex))
		reach := proofbound.AbsSumUpper(max(d0, d1), meshBound)
		// ArcUpperW is a length in the section, which the plane's map may stretch.
		arcUpper := proofbound.ProductUpper(pair.ArcUpperW[j], lift.stretch)
		trueUpper := proofbound.ProductUpper(proofbound.ProductUpper(reach, arcUpper), 0.5)
		// Where one segment meets the next, the two may denote distinct ends, and the true wall holds the
		// cone over the connector between them too. Both ends are within endBound of the station, so the
		// connector is at most 2·endBound long and lies that near the station.
		if j == 0 || pair.Segment[j] != pair.Segment[j-1] {
			gaps.Wall[j] = proofbound.ProductUpper(proofbound.AbsSumUpper(d0, endBound), endBound)
		}
		heldUpper := proofbound.PerturbedTriangleAreaUpper(verts[0], verts[jn+1], verts[j+1], 0)
		// The two areas together bound their difference for any piece. wallAreaGap is tighter where it applies.
		gap := proofbound.AbsSumUpper(trueUpper, heldUpper)
		sag := proofbound.AbsSumUpper(pair.MatchedDelta[j], stationRound, sectionDelta)
		gaps.Lean[j] = math.Inf(1)
		if near, lean, ok := lift.wallAreaGap(record.Profile.Outer.Segments[pair.Segment[j]], verts[0], verts[jn+1],
			verts[j+1], endBound, stationChordLower(pair.W[j], pair.W[jn], stationRound), pair.ArcUpperW[j], sag,
			spline[pair.Segment[j]]); ok {
			gap, gaps.Lean[j] = min(gap, near), lean
		}
		gaps.Wall[j] = proofbound.AbsSumUpper(gaps.Wall[j], gap)
		wallGap = proofbound.AbsSumUpper(wallGap, gaps.Wall[j])
	}
	if chorded {
		gaps.Sliver, gaps.Tube, gaps.Round = near.sliver, near.tube, stationRound
		gaps.Sag, gaps.Turn = cellTurns(record.Profile.Outer.Segments, pair.Segment, pair.ArcUpperW, pair.MatchedDelta, gaps.Round, spline)
	}
	record.Gaps = gaps
	// The far cap's triangles cover the station polygon but for the lift's rounding of their corners, and capArea
	// parts that polygon from the true section.
	for _, tri := range tris[len(pair.W):] {
		capArea = proofbound.AbsSumUpper(capArea,
			proofbound.PerturbedTriangleAreaAllow(verts[tri[0]], verts[tri[1]], verts[tri[2]], liftGap))
	}
	areaGap := proofbound.AbsSumUpper(wallGap, capArea)
	if proofbound.IsNonFinite(volumeGap) || proofbound.IsNonFinite(areaGap) {
		return facetedrecord.Payload{}, nil, fmt.Errorf("%w: the point loft has no finite volume or area proof", decaderr.ErrUnsupported)
	}
	maxFar := 0.0
	for _, v := range verts[1:] {
		maxFar = max(maxFar, proofbound.DvLenUpper(proofbound.HeldDelta(v, record.Apex)))
	}
	diameter := proofbound.AbsSumUpper(maxFar, proofbound.ProductUpper(perimeter,
		max(basisU, basisV)), meshBound)
	pp := facetedrecord.Payload{
		Verts: verts, Tris: tris, Src: src, Groups: groups, VertexBound: vertexBound,
		MeshBound: meshBound, VolSymDiff: volumeGap, AreaSlack: areaGap,
		DPair: diameter, Xform: r3.Identity(),
		PointSection: &record, PointPlaneSourceEligible: true,
		// Each wall is compared whole, and the far cap with the whole true section.
		BordersInSlack: true,
	}
	return pp, held, nil
}

// cellTurns is PointGaps.Sag and PointGaps.Turn. The curve is within a cell's
// matched departure of the chord over its own ends, which are within round of
// the held ones, and wallAreaGap owns the bound on its velocity. A cell with no
// such bound turns by +Inf.
func cellTurns(segments []sectionrecord.CurveSegment, cellSegment []int, arc, matched []float64, round float64, spline []bool) ([]float64, []float64) {
	sag, turn := make([]float64, len(arc)), make([]float64, len(arc))
	for j, i := range cellSegment {
		sag[j] = proofbound.AbsSumUpper(matched[j], round)
		off := 2 * sag[j]
		if _, line := segments[i].(sectionrecord.LineSeg); !line && !spline[i] {
			off = math.Inf(1)
			if radius, ok := circularRadius(segments[i]); ok {
				off = proofbound.ProductUpper(arc[j], intervaljet.Up(arc[j]/radius))
			}
		}
		turn[j] = proofbound.AbsSumUpper(off, 2*round)
	}
	return sag, turn
}

// fullCircleTarget lowers the chord target of a section that is one whole
// circle, so that it settles on the next multiple of 8 stations. The exact
// turn of a station then repeats between octants, and the station proof reuses
// it. Every other section keeps its target.
func fullCircleTarget(profile momentinput.Profile, walks [][]survey2d.SegmentWalk, target float64) (float64, error) {
	if len(profile.Outer.Segments) != 1 {
		return target, nil
	}
	seg, ok := profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok {
		return target, nil
	}
	walk := walks[0][0]
	m, _, _, err := loftmesh.SettleRecordStationCount(walk, walk, seg, seg, target)
	if err != nil {
		return 0, err
	}
	even := (m + 7) / 8 * 8
	if even == m || even-1 > loftmesh.StationExtraBudget(1) {
		return target, nil
	}
	side := loftmesh.RecordCircularSide(walk, seg)
	// Halfway between the sagittae of even−1 and even stations: the first is
	// too coarse for it and the second fine enough.
	coarse := loftmesh.LoftCertifiedSagittaUpper(side.Radius, side.Sweep, side.Enclosed, even-1)
	fine := loftmesh.LoftCertifiedSagittaUpper(side.Radius, side.Sweep, side.Enclosed, even)
	return min(target, fine+(coarse-fine)/2), nil
}

// CapLayout is a point loft's wall and cap structure as
// Build assembles it: sides apex fan triangles (0, b, c), then the
// far cap's triangles over the ring vertices 1..sides.
func CapLayout(tris [][3]int, sides int) (loftmesh.LoftCapLayout, bool) {
	if sides > len(tris) {
		return loftmesh.LoftCapLayout{}, false
	}
	ring, ok := loftmesh.FanRing(tris[:sides])
	if !ok {
		return loftmesh.LoftCapLayout{}, false
	}
	loop := make([]int, len(ring))
	for i, r := range ring {
		loop[i] = r + 1
	}
	layout := loftmesh.LoftCapLayout{Walls: sides, Loops0: [][]int{loop}, Loops1: [][]int{{0}}}
	for t := sides; t < len(tris); t++ {
		layout.Cap0 = append(layout.Cap0, t)
	}
	return layout, true
}

// heldChecks proves that the far chords cannot meet their source curves and
// that the shell does not cross itself. The build leaves both unrun
// (topo.HeldCheck).
func heldChecks(far []sectionrecord.Point2, idx []int, clearance []float64,
	verts []r3.Vec, tris [][3]int) *topo.HeldCheck {
	return topo.NewHeldCheck(func(ctx context.Context) error {
		if failure, failed, err := tessellation.SectionWalkClearance(ctx, far,
			[][]int{idx}, [][]float64{clearance}); err != nil {
			return err
		} else if failed {
			return fmt.Errorf("%w: point loft chords %d and %d can meet their source curves",
				decaderr.ErrUnsupported, failure.ChordA, failure.ChordB)
		}
		if layout, ok := CapLayout(tris, len(far)); ok {
			return loftmesh.LoftCrossingAuditWithCaps(ctx, verts, tris, layout)
		}
		return loftmesh.LoftCrossingAudit(proofbound.NewWorkBudget(ctx), verts, tris)
	})
}

// stationChordLower is at most the distance between the true points of two stations held within round of them. Every
// step rounds outward. It is zero where it proves no positive distance.
func stationChordLower(a, b sectionrecord.Point2, round float64) float64 {
	du := intervaljet.Point(a.U).Sub(intervaljet.Point(b.U))
	dv := intervaljet.Point(a.V).Sub(intervaljet.Point(b.V))
	norm, ok := du.Sq().Add(dv.Sq()).Sqrt()
	if !ok {
		return 0
	}
	return max(0, intervaljet.Down(norm.Lo-proofbound.ProductUpper(2, round)))
}
