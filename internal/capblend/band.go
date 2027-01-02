package capblend

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/capband"
	"github.com/lestrrat-3d/decad/internal/capcontour"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
)

// This file builds the Payload topology (agent-docs/modify-design.md Part R
// §8.3, Table BX row BX3): the trimmed prism side walls, the cap faces (a
// mix of unchanged loops and offset "cap contour" loops), and the chamfer
// band patches between them — a Plane for a line wall, a Cone for a circular
// wall, and a Cone whose apex is the original corner for a reflex corner's
// extra offset arc.

// WallFoot returns the offset segment's own (start, end) feet for wall i,
// exactly as offset2d.BuildLoop's per-wall trim does.
func WallFoot(joins []offset2d.Join, i, n int) (sectionrecord.Point2, sectionrecord.Point2) {
	j0 := joins[i]
	start := j0.M
	if j0.Arc {
		start = j0.PB
	}
	j1 := joins[(i+1)%n]
	end := j1.M
	if j1.Arc {
		end = j1.PA
	}
	return start, end
}

// OneLoopCornerLoop decomposes a single recorded loop into its coalesced
// corner walk (capband.LoopWalks), the same decomposition
// offset2d.ProfileCornerLoopsBudget applies to every loop of a section.
func OneLoopCornerLoop(budget *proofbound.WorkBudget, loop sectionrecord.LoopRecord, work *freeform.FreeformWork) (survey2d.CornerLoop, error) {
	walks, err := capband.LoopWalks(budget, loop, work)
	if err != nil {
		return survey2d.CornerLoop{}, err
	}
	return survey2d.CornerLoop{Walks: walks}, nil
}

// BandResult is what BuildBand contributes to the enclosing build: the
// new patch faces, the cap-level coedges bounding the loop's rewritten cap
// boundary (in walk order), the exact-rational patch geometry the moments
// pass integrates, and the band's own contour displacement (delta,
// capband.ContourDisplacement/WholeCircleDisplacement) — computed once
// here, since BuildBand already needs it for every cap-level vertex and
// edge bound, and returned so the cap face area and band volume readings
// (build.go) charge the SAME value rather than each re-deriving it
// through loopContourDelta.
type BandResult struct {
	Patches []*topo.Face
	CapCo   []topo.CoEdge
	Geom    []capband.Patch
	Delta   float64
	// closure is the band's capband.Closure: the area of the slivers between its
	// patches' integrated boundaries and the surface those patches meet, which
	// capband.BandVolume and capband.BandMoment charge beside the patch integrals.
	Closure capband.Closure
}

// BuildBand builds the chamfer band for one loop selected on one cap: the
// patch faces between the cap contour (offset dc into material, at capZ) and
// the side contour (the original loop, at capZ + matSign*ds), and the
// cap-level coedges that replace the loop's boundary in the cap face. The
// side-level boundary reuses the trimmed side wall's own near-cap coedges
// (sideCo, from prismrecord.BuildLoopSidesAs) — shared, never re-derived.
//
// suppliedCap is the cap level's boundary when the caller owns it
// (agent-docs/modify-design.md Part G §4.2 step 5): the cap contour's coedges in
// walk order, one per wall and one reflex-corner arc after the wall leading
// into that corner, all forward, whose vertices the band's slant edges then
// start from. Nil mints them here, as a prism's cap blend does. A supplied
// boundary whose shape or joined vertices are not the band's is an error.
func BuildBand(ctx context.Context, env topo.Env, body *topo.Body, cbp Payload, li int, loop sectionrecord.LoopRecord, capZ float64, matSign float64, sideCo []topo.CoEdge, suppliedCap []topo.CoEdge, work *freeform.FreeformWork) (BandResult, error) {
	return buildBandWithContourDelta(ctx, env, body, cbp, li, loop, capZ, matSign, sideCo, suppliedCap, work, nil, nil)
}

// contourDelta, when present, was proved for this loop and in-plane setback by the opposite cap.
func buildBandWithContourDelta(ctx context.Context, env topo.Env, body *topo.Body, cbp Payload, li int,
	loop sectionrecord.LoopRecord, capZ, matSign float64, sideCo, suppliedCap []topo.CoEdge,
	work *freeform.FreeformWork, contourDelta *float64, memo *capband.LocusMemo) (BandResult, error) {
	if err := ctx.Err(); err != nil {
		return BandResult{}, err
	}
	ref, alloc := env.Ref, env.Alloc
	budget := proofbound.NewWorkBudget(ctx)
	cl, err := OneLoopCornerLoop(budget, loop, work)
	if err != nil {
		return BandResult{}, err
	}
	walks := cl.Walks
	n := len(walks)
	// dc offsets the cap contour in the plane and ds carries the original loop
	// along the sweep to the side level (agent-docs/modify-design.md Part R §8.3.1).
	setback := cbp.SetbackAt(matSign)
	dc, dcDelta, ds := setback.Dc, setback.DcDelta, setback.Ds
	sideZ := capZ + matSign*ds
	// amounts is each walk's own in-plane offset: dc for every walk of a
	// chamfer, and zero for a wall a subset draft keeps (agent-docs/modify-design.md Part D
	// §10.2). A kept wall's offset is exactly zero, so its span carries no
	// width (amountDelta).
	amounts := cbp.WalkAmounts(li, walks, dc)
	amountDelta := func(a float64) float64 {
		if a == 0 {
			return 0
		}
		return dcDelta
	}
	pl := cbp.PrismLike(0, 0)

	capName := CapNameOf(matSign)

	liftCap := func(p sectionrecord.Point2) r3.Vec { return pl.Point(p.U, p.V, capZ) }
	liftSide := func(p sectionrecord.Point2) r3.Vec { return pl.Point(p.U, p.V, sideZ) }

	// capVertexAt places one cap-level vertex at p, bounded by base beside the
	// vertex's own exact frame lift and placement rounding
	// (prismrecord.Payload.LiftedVertex; topology.go's Vertex.Position contract) —
	// zero wherever that lift is exact, which is what keeps an ordinary
	// chamfer's cap-level vertices Exact. The lift term widens only the VERTEX
	// bound, never capLevelDelta itself, which the band's slant and cap edges
	// still read unwidened for their own, separate bound: the frame lift is a
	// per-coordinate rounding, not a chord or locus term, so it has no business
	// in an edge's length bound.
	capVertexAt := func(p sectionrecord.Point2, base float64) *topo.Vertex {
		held, lift := pl.LiftedVertex(p.U, p.V, capZ)
		return topobuild.NewVertex(alloc, topo.Vertex{Position: held, Bound: units.Millimeters(proofbound.AbsSumUpper(base, lift))})
	}

	// levelDelta is the side level's conversion and float-sum rounding: sideZ
	// is a float sum, so the band's side directrix sits that far from the level
	// it denotes, and every edge with an endpoint there carries it beside the
	// contour's own displacement. It is the same term capband.BandVolume charges for
	// the identical level, and it rides onto every patch's own capband.Patch,
	// where patchAreaOf charges it against the patch's area
	// (build.go).
	levelDelta := capband.BandLevelDelta(capZ, matSign, setback.Ds, setback.DsDelta)
	// capDelta is the inherited displacement of the cap level itself. The cap
	// contour moves only in the cap plane, so its delta does not cover this
	// independent axial term.
	capDelta := cbp.CapBandLevel(capZ, matSign).Bound

	// axialRef is the axial half of every wall patch's orientation reference:
	// toward the cap the band leans to, where the contour moves INTO the
	// material (dc > 0), and away from it where the contour moves out of it.
	// Only a draft view's negative taper takes the second sign; with the in-plane
	// half the wall's own outward normal, the reference then meets the true
	// normal n̂·cos α + e·sin α at a positive dot product for every taper below
	// a right angle (agent-docs/modify-design.md Part D §2).
	axialRef := -matSign
	if dc < 0 {
		axialRef = matSign
	}
	// wallOrigins names wall i's patch: a chamfer's chamferCap(cap, loop, p)
	// with p the patch's index in this band, or a draft view's side(loop, j)
	// over the recorded segments the walk coalesced, exactly the roles a
	// prism's own wall carries (agent-docs/modify-design.md Part D Table BD).
	wallOrigins := func(segs []int, p int) ([]provenance.Ref, error) {
		if cbp.Draft {
			return prismrecord.SideOrigins(ctx, ref, li, segs)
		}
		return []provenance.Ref{{Producer: ref, Role: fmt.Sprintf("chamferCap(%s,%d,%d)", capName, li, p)}}, nil
	}

	// A single closed circle has no corner: one Cone patch, full turn.
	if n == 1 && walks[0].Closed {
		w := walks[0]
		a := amounts[0]
		capRadius, err := capband.WallRadius(w, a, offset2d.ShellTol)
		if err != nil {
			return BandResult{}, err
		}
		delta, err := capband.WallCircleDisplacement(w, a, amountDelta(a), offset2d.ShellTol)
		if err != nil {
			return BandResult{}, err
		}
		exactRadius, ok := capband.OffsetRadiusSpan(w, a, amountDelta(a))
		if !ok {
			return BandResult{}, capband.ErrContourUnbounded
		}
		seam0 := sideCo[0].Edge // the side wall's own whole-circle bottom/top edge
		capLevelDelta := proofbound.AbsSumUpper(delta, capDelta)
		// wholeCircleEdge's own delta parameter feeds ONLY its seam vertex's
		// bound — its returned Edge's own lengthBound comes from
		// capcontour.CapCircleLengthBound instead — and the seam vertex adds its own
		// exact lift rounding there.
		var capEdge *topo.Edge
		if suppliedCap != nil {
			split, err := suppliedCapWalls(suppliedCap, nil, 1)
			if err != nil {
				return BandResult{}, err
			}
			capEdge = split.Wall[0]
		} else {
			capEdge = wholeCircleEdge(alloc, pl, w.CU, w.CV, capRadius, capZ, w.Th1 > w.Th0, capLevelDelta, exactRadius)
		}
		origins, err := wallOrigins(w.Segs, 0)
		if err != nil {
			return BandResult{}, err
		}
		patch := buildConePatch(alloc, pl, body, origins, w.CU, w.CV, w.Radius, capRadius, sideZ, capZ, false, seam0, capEdge)
		sign := 1.0
		if w.Th1 < w.Th0 {
			sign = -1
		}
		samplePoint := pl.Point(w.CU+w.Radius, w.CV, sideZ)
		if err := FixPatchOrientation(patch, pl, samplePoint, sign, 0, axialRef); err != nil {
			return BandResult{}, err
		}
		// th0, th1 record the patch's ANGULAR EXTENT, not the wall's own
		// walked sense: the DX7 survey reads the window as an increasing
		// pair. The sense itself is not discarded — sweepCCW keeps it, and
		// patchRawFlux negates a clockwise-walked patch's flux with it.
		gth0, gth1 := w.Th0, w.Th1
		if gth1 < gth0 {
			gth0, gth1 = gth1, gth0
		}
		// chordUpper/slant are this whole-circle patch's own held chord (its
		// full circumference) and slant distance (the radial change ruled
		// against the axial one), the two factors proofbound.BandPatchAreaAllow needs.
		chordUpper := proofbound.AbsSumUpper(capEdge.Length, capEdge.LengthBound)
		slant := math.Hypot(math.Abs(capRadius-w.Radius), math.Abs(capZ-sideZ))
		// CapThAllow: the whole-turn patch's cap-level sweep is the WALL's own
		// recorded th0/th1 (there is no offset corner to trim it — wholeTurn is
		// exactly this structural fact), so its true value is 2π as a fact of
		// the construction rather than something an offset solve computed. The
		// only inexactness is the wall's own float representation of a full
		// turn, bracketed against 2π's own exact rational constants — the same
		// bracket capcontour.CapCircleLengthBound already takes for this circle's
		// circumference.
		dthHeld := gth1 - gth0
		capThAllow := proofbound.IntervalFloatError(proofbound.TwoPiInterval(), dthHeld)
		geom := capband.Patch{Circular: true, CU: w.CU, CV: w.CV, SideRadius: w.Radius, CapRadius: capRadius, Th0: gth0, Th1: gth1, CapTh0: gth0, CapTh1: gth1, SweepCCW: w.Th1 > w.Th0, WholeTurn: true, SideZ: sideZ, CapZ: capZ, ContourAllow: proofbound.BandPatchAreaAllow(delta, chordUpper, slant), LevelDelta: levelDelta, CapThAllow: capThAllow}
		// A whole turn reads its two windows structurally, as 2π, and its cap
		// face records the circle at capRadius itself, so only the side radius
		// owes an allowance: the circle record's own (zero for a CircleSeg).
		geom.Held = capband.HeldAllow{SideRadius: w.RadiusBound}
		// The two circles pair at their seams, the side wall's own walk start
		// and the cap circle's (cU + capRadius, cV), and keep that pairing all
		// the way round, so both corner skews are the seams' one angle.
		sideSeam := sectionrecord.Point2{U: w.StartU, V: w.StartV}
		capSeam := sectionrecord.Point2{U: w.CU + capRadius, V: w.CV}
		if err := capband.SetPatchSkews(&geom, sideSeam, sideSeam, capSeam, capSeam); err != nil {
			return BandResult{}, err
		}
		// A cornerless band has no corner to pair its two directrices at, so
		// the one ruling its azimuth spread is measured on is the pair of SEAM
		// vertices — the one place either circle names a parameter origin.
		setPatchReadings(patch, geom, builtPatch(seam0, capEdge, []*topo.Vertex{seam0.Start}, []*topo.Vertex{capEdge.Start}), delta, capDelta)
		capLoop := []topo.CoEdge{{Edge: capEdge, Forward: true}}
		return BandResult{Patches: []*topo.Face{patch}, CapCo: capLoop, Geom: []capband.Patch{geom}, Delta: delta}, nil
	}

	joins, err := cbp.OffsetJoins(budget, li, cl, dc)
	if err != nil {
		return BandResult{}, err
	}

	var supplied SuppliedCapEdges
	if suppliedCap != nil {
		supplied, err = suppliedCapWalls(suppliedCap, joins, n)
		if err != nil {
			return BandResult{}, err
		}
	}

	// delta is this band's CONTOUR DISPLACEMENT (payload.go's LoopContourDelta): the one
	// proven upper bound on how far a cap-level point the build emits sits from
	// the point the offset denotes. Every cap-level vertex and every cap-level
	// edge below is bounded through it, so no two readers of the same contour
	// are told a different story about it — and neither the zero bound a
	// recorded coordinate earns nor an infinite one that bounds nothing is
	// published for a coordinate this solve computed.
	var delta float64
	if cbp.perWall() {
		delta, err = capband.AmountsContourDisplacement(walks, capband.ContourJoins(joins), amounts, dcDelta, offset2d.ShellTol)
	} else if contourDelta != nil {
		delta = *contourDelta
	} else {
		delta, err = capband.ContourDisplacement(walks, capband.ContourJoins(joins), dc, dcDelta, offset2d.ShellTol)
	}
	if err != nil {
		return BandResult{}, err
	}
	capLevelDelta := proofbound.AbsSumUpper(delta, capDelta)

	// sideVertexAt(i) is the ORIGINAL corner point before wall i, at sideZ —
	// prismrecord.BuildLoopSidesAs's own shared vertex (sideCo[i].edge.Start() ==
	// sideCo[i-1].edge.End()), reused rather than re-created, so a reflex
	// corner's apex patch and its two neighboring wall patches close on the
	// SAME vertex.
	sideVertexAt := func(i int) *topo.Vertex { return sideCo[i].Edge.Start }

	// Pass 1: every corner's connector edge(s), independent of wall build
	// order (so a reflex corner at index 0 wraps around correctly). A miter
	// corner (joins[i].M) has ONE edge shared by the wall before and the
	// wall after it: slantOut[i] == slantIn[i]. A reflex corner has TWO —
	// slantIn[i] (from the offset foot pA, used by the PRECEDING wall's
	// trailing edge) and slantOut[i] (from pB, used by the FOLLOWING wall's
	// leading edge) — different cap-level points, but both ending at the
	// SAME side-level apex vertex, sideVertexAt(i).
	slantIn := make([]*topo.Edge, n)
	slantOut := make([]*topo.Edge, n)
	// slantInHeld/slantOutHeld are slantIn[i]/slantOut[i]'s own ARITHMETIC-ONLY
	// length bound (SlantEdge's second return) — the same value the edge's
	// own lengthBound carries everywhere except a miter ruling adjacent to a
	// circular wall, where lengthBound also carries the chord-versus-locus
	// excess (agent-docs/modify-design.md Part R §8.3) that proofbound.BandPatchAreaAllow's
	// slantUpper must NOT read (task-file rule: the area term stays on the
	// held chord alone).
	slantInHeld := make([]float64, n)
	slantOutHeld := make([]float64, n)
	arcByCorner := make([]*topo.Edge, n) // non-nil for a reflex corner's cap-level arc
	arcTh0 := make([]float64, n)
	arcTh1 := make([]float64, n)
	// arcWraps carries each reflex corner's own unwrap count (below) into
	// Pass 2's capThAllow computation, which needs the SAME branch this
	// pass's arcTh0[i]/arcTh1[i] already committed to — recomputing it from
	// those two alone would lose which multiple of 2π they were unwrapped by.
	arcWraps := make([]int, n)
	for i := range n {
		j := joins[i]
		apex := sideVertexAt(i)
		prev, cur := walks[(i+n-1)%n], walks[i]
		if !j.Arc {
			var capV *topo.Vertex
			if suppliedCap != nil {
				capV = supplied.Wall[i].Start
			} else {
				capV = capVertexAt(j.M, capLevelDelta)
			}
			e, held, err := slantEdge(memo, i, alloc, budget, j.M, capV, apex, j.VertU, j.VertV, capZ, sideZ, capLevelDelta, levelDelta, prev, cur, setback, j.G1 || j.Standing)
			if err != nil {
				return BandResult{}, err
			}
			if cbp.Draft || (!j.G1 && prev.IsLine() && cur.IsLine()) {
				// A mitred ruling between two straight walls, and every draft
				// ruling, is a prism's lateral edge tilted: its convexity is the
				// 2D turn of the two walks it joins, the rule
				// prismrecord.BuildLoopSidesAs applies to a vertical edge.
				e.Convex, e.Tangent = survey2d.TurnsLeft(prev.TanOutU, prev.TanOutV, cur.TanInU, cur.TanInV)
			}
			slantIn[i], slantOut[i] = e, e
			slantInHeld[i], slantOutHeld[i] = held, held
			continue
		}
		var pAV, pBV *topo.Vertex
		if suppliedCap != nil {
			pAV, pBV = supplied.Arc[i].Start, supplied.Arc[i].End
		} else {
			pAV = capVertexAt(j.PA, capLevelDelta)
			pBV = capVertexAt(j.PB, capLevelDelta)
		}
		var errA, errB error
		slantIn[i], slantInHeld[i], errA = SlantEdge(alloc, budget, j.PA, pAV, apex, j.VertU, j.VertV, capZ, sideZ, capLevelDelta, levelDelta, survey2d.SideWalk{}, survey2d.SideWalk{}, Setback{}, true)
		if errA != nil {
			return BandResult{}, errA
		}
		slantOut[i], slantOutHeld[i], errB = SlantEdge(alloc, budget, j.PB, pBV, apex, j.VertU, j.VertV, capZ, sideZ, capLevelDelta, levelDelta, survey2d.SideWalk{}, survey2d.SideWalk{}, Setback{}, true)
		if errB != nil {
			return BandResult{}, errB
		}
		th0 := math.Atan2(j.PA.V-j.VertV, j.PA.U-j.VertU)
		th1 := math.Atan2(j.PB.V-j.VertV, j.PB.U-j.VertU)
		// The inward offset's reflex connector walks CLOCKWISE from pA to pB
		// (offset2d.ArcSegment with ccw = s < 0, and this band offsets
		// with s = +1), so th1 is normalized BELOW th0 and the swept angle is
		// the corner's own reflex turn — strictly less than a half turn — never
		// its 2*pi complement. Taking the complement records the arc that runs
		// the wrong way around the corner: it lands on a cap-level curve the
		// offset never emitted, and every reader of the window (the edge's own
		// length, the band's flux integral, the patch's normal range) inherits
		// that error.
		wraps := 0
		for th1 > th0 {
			th1 -= 2 * math.Pi
			wraps++
		}
		arcWraps[i] = wraps
		arcTh0[i], arcTh1[i] = th0, th1
		arcLength := dc * (th0 - th1)
		if suppliedCap != nil {
			arcByCorner[i] = supplied.Arc[i]
			continue
		}
		arcByCorner[i] = topobuild.NewEdge(alloc, topo.Edge{
			Convex: false,
			Length: arcLength,
			LengthBound: capcontour.CapApexArcBound(
				capcontour.ApexJoin{VU: j.VertU, VV: j.VertV, PA: j.PA, PB: j.PB},
				dc, dcDelta, arcLength, wraps, delta),
			Curve: surfacegeom.Arc3{Center: liftCap(sectionrecord.Point2{U: j.VertU, V: j.VertV}), Axis: pl.Dir(0, 0, 1).Scale(-1), Radius: units.Millimeters(dc)},
			Start: pAV,
			End:   pBV,
		})
		// The connector denotes the arc of every setback in dc's span about
		// the recorded corner, which both neighbouring walks' held ends
		// enclose within their own bounds.
		if span, ok := capcontour.OffsetSpan(dc, dcDelta); ok {
			center, axis, _, _ := surfacegeom.CircleOf(arcByCorner[i].Curve)
			cornerDelta := math.Min(capband.CornerGap(j.VertU, j.VertV, prev.EndU, prev.EndV, prev.EndBound), capband.CornerGap(j.VertU, j.VertV, cur.StartU, cur.StartV, cur.StartBound))
			arcByCorner[i].CurveBound, arcByCorner[i].CurveBounded = pl.CircleCurveBound(j.VertU, j.VertV, capZ, capDelta, cornerDelta, dc, proofbound.IntervalFloatError(span, dc), center, axis)
		}
	}

	var patches []*topo.Face
	var geoms []capband.Patch
	capCo := make([]topo.CoEdge, 0, 2*n)

	// Pass 2: the apex patches (Cone-with-corner-apex, one per reflex
	// corner), independent of wall order.
	for i := range n {
		if !joins[i].Arc {
			continue
		}
		j := joins[i]
		arc := arcByCorner[i]
		// p is Table BX row BX3's "deterministic patch order in the result's
		// own Payload" — the patch's index in this band's own patch
		// slice, which is the order build.go pairs its geometry in.
		// It is NEVER the corner or wall index: those two index spaces collide
		// (corner i sits at walks[i].start), and two faces sharing one role
		// string collapse every last-wins reader — facesByRole, FaceCreatedBy,
		// and the survey's own role lookup alike — onto whichever face was
		// built second.
		role := fmt.Sprintf("chamferCap(%s,%d,%d)", capName, li, len(patches))
		surf := coneSurface(pl, j.VertU, j.VertV, 0, dc, sideZ, capZ)
		// Walk order: arc (pAV -> pBV, cap level), slantOut forward
		// (pBV -> apex), slantIn reversed (apex -> pAV) — a closed
		// triangle-like boundary each coedge's end matching the next's start.
		face := topobuild.NewFace(alloc, topo.Face{Surface: surf, Origins: []provenance.Ref{{Producer: ref, Role: role}}, Body: body, Loops: []*topo.Loop{topobuild.NewLoop(alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{
			{Edge: arc, Forward: true},
			{Edge: slantOut[i], Forward: true},
			{Edge: slantIn[i], Forward: false},
		},
		})},
		})
		// Orientation: a corner's own offset carrier is an EROSION, and at a
		// REFLEX corner the eroded boundary is the arc of radius dc about the
		// corner with the surviving material radially OUTSIDE it — the removed
		// wedge is the disk sector the arc cuts off, so this patch's cone has
		// the VOID inside it and the solid outside. Its outward normal
		// (-ds·cos, -ds·sin, -matSign·dc) therefore points radially INWARD,
		// toward the corner's own axis, and toward the chamfered cap
		// (-matSign), exactly as a regular wall patch's does axially; its dot
		// product with the reference below is dc + ds > 0 for every setback
		// pair (agent-docs/modify-design.md Part R §8.3.1). The radially-outward
		// reading is not merely the wrong sign: its dot product is dc - ds, so
		// at dc = ds (cos, sin, -matSign) is EXACTLY perpendicular to the true
		// normal and decides nothing at all. Verified empirically (never hand-trusted):
		// FixPatchOrientation checks the actual built surface's own NormalAt
		// against this reference and reverses only if they disagree.
		if err := FixPatchOrientation(face, pl, pl.Point(j.VertU+dc*math.Cos(arcTh0[i]), j.VertV+dc*math.Sin(arcTh0[i]), capZ), -math.Cos(arcTh0[i]), -math.Sin(arcTh0[i]), -matSign); err != nil {
			return BandResult{}, err
		}
		slantIn[i].Faces = append(slantIn[i].Faces, face)
		arc.Faces = append(arc.Faces, face)
		slantOut[i].Faces = append(slantOut[i].Faces, face)
		patches = append(patches, face)
		// th0, th1 record the patch's ANGULAR EXTENT, not the connector's own
		// clockwise walk — the same normalization every other patch's geometry
		// takes, since the DX7 survey reads an increasing window. The connector
		// arc is walked CLOCKWISE (arcTh1 below arcTh0 by construction), and
		// sweepCCW is what carries that fact to patchRawFlux.
		gth0, gth1 := arcTh0[i], arcTh1[i]
		foot0, foot1 := j.PA, j.PB
		if gth1 < gth0 {
			gth0, gth1 = gth1, gth0
			foot0, foot1 = foot1, foot0
		}
		// chordUpper/slant are this apex patch's own held chord (the arc
		// joining the two offset feet) and slant distance (either of its two
		// triangle-like edges from an offset foot down to the shared
		// side-level apex — the two are not necessarily equal, so the larger
		// is the sound upper bound).
		chordUpper := proofbound.AbsSumUpper(arc.Length, arc.LengthBound)
		slant := math.Max(
			proofbound.AbsSumUpper(slantOut[i].Length, slantOutHeld[i]),
			proofbound.AbsSumUpper(slantIn[i].Length, slantInHeld[i]),
		)
		// CapThAllow: this apex patch's own connector runs pA -> pB (the same
		// capcontour.CapApexArcBound bracket capcontour.CapApexArcBound already builds for the
		// connector's own arc LENGTH above), so capcontour.CapSweepAllow reads the
		// identical proofbound.Atan2Interval enclosure and reports it against the raw
		// sweep gth1-gth0 = arcTh0[i]-arcTh1[i] instead of against d*sweep.
		// start/end are passed as (pB, pA) so the bracket's own end-minus-start
		// convention reproduces atan2(pA)-atan2(pB), matching arcWraps[i]'s own
		// unwrap direction (Pass 1's "for th1 > th0 { th1 -= 2*math.Pi }").
		capThAllow := capcontour.CapSweepAllow(j.VertU, j.VertV, dc, j.PB, j.PA, arcTh0[i]-arcTh1[i], arcWraps[i], delta)
		g := capband.Patch{
			Circular: true, SweepCCW: false,
			CU: j.VertU, CV: j.VertV, SideRadius: 0, CapRadius: dc,
			Th0: gth0, Th1: gth1, CapTh0: gth0, CapTh1: gth1, SideZ: sideZ, CapZ: capZ,
			ContourAllow: proofbound.BandPatchAreaAllow(delta, chordUpper, slant),
			LevelDelta:   levelDelta,
			CapThAllow:   capThAllow,
		}
		held, err := capband.ApexHeldAllow(j.VertU, j.VertV, dc, foot0, foot1, gth0, gth1)
		if err != nil {
			return BandResult{}, err
		}
		g.Held = held
		// The apex patch's rulings all leave the ORIGINAL corner vertex, which
		// is the cone tag's own apex: a point side directrix.
		setPatchReadings(face, g, builtApexPatch(sideVertexAt(i), arc, []*topo.Vertex{arc.Start, arc.End}), delta, capDelta)
		geoms = append(geoms, g)
	}

	// Pass 3: the wall patches (Plane or Cone) AND the cap-level boundary
	// coedges, in walk order — a wall's own capEdge, then the reflex arc
	// (if any) at the corner it leads into, exactly the order offset2d.BuildLoop
	// emits the same offset loop's segments in.
	for i := range n {
		w := walks[i]
		start, end := WallFoot(joins, i, n)
		nextI := (i + 1) % n
		capA, capB := slantOut[i].Start, slantIn[nextI].Start
		side := sideCo[i].Edge
		leadSlant, trailSlant := slantOut[i], slantIn[nextI]

		// A circular wall's cap-level radius is resolved ONCE per wall and
		// shared by the wall's edge, its surface and its recorded geometry, so
		// no two of them can disagree about the offset and capband.BandRadius's
		// refusals are decided before any of the three is built. Its cap-level
		// SWEEP (capTh0, capTh1) is resolved alongside it: the offset corner
		// feet's own angles about the wall's exact centre, generally different
		// from the wall's own w.th0/w.th1 wherever the corner is a genuine
		// (non-tangent) miter (agent-docs/modify-design.md Part R §8.3) — the cap
		// directrix is TRIMMED there, the side directrix is not.
		capRadius := 0.0
		capTh0, capTh1, wraps := 0.0, 0.0, 0
		capThAllow := 0.0
		radialShift := 0.0
		if w.IsCircular() {
			r, err := capband.WallRadius(w, amounts[i], offset2d.ShellTol)
			if err != nil {
				return BandResult{}, err
			}
			radius, ok := capband.OffsetRadiusSpan(w, amounts[i], amountDelta(amounts[i]))
			if !ok {
				return BandResult{}, capband.ErrContourUnbounded
			}
			capRadius = r
			// radialShift is how far every radius the cap arc denotes sits
			// from the held capRadius: the offset radius R ∓ dc rounds even
			// for a setback stated in millimetres, and dc's own conversion
			// rounding widens it further. capcontour.CapWallArcBound charges it once per
			// radian the arc sweeps.
			radialShift = proofbound.IntervalFloatError(radius, capRadius)
			capTh0, capTh1, wraps = capband.WallSweep(w.CU, w.CV, start, end, w.Th1-w.Th0)
			// capThAllow is capcontour.CapSweepAllow's own enclosure of THIS sweep
			// (capTh1-capTh0), computed here where start/end/wraps are still
			// the ones capband.WallSweep just resolved: patchAreaOf's later swap of
			// g.CapTh0/g.CapTh1 (below) negates the raw difference but not its
			// absolute value, and this bound is symmetric in sign (it bounds
			// |held-true|), so computing it once, pre-swap, stays valid after.
			capThAllow = capcontour.CapSweepAllow(w.CU, w.CV, capRadius, start, end, capTh1-capTh0, wraps, delta)
		}

		var capEdge *topo.Edge
		switch {
		case suppliedCap != nil:
			capEdge = supplied.Wall[i]
			if capEdge.Start != capA || capEdge.End != capB {
				return BandResult{}, fmt.Errorf("a cap-loop band's supplied cap edge %d does not join the vertices its slant edges start from", i)
			}
		case !w.IsCircular():
			held := math.Hypot(end.U-start.U, end.V-start.V)
			// Both endpoints are contour points, so both carry the band's own
			// displacement; the square root's own committed error is measured
			// against the exact squared length.
			capEdge = topobuild.NewEdge(alloc, topo.Edge{
				Convex:      !cbp.Draft || li == 0,
				Length:      held,
				LengthBound: capcontour.CapEdgeLengthBound(held, end, start, delta),
				Curve:       surfacegeom.Line3{},
				Start:       capA,
				End:         capB,
			})
		default:
			sweepSigned := capTh1 - capTh0
			held := math.Abs(capRadius * sweepSigned)
			capEdge = arcEdge(alloc, pl, w.CU, w.CV, capRadius, capZ, capA, capB, capTh0, capTh1, held,
				capcontour.CapWallArcBound(w.CU, w.CV, start, end, capRadius, capRadius*sweepSigned, wraps, delta, radialShift))
			// The trimmed arc lies on the offset circle about the wall's
			// recorded centre, every radius of which sits within radialShift
			// of the held capRadius.
			center, axis, _, _ := surfacegeom.CircleOf(capEdge.Curve)
			capEdge.CurveBound, capEdge.CurveBounded = pl.CircleCurveBound(w.CU, w.CV, capZ, capDelta, 0, capRadius, radialShift, center, axis)
		}

		var surf surfacegeom.Surface
		if !w.IsCircular() {
			f, err := PlaneFromThree(liftSide(sectionrecord.Point2{U: w.StartU, V: w.StartV}), liftSide(sectionrecord.Point2{U: w.EndU, V: w.EndV}), capB.Position)
			if err != nil {
				return BandResult{}, err
			}
			surf = f
		} else {
			surf = coneSurface(pl, w.CU, w.CV, w.Radius, capRadius, sideZ, capZ)
		}

		// Walk order mirrors the ordinary prism side face's own convention
		// (extrude.go: bottom forward, right vertical forward, top reversed,
		// left vertical reversed): side forward (sideVertexAt(i) ->
		// sideVertexAt(nextI)), trailSlant reversed (its natural direction is
		// capB -> sideVertexAt(nextI), so reversed walks UP to capB),
		// capEdge reversed (capB -> capA), leadSlant forward (its natural
		// direction is capA -> sideVertexAt(i), walking back DOWN to close).
		// p is the patch's own index in this band's patch slice (Table BX row
		// BX3), so an apex patch minted in pass 2 and a wall patch minted here
		// never share a role — see the pass-2 comment.
		origins, err := wallOrigins(w.Segs, len(patches))
		if err != nil {
			return BandResult{}, err
		}
		face := topobuild.NewFace(alloc, topo.Face{Surface: surf, Origins: origins, Body: body, Loops: []*topo.Loop{topobuild.NewLoop(alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{
			{Edge: side, Forward: true},
			{Edge: trailSlant, Forward: false},
			{Edge: capEdge, Forward: false},
			{Edge: leadSlant, Forward: true},
		},
		})},
		})
		// Orientation: the reference is the ORIGINAL wall's own outward
		// convention (the same "tangent rotated a quarter turn" rule
		// extrude.go's prism side walls use — it already covers hole walls
		// through the wall's OWN walked sense, no separate case needed) plus
		// the toward-the-cap Z sense every patch in this band shares. Checked
		// empirically against the patch's own built NormalAt, never hand
		// trusted: FixPatchOrientation reverses only if they disagree.
		var refU, refV float64
		var samplePoint r3.Vec
		if !w.IsCircular() {
			refU, refV = w.TanInV, -w.TanInU
			samplePoint = liftSide(sectionrecord.Point2{U: w.StartU, V: w.StartV})
		} else {
			sign := 1.0
			if w.Th1 < w.Th0 {
				sign = -1
			}
			refU, refV = sign*math.Cos(w.Th0), sign*math.Sin(w.Th0)
			samplePoint = pl.Point(w.CU+w.Radius*math.Cos(w.Th0), w.CV+w.Radius*math.Sin(w.Th0), sideZ)
		}
		if err := FixPatchOrientation(face, pl, samplePoint, refU, refV, axialRef); err != nil {
			return BandResult{}, err
		}
		side.Faces = append(side.Faces, face)
		trailSlant.Faces = append(trailSlant.Faces, face)
		capEdge.Faces = append(capEdge.Faces, face)
		leadSlant.Faces = append(leadSlant.Faces, face)
		patches = append(patches, face)

		g := capband.Patch{SideZ: sideZ, CapZ: capZ, LevelDelta: levelDelta}
		if w.IsCircular() {
			g.Circular = true
			g.CU, g.CV = w.CU, w.CV
			g.SideRadius, g.CapRadius = w.Radius, capRadius
			// th0, th1 record the ANGULAR EXTENT, not the wall's own walked
			// sense — see the single-closed-circle branch's comment above;
			// the same normalization applies to a partial arc wall, and
			// sweepCCW keeps the sense the normalization drops.
			g.SweepCCW = w.Th1 > w.Th0
			g.Th0, g.Th1 = w.Th0, w.Th1
			g.CapTh0, g.CapTh1 = capTh0, capTh1
			g.CapThAllow = capThAllow
			side0, side1 := sectionrecord.Point2{U: w.StartU, V: w.StartV}, sectionrecord.Point2{U: w.EndU, V: w.EndV}
			cap0, cap1 := start, end
			held, err := capband.WallHeldAllow(w, capRadius, start, end, capTh0, capTh1)
			if err != nil {
				return BandResult{}, err
			}
			g.Held = held
			swapped := g.Th1 < g.Th0
			if swapped {
				// The SAME swap, applied to both pairs together: g.Th0 must
				// keep pairing with g.CapTh0 (both the wall's OWN start
				// corner) and g.Th1 with g.CapTh1 (both its end corner), or
				// patchRawFlux's ruled-angle term pairs the wrong corners.
				g.Th0, g.Th1 = g.Th1, g.Th0
				g.CapTh0, g.CapTh1 = g.CapTh1, g.CapTh0
				g.Held.Th0, g.Held.Th1 = g.Held.Th1, g.Held.Th0
				g.Held.CapTh0, g.Held.CapTh1 = g.Held.CapTh1, g.Held.CapTh0
				side0, side1 = side1, side0
				cap0, cap1 = cap1, cap0
			}
			g.CapA, g.CapB = cap0, cap1
			if err := capband.SetPatchSkews(&g, side0, side1, cap0, cap1); err != nil {
				return BandResult{}, err
			}
			cornerFlux, err := capband.PatchCornerFlux(budget, walks, joins, i, setback.AxialUpper(), setback.Dc, setback.DcDelta)
			if err != nil {
				return BandResult{}, err
			}
			g.CornerFlux = cornerFlux
			if err := capband.SetPatchLocusSpans(budget, &g, walks, joins, i, setback.Dc, setback.DcDelta, swapped, memo); err != nil {
				return BandResult{}, err
			}
		} else {
			g.SideA = sectionrecord.Point2{U: w.StartU, V: w.StartV}
			g.SideB = sectionrecord.Point2{U: w.EndU, V: w.EndV}
			g.CapA, g.CapB = start, end
		}
		// chordUpper/slant are this wall patch's own held chord (its cap-level
		// edge) and slant distance (either of its two bounding slant edges,
		// which can differ at a mitered corner — the larger is the sound
		// upper bound).
		chordUpper := proofbound.AbsSumUpper(capEdge.Length, capEdge.LengthBound)
		slant := math.Max(
			proofbound.AbsSumUpper(leadSlant.Length, slantOutHeld[i]),
			proofbound.AbsSumUpper(trailSlant.Length, slantInHeld[nextI]),
		)
		g.ContourAllow = proofbound.BandPatchAreaAllow(delta, chordUpper, slant)
		// The two rulings this wall patch is bounded by, paired end for end:
		// leadSlant joins the side wall's own start vertex to capA, trailSlant
		// its end vertex to capB. Both patch kinds read the pair: a Plane
		// patch's tag is fixed through three of its four built corners, so the
		// fourth's own departure from it is what patchNormalAllow measures
		// there.
		setPatchReadings(face, g, builtPatch(side, capEdge,
			[]*topo.Vertex{side.Start, side.End}, []*topo.Vertex{capA, capB}), delta, capDelta)
		geoms = append(geoms, g)
		capCo = append(capCo, topo.CoEdge{Edge: capEdge, Forward: true})
		if arc := arcByCorner[nextI]; arc != nil {
			// shell.go's reflex-corner arc walks pA -> pB in the
			// SAME sense as the boundary's own travel direction (inward,
			// s=+1: a clockwise arc whose tangent continues the walk).
			capCo = append(capCo, topo.CoEdge{Edge: arc, Forward: true})
		}
	}
	closure, err := closureOf(walks, joins, slantIn, slantOut, slantInHeld, slantOutHeld)
	if err != nil {
		return BandResult{}, err
	}
	return BandResult{Patches: patches, CapCo: capCo, Geom: geoms, Delta: delta, Closure: closure}, nil
}

// SuppliedCapEdges is a caller-supplied cap-level boundary split by role:
// wall[i] is wall i's cap edge, and arc[i] the reflex arc at corner i (the
// start of wall i), nil at a corner with none.
type SuppliedCapEdges struct {
	Wall, Arc []*topo.Edge
}

// suppliedCapWalls splits a supplied cap boundary, in walk order, into the
// band's n wall edges and the arcs of the reflex corners joins marks. A
// single closed circle passes joins nil. A boundary of another length, or a
// backward coedge, is not the band's.
func suppliedCapWalls(co []topo.CoEdge, joins []offset2d.Join, n int) (SuppliedCapEdges, error) {
	out := SuppliedCapEdges{Wall: make([]*topo.Edge, n), Arc: make([]*topo.Edge, n)}
	next := 0
	take := func() (*topo.Edge, error) {
		if next >= len(co) || !co[next].Forward {
			return nil, fmt.Errorf("a cap-loop band's supplied cap boundary of %d coedges is not the band's %d walls and their reflex arcs", len(co), n)
		}
		next++
		return co[next-1].Edge, nil
	}
	for i := range n {
		e, err := take()
		if err != nil {
			return SuppliedCapEdges{}, err
		}
		out.Wall[i] = e
		if joins == nil || !joins[(i+1)%n].Arc {
			continue
		}
		if out.Arc[(i+1)%n], err = take(); err != nil {
			return SuppliedCapEdges{}, err
		}
	}
	if next != len(co) {
		return SuppliedCapEdges{}, fmt.Errorf("a cap-loop band's supplied cap boundary of %d coedges is not the band's %d walls and their reflex arcs", len(co), n)
	}
	return out, nil
}

// setPatchReadings gives a constructed chamfer patch the two readings its OWN
// geometry already states: the area and bound patchAreaOf gives
// (build.go) — the same numbers the body's area sum is built from,
// so a caller reading `Face.Area()` and a caller reading `Body.Area()` are told
// the same thing about the same surface — and the bound its `Face.NormalAt`
// owes, which is how far the RULED surface the build assembles can depart from
// the surface this file tags it with (departure.go), plus how far
// that built surface turns from the one the records denote
// (capband.DenotedNormalAllow). The second term exists because the cap-level
// directrix is the offset the build solved, held only within delta of the
// denoted contour and within capDelta of the denoted cap level: a 0.1 mm
// chamfer on a square drawn 10⁶ mm out holds its tilted walls about 1e-10
// from the exact 45° normal, while the departure alone states about 2e-16.
// A circular patch's held radii widen delta by their own allowances, since
// they move its half angle the same way.
//
// built names that ruled surface through the numbers the body PUBLISHES for it:
// the two directrices' own circles and the rulings' own endpoints. It is passed
// rather than re-derived because the departure is a WORLD-space quantity — the
// placement rounds every one of those coordinates independently — and a
// plane-local description states none of it.
//
// Left unset, a patch Face reports a zero area with a zero bound, which
// `measurement.ExactnessOf` publishes as an EXACT zero: not merely a missing reading but a
// positively wrong one, asserted as a fact about a face that plainly has area.
// A zero surface-departure term is the same kind of wrong answer one reading
// over: it omits a direction difference the built surface has, and the DX7
// undercut survey reads it. Face.NormalAt separately composes its own
// arithmetic bound, and the survey reads the value stored here rather than a
// second computation of it, so no two readers can be told different stories.
// Every patch this file builds passes through here, and each does so with the
// geometry the moments pass then integrates, so those two can never disagree
// either.
func setPatchReadings(f *topo.Face, g capband.Patch, built capband.PatchBuilt, delta, capDelta float64) {
	f.Area, f.AreaBound = capband.AreaOf(g)
	dr := 0.0
	if g.Circular {
		delta = proofbound.AbsSumUpper(delta, g.Held.SideRadius, g.Held.CapRadius)
		dr = g.CapRadius - g.SideRadius
	}
	denoted := capband.DenotedNormalAllow(delta, capDelta, g.LevelDelta, g.CapZ-g.SideZ, dr)
	f.NormalBound = math.Min(ruledNormalAllowUnbounded, proofbound.AbsSumUpper(patchNormalAllow(f, g, built), denoted))
	// A flat patch denotes the plane through its straight side directrix and the parallel cap directrix, over the
	// window its own loop bounds: the side edge, the cap edge and the two rulings, whose true loci lie in that plane
	// within their edges' published lengths. Its normal stamp bounds the true plane against the tag only while it
	// is a sum of proven terms, not the cap.
	f.FlatPatch = !g.Circular && f.NormalBound < ruledNormalAllowUnbounded
}

// SlantEdge is one cap-level contour point's slant edge down to the
// side-level apex it closes on. The apex is a recorded (u, v) at the band's own
// side level, so the edge's whole displacement is the contour's at one end and
// the level's rounding at the other — and the held length is the float square
// root's, charged what it committed against the exact rational squared length
// rather than an ulp contract math.Hypot does not offer.
//
// A MITER corner's ruling (affine false) is tagged Line3 but is the true
// denoted locus only where BOTH prev and cur are straight walls: the exact
// offset family's corner foot is otherwise a conic, and the chord this Edge
// holds understates its length (agent-docs/modify-design.md Part R §8.3's boundary
// bullet). Where either wall is circular, dc's own offset range [0, dc]
// (capband.MiterLocusUpper widens it by dc's unit-conversion rounding dcDelta) is
// split into capband.MiterLocusSubdivisions sub-ranges, each enclosed through
// capcontour.MiterLocusSpeedUpper and turned into that sub-range's own locus-length
// upper bound via proofbound.ChordLocusLengthAllow (called with a zero chordUpper, which
// reduces it to the raw product); the sub-range bounds sum to the whole
// locus's own upper bound, and the excess over the held chord is charged
// once, at the end. Splitting matters most for capcontour.MiterLocusSpeedUpper's own
// circle-circle case, whose enclosure of the two carriers' own offset ranges
// is decorrelated (capcontour.CircleCircleLocusSpeedUpper's doc comment) and can
// inflate the published bound past the held chord itself on a sizeable
// setback over one wide range, where the narrower per-sub-range boxes stay
// tight enough not to; the line-circle case (capcontour.LineCircleLocusSpeedUpper) has
// no such looseness but still subdivides the same way, harmlessly. Where any
// sub-range's enclosure cannot be built, the edge refuses through
// lengthUnbounded rather than publish an understated bound. An AFFINE corner
// ruling (affine true) — a reflex corner's two feet, which ride one wall's own
// carrier, and a G1 join's foot v + s·dc·n̂ (modify §7) — is the denoted locus
// itself, so prev/cur/setback go unused and the term stays zero — the same zero a
// line-line miter gets.
//
// The second return is the edge's own ARITHMETIC-ONLY bound — heldBound,
// before any locus excess is folded in — which proofbound.BandPatchAreaAllow's
// slantUpper must keep reading (agent-docs/modify-design.md Part R §8.4): the area
// term bounds the built quad against the ruled surface it denotes, a question
// the locus excess (a boundary-only reading) does not answer, so widening
// slantUpper by it would loosen the area bound for a residual it never
// measured.
//
// budget is the same counter BuildBand already threads through this
// band's build; each sub-range's own enclosure charges one step, so a band
// with many mitered circular corners cannot spend unbounded work here any
// more than it can building the contour displacement itself.
func SlantEdge(alloc topo.Alloc, budget *proofbound.WorkBudget, capP sectionrecord.Point2, capV, apex *topo.Vertex, apexU, apexV, capZ, sideZ, delta, levelDelta float64, prev, cur survey2d.SideWalk, setback Setback, affine bool) (*topo.Edge, float64, error) {
	return slantEdge(nil, 0, alloc, budget, capP, capV, apex, apexU, apexV, capZ, sideZ, delta, levelDelta, prev, cur, setback, affine)
}

// slantEdge is SlantEdge reading the locus length through the loop's memo at
// its corner.
func slantEdge(memo *capband.LocusMemo, corner int, alloc topo.Alloc, budget *proofbound.WorkBudget, capP sectionrecord.Point2, capV, apex *topo.Vertex, apexU, apexV, capZ, sideZ, delta, levelDelta float64, prev, cur survey2d.SideWalk, setback Setback, affine bool) (*topo.Edge, float64, error) {
	dc, dcDelta := setback.Dc, setback.DcDelta
	held := math.Hypot(math.Hypot(capP.U-apexU, capP.V-apexV), capZ-sideZ)
	squared, squaredOK := proofarith.DySquaredDistance3(capP.U, capP.V, capZ, apexU, apexV, sideZ)
	heldBound := capcontour.StraightEdgeBound(held, squared, squaredOK, delta, levelDelta)
	e := topobuild.NewEdge(alloc, topo.Edge{
		Convex:      true,
		Length:      held,
		LengthBound: heldBound,
		Curve:       surfacegeom.Line3{},
		Start:       capV,
		End:         apex,
	})
	if affine || dc <= 0 || (!prev.IsCircular() && !cur.IsCircular()) {
		return e, heldBound, nil
	}
	chordUpper := proofbound.AbsSumUpper(held, heldBound)
	total, ok, err := memo.MiterLocusUpper(budget, corner, prev, cur, apexU, apexV, setback.AxialUpper(), dc, dcDelta)
	if err != nil {
		return nil, 0, err
	}
	if !ok {
		e.LengthBound = 0
		e.LengthUnbounded = true
		return e, heldBound, nil
	}
	if excess := total - chordUpper; excess > 0 {
		e.LengthBound = proofbound.AbsSumUpper(heldBound, proofbound.UpRound(excess))
	}
	return e, heldBound, nil
}

// wholeCircleEdge builds a full-circle Edge (Circle3) in the cap plane at z,
// the same seam-vertex convention extrude.go's singleClosed branch uses. delta
// is the contour displacement of the concentric offset circle and exactRadius
// encloses every radius it denotes, so the seam vertex publishes the displacement it
// actually has (its own coordinate is a float SUM of the centre and that
// radius, which rounds once more, and its own lift through pl's frame and
// placement rounds by what prismrecord.Payload.LiftedVertex measures) and the
// circumference is bounded against π's own rational bracket.
func wholeCircleEdge(alloc topo.Alloc, pl prismrecord.Payload, cu, cv, r, z float64, ccw bool, delta float64, exactRadius proofbound.RatInterval) *topo.Edge {
	seamU := cu + r
	seamPos, lift := pl.LiftedVertex(seamU, cv, z)
	seam := topobuild.NewVertex(alloc, topo.Vertex{
		Position: seamPos,
		Bound:    units.Millimeters(proofbound.AbsSumUpper(proofbound.AbsSumUpper(delta, lift), proofarith.AddRoundError(cu, r, seamU))),
	})
	axis := pl.Dir(0, 0, 1)
	if !ccw {
		axis = axis.Scale(-1)
	}
	held := 2 * math.Pi * r
	center := pl.Point(cu, cv, z)
	e := topobuild.NewEdge(alloc, topo.Edge{
		Convex:      ccw,
		Length:      held,
		LengthBound: capcontour.CapCircleLengthBound(exactRadius, held),
		Curve:       surfacegeom.Circle3{Center: center, Axis: axis, Radius: units.Millimeters(r)},
		Start:       seam,
		End:         seam,
	})
	// The held radius sits within its own gap from exactRadius's ends of
	// every radius the offset denotes, and the contour within delta of it.
	radiusBound := math.Inf(1)
	if heldRat, ok := proofbound.RatOf(r); ok {
		gap := max(proofbound.RatFloatUp(new(big.Rat).Abs(new(big.Rat).Sub(heldRat, exactRadius.Lo))),
			proofbound.RatFloatUp(new(big.Rat).Abs(new(big.Rat).Sub(exactRadius.Hi, heldRat))))
		radiusBound = proofbound.AbsSumUpper(gap, delta)
	}
	e.CurveBound, e.CurveBounded = pl.CircleCurveBound(cu, cv, z, pl.AxialDelta(), 0, r, radiusBound, center, axis)
	return e
}

// arcEdge builds an Arc3 Edge in the cap plane at z between the given
// vertices, walking the sense (th0, th1) the caller's own directrix does —
// the wall's own (th0, th1) for a whole-circle band, the cap-level
// (capTh0, capTh1) capband.WallSweep resolved for a regular wall's own trimmed
// arc. length is the held sweep r*|th1-th0| and lengthBound is
// capcontour.CapWallArcBound's (or capcontour.CapCircleLengthBound's) proven bound on it — the
// caller forms the two together so the bound is never computed against a
// value spelled a second time.
func arcEdge(alloc topo.Alloc, pl prismrecord.Payload, cu, cv, r, z float64, start, end *topo.Vertex, th0, th1, length, lengthBound float64) *topo.Edge {
	axis := pl.Dir(0, 0, 1)
	if th1 < th0 {
		axis = axis.Scale(-1)
	}
	return topobuild.NewEdge(alloc, topo.Edge{
		Convex:      th1 > th0,
		Length:      length,
		LengthBound: lengthBound,
		Curve:       surfacegeom.Arc3{Center: pl.Point(cu, cv, z), Axis: axis, Radius: units.Millimeters(r)},
		Start:       start,
		End:         end,
	})
}

// PlaneFromThree builds a Plane surface through three world points, its
// normal fixed by the winding p0->p1->p2 (right-hand rule); the caller flips
// the face's reversed bit if that does not turn out to be the outward sense.
func PlaneFromThree(p0, p1, p2 r3.Vec) (surfacegeom.Plane, error) {
	u := p1.Sub(p0)
	v := p2.Sub(p0)
	f, err := r3.NewFrame(p0, u, v)
	if err != nil {
		return surfacegeom.Plane{}, fmt.Errorf(`%w: a chamfer patch's three corners are degenerate: %s`, decaderr.ErrDegenerate, err)
	}
	return surfacegeom.Plane{Frame: f}, nil
}

// ConeSurface is coneSurface for a draft wall built outside this package.
func ConeSurface(pl prismrecord.Payload, cu, cv, r0, r1, z0, z1 float64) surfacegeom.Surface {
	return coneSurface(pl, cu, cv, r0, r1, z0, z1)
}

// coneSurface builds the surface a circular chamfer patch's wall occupies from
// the two (z, r) pairs it is ruled between. The KIND is decided by what the two
// stored radii ARE, never by how close they are: two DIFFERENT radii name a
// cone, and a cone is what this returns, however small the difference —
// substituting a cylinder there discards the taper the surface exists to carry,
// and the DX7 undercut survey reads that taper directly off this surface's own
// NormalAt. A tolerance here would silently answer a whole scale of legitimate
// chamfers (a large radius with a small setback) with a shape of different
// geometry, which is a wrong answer rather than a coarse one.
//
// Cylinder is therefore reserved for radii that are EXACTLY equal — the one
// configuration in which the surface really is a cylinder. The cap-band callers
// never reach it: capband.BandRadius refuses an offset whose radial change rounded
// away before a patch is built from it, and an apex patch runs from radius 0 to
// the cap setback dc, which S13 already proved non-zero.
//
// For a cone, Origin is the apex where the ruling reaches radius 0 (which may
// lie outside [sideZ, capZ] for a regular frustum), Axis is the growth
// direction, and Radius/HalfAngle are read off the same two (z, r) pairs.
func coneSurface(pl prismrecord.Payload, cu, cv, r0, r1, z0, z1 float64) surfacegeom.Surface {
	dz, dr := z1-z0, r1-r0
	if dr == 0 {
		return surfacegeom.Cylinder{Origin: pl.Point(cu, cv, z0), Axis: pl.Dir(0, 0, 1), Radius: units.Millimeters(r0)}
	}
	apexZ := z0 - r0*dz/dr
	growth := 1.0
	if dz*dr < 0 {
		growth = -1
	}
	return surfacegeom.Cone{
		Origin:    pl.Point(cu, cv, apexZ),
		Axis:      pl.Dir(0, 0, growth),
		Radius:    units.Millimeters(0),
		HalfAngle: units.Radians(math.Atan2(math.Abs(dr), math.Abs(dz))),
	}
}

// PatchWindowSkew is one patch's own widest corner skew: a proven upper
// bound on the angle about the centre between the side directrix's end and
// the cap directrix's end at either corner (agent-docs/modify-design.md Part R §8.3),
// the larger of the two skews capband.SetPatchSkews stamps from
// capband.CornerSkewUpper. It is never read off a difference of two float
// Atan2 angles, which can fall below the exact angle. It is zero for a reflex
// corner's apex patch, for a join whose two ends lie on one ray from the
// centre, and for a Plane patch, which reaches the denoted offset family
// exactly and is not ruled between two arcs at all.
//
// It is a question about the patch's own plane-local GEOMETRY — whether the
// build ruled a developable cone sector or a doubly-curved surface between two
// differently-swept arcs — and that is what DX8 asks of it (capBlendMinRadius),
// its one reader. The DX7 normal reading asks a different question: how far the
// BUILT surface points away from the tag, which the placement's own rounding
// moves whether or not the windows coincide. That one is measured in world
// space from the published numbers (departure.go), never from these
// two windows. The mesh reads it too, for the distance from the ruled patch to
// the cone it is tagged as (agent-docs/tessellation-reach-design.md §7's skewGap).
func PatchWindowSkew(g capband.Patch) float64 {
	if !g.Circular {
		return 0
	}
	return math.Max(g.SkewStart, g.SkewEnd)
}

// buildConePatch builds a full-turn Cone band patch (a whole circular loop's
// own chamfer, or a draft's wall over a whole circle) between two full-circle
// edges, carrying origins as its roles. reversed follows the
// original wall's own sense (a hole/clockwise wall's material lies outside
// its cylinder, so its chamfer cone's geometric normal needs reversing too —
// extrude.go's same rule for a clockwise circular wall).
func buildConePatch(alloc topo.Alloc, pl prismrecord.Payload, body *topo.Body, origins []provenance.Ref, cu, cv, sideRadius, capRadius, sideZ, capZ float64, reversed bool, sideEdge, capEdge *topo.Edge) *topo.Face {
	surf := coneSurface(pl, cu, cv, sideRadius, capRadius, sideZ, capZ)
	loops := []*topo.Loop{
		topobuild.NewLoop(alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{{Edge: sideEdge, Forward: true}}}),
		topobuild.NewLoop(alloc, topo.Loop{Outer: true, CoEdges: []topo.CoEdge{{Edge: capEdge, Forward: false}}}),
	}
	face := topobuild.NewFace(alloc, topo.Face{Reversed: reversed, Surface: surf, Origins: origins, Body: body, Loops: loops})
	sideEdge.Faces = append(sideEdge.Faces, face)
	capEdge.Faces = append(capEdge.Faces, face)
	return face
}

// CapNameStart and CapNameEnd name the two caps in a chamferCap role.
const (
	CapNameStart = "start"
	CapNameEnd   = "end"
)

// CapNameOf names the cap a band with material sense matSign sits on.
func CapNameOf(matSign float64) string {
	if matSign < 0 {
		return CapNameEnd
	}
	return CapNameStart
}

// FixPatchOrientation empirically verifies a patch's outward normal sign
// against a plane-local reference direction (refU, refV, refZ), reversing
// face.Reversed if the two disagree. samplePoint must lie on the patch's own
// built surface. It reads the surface's OWN Face.NormalAt — the exact
// formula every downstream reader (DX7's undercut survey included) uses — so
// no consumer can see a different answer than what was checked here, and the
// check never trusts a hand-derived sign convention: a Plane's u x v and a
// Cone's radially-outward formula both flip with which cap a band is on
// (agent-docs/modify-design.md Part R §8.3), so this call is the ONE place that
// decides the sign, from the analytic geometry itself.
//
// When NormalAt itself refuses at samplePoint, the sign is a build-time
// question this evaluator cannot finish, so §11 gives it no undecided state:
// FixPatchOrientation returns SX15 (agent-docs/modify-design.md Part R §4) as
// decaderr.ErrUnsupported rather than leaving face.Reversed at whatever the caller
// constructed it with. NormalAt's own refusal there is decaderr.ErrDegenerate, but
// that sentinel and decaderr.ErrUnsupported are opposite existence claims a caller
// branches on (capblend.BuildChecked's capband.ChamferAuditError), so the underlying error
// is folded in with %v, never %w.
func FixPatchOrientation(f *topo.Face, pl prismrecord.Payload, samplePoint r3.Vec, refU, refV, refZ float64) error {
	n, err := topobuild.NormalAt(f, samplePoint)
	if err != nil {
		return fmt.Errorf(`%w: a cap-loop chamfer band patch's outward orientation cannot be certified; its own normal reading refuses at the build's orientation sample point (%v)`, decaderr.ErrUnsupported, err)
	}
	ref := pl.Dir(refU, refV, refZ)
	if n.Value.Dot(ref) < 0 {
		f.Reversed = !f.Reversed
	}
	return nil
}

// closureOf reads the built band's edge lengths for that proof.
func closureOf(walks []survey2d.SideWalk, joins []offset2d.Join, slantIn, slantOut []*topo.Edge, slantInHeld, slantOutHeld []float64) (capband.Closure, error) {
	in := make([]float64, len(slantIn))
	out := make([]float64, len(slantOut))
	for i, edge := range slantIn {
		in[i] = edge.Length
	}
	for i, edge := range slantOut {
		out[i] = edge.Length
	}
	closure, ok := capband.ClosureOf(walks, capband.ContourJoins(joins), in, out, slantInHeld, slantOutHeld)
	if !ok {
		return capband.Closure{}, capband.ErrHeldUnbounded
	}
	return closure, nil
}
