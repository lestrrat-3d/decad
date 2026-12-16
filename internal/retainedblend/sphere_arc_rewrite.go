package retainedblend

import (
	"context"
	"fmt"
	"math"
	"slices"
	"sort"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// This file rewrites an open plane-sphere arc (route R6a, agent-docs/modify-design.md Part E §4.6). It follows
// rewriteArc (arc_rewrite.go) with the sphere's meridian section of R6 (sphere.go) in place of the quarter circle,
// plane ends that trim at the corner, and a wall that is cut where the sphere meets the setback plane.

// tubeOf is the arc blend's profile of the meridian section sec: the ball's circle from the plane's setback point at
// s = 0 to the sphere's at s = 1, P(s) = (ρc − κ·r·sin(s·φ), r·(1 − cos(s·φ))), whose radius turns once at
// s = π/(2φ) when φ > π/2.
func (a sphereArc) tubeOf(spec blendSpec, sec meridian) tubeProfile {
	r, phi, rhoC, kappa := spec.r, sec.phi, sec.rhoC, a.kappa
	p := func(s float64) (float64, float64) {
		alpha := s * phi
		return rhoC - kappa*r*math.Sin(alpha), r * (1 - math.Cos(alpha))
	}
	return newTubeProfile(p, phi)
}

// endSectionTube is the end curve the profile tp cuts in end plane g. The profile's radius is extreme at s = 0, at
// s = turn when it turns, and at s = 1, and its height is increasing, so the smallest X/ρ, the largest size and the
// smallest radius all lie at those parameters (§6.3, Profiles that turn).
func (a sphereArc) endSectionTube(tp tubeProfile, g plane) (endSection, error) {
	ca, cb := g.n.Dot(a.u), g.n.Dot(a.w)
	h := math.Abs(g.n.Dot(g.o.Sub(a.center))) / math.Hypot(ca, cb)
	at := []float64{0, 1}
	if tp.turn < 1 {
		at = append(at, tp.turn)
	}
	e := endSection{p: tp.p, kappa: a.kappa, side: a.side, h: h, slope: tp.slope, turn: tp.turn}
	rhoHi, rhoLo, zHi, q := 0.0, math.Inf(1), 0.0, math.Inf(1)
	for _, s := range at {
		rho, z := tp.p(s)
		if !(h < rho) {
			return endSection{}, fmt.Errorf("%w: a blend circle does not reach an end face", decaderr.ErrUnsupported)
		}
		_, _, qs := e.at(s)
		rhoHi, rhoLo, zHi, q = max(rhoHi, rho), min(rhoLo, rho), max(zHi, math.Abs(z)), min(q, qs)
	}
	size := rhoHi + h + zHi
	tilt := math.Abs(g.n.Dot(a.n))
	e.margin = 32*ulp*size*(1+1/q) + 2*tilt*zHi*(1+1/q)
	e.angle = 4 * ulp * (1/q + size/(rhoLo*q*q))
	return e, nil
}

// nearest is dist with the profile point it measures to: the distance from the meridian point (rho, z) to the
// blend's arc from T_A to T_B, and the radius ρ* and height z* of the nearest point of the arc.
func (m meridian) nearest(rho, z float64) (dist, rhoStar, zStar float64) {
	ta, tb := [2]float64{m.rhoA, m.zA}, [2]float64{m.rhoB, m.zB}
	dA, dB := math.Hypot(rho-ta[0], z-ta[1]), math.Hypot(rho-tb[0], z-tb[1])
	dist, rhoStar, zStar = dA, ta[0], ta[1]
	if dB < dA {
		dist, rhoStar, zStar = dB, tb[0], tb[1]
	}
	c := [2]float64{m.rhoC, m.zC}
	a0 := [2]float64{ta[0] - c[0], ta[1] - c[1]}
	a1 := [2]float64{tb[0] - c[0], tb[1] - c[1]}
	d := [2]float64{rho - c[0], z - c[1]}
	cross := func(u, v [2]float64) float64 { return u[0]*v[1] - u[1]*v[0] }
	turn := cross(a0, a1)
	l := math.Hypot(d[0], d[1])
	if l > 0 && cross(a0, d)*turn >= 0 && cross(d, a1)*turn >= 0 && d[0]*(a0[0]+a1[0])+d[1]*(a0[1]+a1[1]) > 0 {
		return math.Abs(l - m.r), c[0] + m.r*d[0]/l, c[1] + m.r*d[1]/l
	}
	return dist, rhoStar, zStar
}

// planeEndKind is how the plane meets one end of an R6a arc (§4.6).
type planeEndKind int

const (
	// endTrims is a plane that trims at the corner: the setback point lies short of the far vertex of the plane's chain
	// along the end face, which the plane continues past.
	endTrims planeEndKind = iota
	// endPastCorner is a cylinder end where the setback point lies past the far vertex W of the plane's chain along the
	// line A ∩ G: the blend's flat end runs on past W, on the cylinder, and meets the plane's continuation on a seam.
	endPastCorner
)

// rewriteSphereArc blends one open plane-sphere arc and builds the body over the rewritten mesh: the plane loses
// the region out to its setback arc, the sphere the zone down to its setback arc, each end face gains the blend's
// cap, and the strip of rows joins plane and sphere (§4.6).
func rewriteSphereArc(ctx context.Context, env topo.Env, fp facetedrecord.Payload, a sphereArc, spec blendSpec,
	role string, ord int, faceIndex map[*topo.Face]int) (*topo.Body, error) {
	if !spec.fillet {
		return nil, fmt.Errorf("%w: a chamfer of a plane-sphere arc is not built", decaderr.ErrUnsupported)
	}
	rv := a.rimView()
	if err := rv.checkSize(spec); err != nil {
		return nil, err
	}
	w := newWork(fp, a.rim, spec)
	w.faceIx = faceIndex
	slack := a.slack()
	margin := w.tau + slack
	n := a.n

	sec, err := rv.section(spec, w.tau)
	if err != nil {
		return nil, err
	}
	tp := a.tubeOf(spec, sec)
	phi := sec.phi
	// The profile must end where the section's tangent points lie: a falsifier only.
	rhoStart, zStart := tp.p(0)
	rhoEnd, zEnd := tp.p(1)
	if math.Hypot(rhoEnd-sec.rhoB, zEnd-sec.zB) > margin || math.Hypot(rhoStart-sec.rhoA, zStart-sec.zA) > margin {
		return nil, fmt.Errorf("%w: the plane-sphere arc's profile does not end at the sphere's setback circle",
			decaderr.ErrUnsupported)
	}

	fA, err := w.faceLoops(faceIndex[a.planeFace], nil)
	if err != nil {
		return nil, err
	}
	var fG [2]faceLoops
	for i := range 2 {
		if a.perp[i] != nil {
			// A cylinder end keeps its held facets: it is not re-triangulated.
			fG[i], err = w.cylFaceLoops(faceIndex[a.ends[i].face])
		} else {
			fG[i], err = w.faceLoops(faceIndex[a.ends[i].face], &a.ends[i].g)
		}
		if err != nil {
			return nil, err
		}
	}
	fB, err := w.cylFaceLoops(faceIndex[a.wallFace])
	if err != nil {
		return nil, err
	}

	// The profile's rows end on both end planes; their chords there follow the end curves to within tau.
	var ends []endSection
	splits := []float64{tp.turn}
	for i := range 2 {
		var e endSection
		var err error
		if a.perp[i] != nil {
			e, err = a.perpSection(spec, i, tp, sec.zB)
			splits = append(splits, e.perp.splits...)
		} else {
			e, err = a.endSectionTube(tp, a.ends[i].g)
		}
		if err != nil {
			return nil, err
		}
		ends = append(ends, e)
	}
	ss, err := arcRowsTubeSplit(spec, w.tau, arcProfileShare(w.tau), ends, phi, splits)
	if err != nil {
		return nil, err
	}
	ref := [2]float64{a.theta0, a.theta0 + a.span}
	rowsOf := func(ss []float64) ([]arcRow, error) {
		rows := make([]arcRow, 0, len(ss))
		prev := ref
		for _, s := range ss {
			th, err := a.sphereRowAngles(tp.p, s, prev)
			if err != nil {
				return nil, err
			}
			rho, z := tp.p(s)
			rows = append(rows, arcRow{rho: rho, z: z, theta: th})
			prev = th
		}
		return rows, nil
	}
	rows, err := rowsOf(ss)
	if err != nil {
		return nil, err
	}
	m := len(ss) - 1
	if !(rows[0].theta[1]-rows[0].theta[0] > minSine) {
		return nil, fmt.Errorf("%w: the plane's setback arc has no length", decaderr.ErrDegenerate)
	}
	// The rows' span follows the closed form the areas use: a falsifier only.
	for _, row := range []arcRow{rows[0], rows[m]} {
		if math.Abs(a.spanAtHeight(row.rho, row.z)-(row.theta[1]-row.theta[0])) > 64*ulp*(1+a.span) {
			return nil, fmt.Errorf("%w: the arc's end azimuths do not follow their planes", decaderr.ErrUnsupported)
		}
	}

	// Locate the arc in the plane's loops and in the wall's.
	onArc := func(v int) bool { return a.onRim(w.verts[v], w.beta[v]) }
	var onLineA, onWall [2]func(int) bool
	var tA [2]r3.Vec
	for i := range 2 {
		end := a.ends[i]
		pe := a.perp[i]
		t, ok := n.Cross(end.g.n).Normalize()
		if pe != nil {
			// A cylinder end's chain of A runs along the line A ∩ G through V, parallel to G's axis.
			t, ok = pe.axis, true
		}
		if !ok {
			return nil, fmt.Errorf("%w: an end face is parallel to the plane", decaderr.ErrUnsupported)
		}
		tA[i] = t
		onLineA[i] = func(v int) bool { return distToLine(w.verts[v], end.exact, t) <= w.beta[v]+slack }
		onWall[i] = func(v int) bool {
			p := w.verts[v]
			if math.Abs(p.Sub(a.sphere).Len()-a.sphereRadius) > w.beta[v]+slack {
				return false
			}
			if pe != nil {
				return math.Abs(distToLine(p, pe.g0, pe.axis)-pe.rG) <= w.beta[v]+slack
			}
			return math.Abs(end.g.offset(p)) <= w.beta[v]+slack
		}
	}
	runA, err := w.locateBy(fA, a.ends[0].v, a.ends[1].v, onArc, onLineA)
	if err != nil {
		return nil, err
	}
	runB, err := w.locateBy(fB, a.ends[0].v, a.ends[1].v, onArc, onWall)
	if err != nil {
		return nil, err
	}
	generator := map[int]bool{}
	for i := range 2 {
		chain := runA.chain[i]
		dir := tA[i]
		if w.verts[chain[len(chain)-1]].Sub(a.ends[i].exact).Dot(dir) < 0 {
			dir = dir.Scale(-1)
		}
		last := chain[len(chain)-1]
		if !(math.Abs(w.verts[last].Sub(a.ends[i].exact).Dot(dir)) > w.beta[last]+margin) {
			return nil, fmt.Errorf("%w: a face leaves an arc end along too short a run to read its direction",
				decaderr.ErrUnsupported)
		}
		runA.dir[i] = dir
		if a.perp[i] != nil {
			a.perp[i].d = dir
		}
		// The wall rises along the end plane: the first vertex of its chain that is decided above or below
		// the plane must lie above it. The chain may run on to heights past the cut.
		for _, v := range runB.chain[i] {
			generator[v] = true
		}
		for _, v := range runB.chain[i] {
			if h := a.height(w.verts[v]); math.Abs(h) > w.beta[v]+margin {
				if h < 0 {
					return nil, fmt.Errorf("%w: a plane-sphere arc whose sphere runs on past an end face is not built",
						decaderr.ErrUnsupported)
				}
				break
			}
		}
	}

	// The plane: the setback points, and the clearance of its chains.
	var remA [2][]int
	var kindA [2]planeEndKind
	for i := range 2 {
		pA := a.atTheta(rows[0].rho, rows[0].theta[i], 0)
		if kindA[i], remA[i], err = w.sphereArcPlaneEnd(a, i, runA, pA, fA, fG[i], margin); err != nil {
			return nil, err
		}
	}

	// The wall is cut at the setback height.
	w.sphereWall = &sphereWall{radius: a.sphereRadius, zS: a.height(a.sphere), rhoB: sec.rhoB, zB: sec.zB}
	cutIDs, remB, pB, err := w.clipSphereArcWall(fB, [2]int{fG[0].index, fG[1].index}, a, sec.zB, generator, runB, sec,
		margin)
	if err != nil {
		return nil, err
	}
	// Where a cylinder end's cap loop is not simple the rows are spaced again (perpCuspStar): the last gap, from s′
	// to 1, is then not certified against the end curves, and each end's chord there is charged below.
	widened := 0.0
	if sStar, err := w.perpCuspStar(a, tp, ss, rows, remB, pB, margin); err != nil {
		return nil, err
	} else if ss[m-1] > sStar {
		if ss, err = widenRowsTube(spec, w.tau, ends, ss, sStar, phi); err != nil {
			return nil, err
		}
		m = len(ss) - 1
		if rows, err = rowsOf(ss); err != nil {
			return nil, err
		}
		widened = sStar
	}

	// The plane's row, the wall's row, and the rows between them. Each row's columns step by what its two gaps
	// leave once their sagitta and the shift of the rows' ends on the end planes are spent (rowStepsTube, §6.3).
	rhoA := rows[0].rho
	steps := w.sphereArcRowSteps(rows, ss, rhoA, phi)
	colsA, err := w.arcRow(a.arcRim, rows[0], 0, rhoA, steps[0])
	if err != nil {
		return nil, err
	}
	bound := w.tau + slack
	rowCols := make([][]colPt, m+1)
	rowCols[0] = colsA
	for j := 1; j < m; j++ {
		if rowCols[j], err = w.interiorRow(a.arcRim, rows[j], bound, steps[j]); err != nil {
			return nil, err
		}
	}
	rowCols[m] = make([]colPt, len(cutIDs))
	span := rows[m].theta
	for k, id := range cutIDs {
		th := a.theta(w.verts[id], (span[0]+span[1])/2)
		rowCols[m][k] = colPt{id, (th - span[0]) / (span[1] - span[0])}
	}
	rowCols[m][0].t, rowCols[m][len(cutIDs)-1].t = 0, 1
	if widened > 0 {
		last := [2]int{rowCols[m-1][0].idx, rowCols[m-1][len(rowCols[m-1])-1].idx}
		cut := [2]int{rowCols[m][0].idx, rowCols[m][len(rowCols[m])-1].idx}
		if err := w.chargeCuspChords(ends, widened, last, cut, slack); err != nil {
			return nil, err
		}
	}

	// The plane's loops: the arc gives way to the setback arc.
	seqA := make([]int, len(colsA))
	for k, c := range colsA {
		seqA[k] = c.idx
	}
	aLoops, err := replaceRun(fA, runA, [2]int{a.ends[0].v, a.ends[1].v}, remA, [2]sideKind{trims, trims}, seqA)
	if err != nil {
		return nil, err
	}
	// The plane keeps clear of the strip. The plane loses the region between the rim's arc and the setback arc,
	// bounded by the end planes' lines, which reach both spans: the zone is the union of the two. A boundary segment
	// whose ends each lie on an end's line or beyond its trace plane cannot enter that region (beyondEnd).
	zone := [2]float64{min(a.theta0, rows[0].theta[0]), max(a.theta0+a.span, rows[0].theta[1])}
	{
		exempt := map[int]bool{a.ends[0].v: true, a.ends[1].v: true}
		for _, v := range runA.inner {
			exempt[v] = true
		}
		for i := range 2 {
			for _, v := range runA.chain[i] {
				exempt[v] = true
			}
		}
		for _, loop := range fA.loops {
			for k, v := range loop {
				q := loop[(k+1)%len(loop)]
				if exempt[v] && exempt[q] || w.segmentBeyondEnd(a, runA, v, q, margin) {
					continue
				}
				lo, hi := w.segmentRadialRange(w.verts[v], w.verts[q])
				if hi > math.Min(a.radius, rhoA)-margin-w.beta[v] && lo < math.Max(a.radius, rhoA)+margin+w.beta[v] &&
					w.nearArcZone(a.arcRim, w.verts[v], w.verts[q], rhoA, zone, margin+w.beta[v]) {
					return nil, fmt.Errorf("%w: a face boundary comes within the blend's reach of the arc", decaderr.ErrUnsupported)
				}
			}
		}
	}

	// The end faces: each keeps its corner, and the cap the rows make joins its boundary (a concave edge).
	var gLoops [2][][]int
	var capEnds [2][]int
	for i := range 2 {
		endIDs := make([]int, m+1)
		reach := make([]r3.Vec, m+1)
		for j := range endIDs {
			c := rowCols[j][0]
			if i == 1 {
				c = rowCols[j][len(rowCols[j])-1]
			}
			endIDs[j] = c.idx
			reach[j] = w.verts[c.idx]
		}
		if a.perp[i] != nil {
			capEnds[i] = endIDs
			if err := w.perpEndChecks(a, i, fG[i], runA.chain[i], runB.chain[i], kindA[i], endIDs, margin); err != nil {
				return nil, err
			}
			continue
		}
		loops, _, err := w.endFaceRun(a.ends[i], fG[i], runA.chain[i], runB.chain[i], [2]sideKind{trims, trims},
			remA[i], remB[i], endIDs, nil, reach, margin, false, nil)
		if err != nil {
			return nil, err
		}
		gLoops[i] = loops
	}
	// An end face takes the cap, so its rebuilt facets are cleared against the rest of the body as the strip is.
	var taken [][2]int
	faceList := []struct {
		loops [][]int
		n     r3.Vec
		fl    faceLoops
		gains bool
	}{{aLoops, n, fA, false}}
	for i := range 2 {
		if a.perp[i] == nil {
			faceList = append(faceList, struct {
				loops [][]int
				n     r3.Vec
				fl    faceLoops
				gains bool
			}{gLoops[i], a.ends[i].g.n, fG[i], true})
		}
	}
	for _, f := range faceList {
		from := len(w.out)
		if err := w.retriangulate(f.n, f.loops, f.fl.group); err != nil {
			return nil, err
		}
		if f.gains {
			taken = append(taken, [2]int{from, len(w.out)})
		}
		w.removed = append(w.removed, f.fl.facets...)
	}

	// A cylinder end face is not re-triangulated: its held facets stay but for the ones a cap vertex splits, and the cap
	// is new surface, cleared as a taken cap is.
	for i := range 2 {
		if a.perp[i] == nil {
			continue
		}
		r, err := w.perpCapFacets(a, i, fG[i], runA.chain[i], remA[i], kindA[i], capEnds[i], runB.chain[i], remB[i])
		if err != nil {
			return nil, err
		}
		taken = append(taken, r)
	}

	// The strip, and its tag.
	tag := rv.tag(spec, sec)
	blendGroup := len(fp.Groups)
	stripFrom := len(w.out)
	for j := range m {
		for _, t := range zipOpen(rowCols[j], rowCols[j+1]) {
			va, vb, vc := w.verts[t[0]], w.verts[t[1]], w.verts[t[2]]
			centroid := va.Add(vb).Add(vc).Scale(1.0 / 3)
			if vb.Sub(va).Cross(vc.Sub(va)).Dot(tag.outward(centroid)) < 0 {
				t[1], t[2] = t[2], t[1]
			}
			w.emit(t, blendGroup)
		}
	}
	// The band beside the wall's cut takes its cut vertices' offsets (§6.3), its azimuth term read at the larger
	// radius of its two rows: the last row's and the wall's setback circle's.
	w.chargeBand(stripFrom, bandAxis{o: a.center, n: n, ok: true}, max(sec.rhoB, rows[m-1].rho),
		filletSag(spec, (1-ss[m-1])*phi), slack)

	blend, caps, wall, charge, err := a.bracketAreas(tp, sec)
	if err != nil {
		return nil, err
	}
	for i := range 2 {
		if a.perp[i] != nil {
			w.capTrue = proofbound.AbsSumUpper(w.capTrue, caps[i])
		}
	}
	w.removedTrue = a.planeRegion(rows) + wall - caps[0] - caps[1]
	tag.trueArea = blend
	w.quadArea = charge

	groups := append([]facetedrecord.Group(nil), fp.Groups...)
	groups = append(groups, w.tagGroup(facetedrecord.Group{
		Origins: []provenance.Ref{{Producer: env.Ref, Role: role}},
		Source:  facetedrecord.BlendSource(env.Ref, ord),
	}, tag))
	for _, f := range []faceLoops{fA, fG[0], fG[1], fB} {
		groups[f.group].HasCentroid = false
		groups[f.group].Centroid = measurement.VecMeasurement{}
	}
	if err := w.checkStripClear(ctx, stripFrom, taken); err != nil {
		return nil, err
	}
	return w.build(ctx, env, groups, stripFrom, tag, faceIndex)
}

// sphereArcRowSteps is arcRowSteps for a tube angle phi.
func (w *work) sphereArcRowSteps(rows []arcRow, ss []float64, rhoA, phi float64) []float64 {
	m := len(rows) - 1
	rho := make([]float64, m+1)
	shift := make([]float64, m-1)
	for j, row := range rows {
		rho[j] = row.rho
		if j > 0 && j < m {
			prev := rows[j-1].theta
			shift[j-1] = max(math.Abs(row.theta[0]-prev[0]), math.Abs(row.theta[1]-prev[1]))
		}
	}
	rho[0] = rhoA
	return rowStepsTube(w.spec, w.tau, ss, rho, shift, phi)
}

// sphereArcPlaneEnd reads how the plane meets end i of the arc and returns the end's kind with the vertices of the
// plane's chain along the end face that the setback point removes (§4.6). A plane that trims at the corner needs the
// setback point ahead of the arc's end and short of the chain's last vertex, which the plane continues past
// (endTrims). On a cylinder end a setback point behind the corner means the plane wraps the end face, which is refused.
// A cylinder end whose chain ends short of the setback point takes the past-corner end when the plane and the cylinder
// both continue past the chain the way pastCornerEnd requires. pA is the setback point.
func (w *work) sphereArcPlaneEnd(a sphereArc, i int, run edgeRun, pA r3.Vec, fA, fG faceLoops,
	margin float64) (planeEndKind, []int, error) {
	end, chain, d := a.ends[i], run.chain[i], run.dir[i]
	tP := tau(pA, end.exact, d)
	if a.perp[i] != nil && tP < -margin {
		// The setback point lies behind the corner on the cylinder's side: the plane wraps the cylinder end face.
		return endTrims, nil, fmt.Errorf("%w: a plane-sphere arc whose plane wraps a cylinder end face is not built",
			decaderr.ErrUnsupported)
	}
	if tP <= margin {
		return endTrims, nil, fmt.Errorf("%w: a setback point lies behind an arc end", decaderr.ErrUnsupported)
	}
	lastV := chain[len(chain)-1]
	for _, v := range chain {
		if math.Abs(tau(w.verts[v], end.exact, d)-tP) <= 4*margin {
			return endTrims, nil, fmt.Errorf("%w: a setback point falls on a vertex of its face's boundary",
				decaderr.ErrUnsupported)
		}
	}
	gap, bound := tau(w.verts[lastV], end.exact, d)-tP, w.beta[lastV]+margin
	switch {
	case gap > bound:
		var rem []int
		for _, v := range chain {
			if tau(w.verts[v], end.exact, d) < tP {
				rem = append(rem, v)
			}
		}
		return endTrims, rem, nil
	case gap < -bound && a.perp[i] != nil:
		rem, err := w.pastCornerEnd(a, i, chain, fA, fG, margin)
		if err != nil {
			return endTrims, nil, err
		}
		return endPastCorner, rem, nil
	}
	// clearance refuses every gap within the bound: SR4 on a plane end whose chain ends short of the setback point, SR5
	// where the held bounds cannot tell.
	return endTrims, nil, clearance(gap, bound, "the plane beside the arc")
}

// pastCornerEnd checks the plane and the cylinder beside the far end W of the cylinder's chain along L′ at end i,
// where the setback point lies past it (§4.6), and returns the vertices of A's chain before W, which the plane
// loses: the seam runs from W to the setback point. W is the last vertex of the run of A's chain from the corner that
// G's loop holds. A's loop may hold further chain vertices past it that G does not, where a third face meets A and G
// at W in two mesh vertices: each lies within the two bounds and the margin of W, else the chain disagrees.
//
// Let q be the neighbour in A's loop of the chain's last vertex that is neither a chain vertex nor the corner, and q′
// the neighbour in G's loop of W that is neither. The plane continues past W on the far side of the end's trace plane
// from the arc: q lies beyond it, else the blend consumes the plane beside the arc (SR4), or SR5 where the bound of q
// cannot tell. The cylinder leaves L′ at W on the plane's material side: q′ lies below the plane, else "a cylinder end
// face continues past the plane's chain on the blend's side". Where q′ lies within its bound and the margin of the
// plane, the exact direction of G's boundary at W decides instead (pastCornerTangent), and the run it reads from W to
// the first vertex decided below the plane is kept for the cap's reach check (perpEndChecks).
func (w *work) pastCornerEnd(a sphereArc, i int, chain []int, fA, fG faceLoops, margin float64) ([]int, error) {
	end := a.ends[i]
	disagree := fmt.Errorf("%w: an end face's chains disagree with the faces beside the edge", decaderr.ErrUnsupported)
	li, ok := fG.loopWith(end.v)
	if !ok {
		return nil, disagree
	}
	inG := map[int]bool{}
	for _, v := range fG.loops[li] {
		inG[v] = true
	}
	far := -1
	for k, v := range chain {
		if !inG[v] {
			break
		}
		far = k
	}
	if far < 0 {
		return nil, disagree
	}
	// A chain vertex past W that G does not hold must be a second mesh vertex of the same corner: it lies within the two
	// bounds and the margin of W. A vertex farther along L′ would sit inside the seam.
	for _, v := range chain[far+1:] {
		if w.verts[v].Sub(w.verts[chain[far]]).Len() > w.beta[v]+w.beta[chain[far]]+margin {
			return nil, disagree
		}
	}
	skip := map[int]bool{end.v: true}
	for _, v := range chain {
		skip[v] = true
	}
	q, ok := outerNeighbour(fA, end.v, chain[len(chain)-1], skip)
	q2, ok2 := outerNeighbour(fG, end.v, chain[far], skip)
	if !ok || !ok2 {
		return nil, disagree
	}
	if err := clearance(a.sideOfTrace(i, w.verts[q]), w.beta[q]+margin, "the plane beside the arc"); err != nil {
		return nil, err
	}
	if !(a.height(w.verts[q2]) < -(w.beta[q2] + margin)) {
		run, ok := w.pastCornerTangent(a, i, chain[far], fA.index, fG, li, margin)
		if !ok {
			return nil, fmt.Errorf("%w: a cylinder end face continues past the plane's chain on the blend's side",
				decaderr.ErrUnsupported)
		}
		w.pastRun[i] = run
	}
	return chain[:far], nil
}

// outerNeighbour is the neighbour of vertex v in the loop of f that holds both v and from, which is not in skip. It is
// false unless exactly one of the two neighbours qualifies.
func outerNeighbour(f faceLoops, from, v int, skip map[int]bool) (int, bool) {
	li, ok := f.loopWith(from, v)
	if !ok {
		return 0, false
	}
	loop := f.loops[li]
	at := indexIn(loop, v)
	found, n := 0, 0
	for _, x := range []int{loop[(at+len(loop)-1)%len(loop)], loop[(at+1)%len(loop)]} {
		if !skip[x] {
			found, n = x, n+1
		}
	}
	return found, n == 1
}

// segmentBeyondEnd reports whether the plane's boundary segment from vertex v to vertex q cannot enter the lost
// region: for some end, each of its two ends is a vertex of A's chain along that end face, which lies on A ∩ G_i, or
// lies beyond the end's trace plane (beyondEnd). The lost region lies on the sector's side of both trace planes, so
// such a segment touches a trace plane only at chain vertices. The full cylinder's outside is not used: it is not
// convex in A's plane.
func (w *work) segmentBeyondEnd(a sphereArc, run edgeRun, v, q int, margin float64) bool {
	for i := range 2 {
		onSide := func(x int) bool {
			return slices.Contains(run.chain[i], x) || a.beyondEnd(i, w.verts[x], w.beta[x], margin)
		}
		if onSide(v) && onSide(q) {
			return true
		}
	}
	return false
}

// sideOfTrace is the offset of p from end i's trace plane, positive on the side away from the arc's sector: the
// plane's own offset, turned where the plane faces the sector (a plane end's normal is the face's outward normal; a
// cylinder end's trace plane already has the sector on its negative side).
func (a sphereArc) sideOfTrace(i int, p r3.Vec) float64 {
	g := a.ends[i].g
	off := g.offset(p)
	if g.offset(a.atTheta(a.radius, a.theta0+a.span/2, 0)) > 0 {
		return -off
	}
	return off
}

// beyondEnd reports whether v, held within bound of its point, lies beyond end i's trace plane by more than margin:
// on the far side of the plane through A ∩ G_i along the axis from the arc's sector. The plane's lost region lies on
// the sector's side of both ends' trace planes, so a boundary segment whose ends are each beyond an end, or on A ∩ G_i,
// cannot enter it.
func (a sphereArc) beyondEnd(i int, v r3.Vec, bound, margin float64) bool {
	return a.sideOfTrace(i, v) > bound+margin
}

// clipSphereArcWall cuts the sphere face at the setback height tb above the plane, keeping the part beyond it, as
// clipArcWall does for a cylinder wall, with the curved wall's rule of rewriteWall for the vertices inside the
// face and two guards that keep the face's part in the blend's zone inside the arc's sector (§4.6). generator
// holds the vertices of the wall's lines along the end faces, which sit inside the removed zone legitimately. It
// returns the cut vertices in order of angle, the removed part of each end's chain and the cut vertex on it. endFaces
// are the indices of the two end faces.
func (w *work) clipSphereArcWall(f faceLoops, endFaces [2]int, a sphereArc, tb float64, generator map[int]bool,
	run edgeRun, sec meridian, margin float64) ([]int, [2][]int, [2]int, error) {
	slack := a.slack()
	mid := a.theta0 + a.span/2
	seamVertex := w.seamVerticesNearCut(f.index, endFaces, a, tb, run, margin)
	inLoop := map[int]bool{}
	for _, loop := range f.loops {
		for _, v := range loop {
			inLoop[v] = true
		}
	}
	// inSector reports whether p lies in the arc's sector, at radius rho and height z, by delta: its azimuth lies
	// between the azimuths where the circle of radius rho at height z meets the two end faces, by delta along the
	// circle.
	inSector := func(p r3.Vec, rho, z, delta float64) bool {
		t0, ok0 := a.endAzimuthAtHeight(0, rho, z, a.theta0)
		t1, ok1 := a.endAzimuthAtHeight(1, rho, z, a.theta0+a.span)
		if !ok0 || !ok1 || !(rho > 0) {
			return false
		}
		th := a.theta(p, mid)
		return t0+delta/rho < th && th < t1-delta/rho
	}
	zoneRefuse := fmt.Errorf("%w: the sphere face reaches the blend's zone outside the arc's end faces",
		decaderr.ErrUnsupported)
	g := map[int]float64{}
	for _, facet := range f.facets {
		for _, v := range w.fp.Tris[facet] {
			if _, seen := g[v]; seen {
				continue
			}
			p := w.verts[v]
			beta := w.beta[v]
			if a.onRim(p, beta) {
				wide := (beta + slack) / a.radius
				if th := a.theta(p, mid); th >= a.theta0-wide && th <= a.theta0+a.span+wide {
					g[v] = -tb
					continue
				}
				// A rim vertex outside the arc lies on a second arc: it falls to the zone guard.
			}
			gv := a.side*a.height(p) - tb
			if generator[v] && gv < -margin-beta {
				g[v] = gv
				continue
			}
			if seamVertex[v] {
				// A vertex of the seam S ∩ G_i within its band of the cut takes the side its held height gives; kept,
				// its bound grows as a kept inner vertex's does (§4.6).
				if gv > 0 {
					dist, _, _ := sec.nearest(a.radial(p), a.height(p))
					raised := proofbound.AbsSumUpper(max(beta, dist), slack)
					w.beta[v] = raised
					w.raised = max(w.raised, raised)
				}
				g[v] = gv
				continue
			}
			if !generator[v] && gv <= beta+slack+w.tau && !inSector(p, a.radial(p), a.height(p), beta+slack) {
				return nil, [2][]int{}, [2]int{}, zoneRefuse
			}
			if !inLoop[v] {
				g[v] = gv
				if gv > 0 && gv <= beta+slack {
					// A kept inner vertex within its bound of the cut plane may have its true point in the removed
					// zone: its bound grows to its distance from the blend face. The nearest profile point has the
					// vertex's own azimuth, and is a point of the blend only inside the sector at its radius.
					dist, rhoStar, zStar := sec.nearest(a.radial(p), a.height(p))
					raised := proofbound.AbsSumUpper(max(beta, dist), slack)
					if !inSector(p, rhoStar, zStar, proofbound.AbsSumUpper(raised, slack)) {
						return nil, [2][]int{}, [2]int{}, fmt.Errorf("%w: a vertex inside the sphere face lies within the blend's reach of an end plane",
							decaderr.ErrUnsupported)
					}
					w.beta[v] = raised
					w.raised = max(w.raised, raised)
				}
				continue
			}
			if err := clearance(gv, beta+slack+w.tau, "the wall"); err != nil {
				return nil, [2][]int{}, [2]int{}, err
			}
			g[v] = gv
		}
	}
	cut := func(x, y int, facetBound float64) int {
		key := [2]int{min(x, y), max(x, y)}
		if id, ok := w.cuts[key]; ok {
			return id
		}
		t := g[x] / (g[x] - g[y])
		p := w.verts[x].Add(w.verts[y].Sub(w.verts[x]).Scale(t))
		id := w.vertex(p, facetBound+slack+w.tau)
		w.noteCut(id, facetBound)
		w.cuts[key] = id
		return id
	}
	w.clipFacets(f.facets, g, f.group, cut)
	w.removed = append(w.removed, f.facets...)

	var rem [2][]int
	var pb [2]int
	for i := range 2 {
		var err error
		if rem[i], pb[i], err = w.chainCrossing(a.ends[i].v, run.chain[i], g); err != nil {
			return nil, rem, pb, err
		}
	}
	ids := make([]int, 0, len(w.cuts))
	for _, id := range w.cuts {
		ids = append(ids, id)
	}
	// Equal places are ordered by vertex id, not by the map they were read from. No public case with equal places is
	// known.
	sort.Slice(ids, func(x, y int) bool {
		tx, ty := a.theta(w.verts[ids[x]], mid), a.theta(w.verts[ids[y]], mid)
		if tx != ty {
			return tx < ty
		}
		return ids[x] < ids[y]
	})
	if len(ids) < 2 || ids[0] != pb[0] || ids[len(ids)-1] != pb[1] {
		return nil, rem, pb, fmt.Errorf("%w: the wall's cut does not run from one end face to the other", decaderr.ErrUnsupported)
	}
	return ids, rem, pb, nil
}

// bracketAreas are the exact areas of the blend face and of the cap each end face gains, with the charge that
// covers their quadrature and evaluation error and that of the closed forms the removed area reads (§6.3,
// Bracketed areas). It refuses an area that is not finite.
//
// The blend's area is r·φ·∫ ρ(s)·Δθ(ρ(s)) ds, bracketed separately where ρ rises and where it falls, so that each
// term, a multiple of ρ or of ρ·acos(h̃/ρ), is monotone on its piece. The cap at an end plane is
// κ·(∫_0^{zB} X_e dz − wallInG), X_e(z) = √(ρ_e(z)² − h̃²) with ρ_e(z) = ρc − κ·√(r² − (z − r)²), bracketed in z
// on [0, min(r, zB)] and on [r, zB], where X_e is monotone.
func (a sphereArc) bracketAreas(tp tubeProfile, sec meridian) (blend float64, caps [2]float64, wall, charge float64, err error) {
	r, phi, kappa := sec.r, sec.phi, a.kappa
	rhoOf := func(s float64) float64 { rho, _ := tp.p(s); return rho }
	sig := a.endSigns()
	var h [2]float64
	base := a.span
	for i := range 2 {
		h[i] = a.endOffset(i)
		base -= sig[i] * math.Acos(h[i]/a.radius)
	}
	// evalRho bounds the rounding of a computed profile radius, and amp the amplification an acos or a square root
	// of the radius gives it: ρ·acos(h/ρ) changes by at most (π + 1/q) per unit of ρ, q = √(ρ² − h²)/ρ.
	evalRho := proofbound.ProductUpper(16*ulp, proofbound.AbsSumUpper(math.Abs(sec.rhoC), proofbound.ProductUpper(r, 2+phi)))

	pieces := [][2]float64{{0, 1}}
	if tp.turn < 1 {
		pieces = [][2]float64{{0, tp.turn}, {tp.turn, 1}}
	}
	hasPerp := a.perp[0] != nil || a.perp[1] != nil
	if hasPerp {
		// A cylinder end's term is bracketed by its variation, on pieces that also split at its s_G.
		if blend, charge, err = a.perpBlendArea(tp, sec, evalRho); err != nil {
			return 0, caps, 0, 0, err
		}
		pieces = nil
	}
	for _, pc := range pieces {
		rhoLo, rhoHi := math.Min(rhoOf(pc[0]), rhoOf(pc[1])), math.Max(rhoOf(pc[0]), rhoOf(pc[1]))
		terms := []func(float64) float64{func(s float64) float64 { return base * rhoOf(s) }}
		// base's own rounding, and the profile radius' in the first term.
		baseErr := proofbound.ProductUpper(16*ulp, proofbound.AbsSumUpper(a.span, 4*math.Pi, 2/qOf(a.radius, h[0], h[1])))
		pieceErr := proofbound.ProductUpper(baseErr, rhoHi)
		pieceErr = proofbound.AbsSumUpper(pieceErr, proofbound.ProductUpper(math.Abs(base), proofbound.AbsSumUpper(evalRho, 2*ulp*rhoHi)))
		for i := range 2 {
			hi, sg := h[i], sig[i]
			if hi >= 0 {
				terms = append(terms, func(s float64) float64 { rho := rhoOf(s); return sg * rho * math.Acos(hi/rho) })
			} else {
				ah := -hi
				terms = append(terms,
					func(s float64) float64 { return sg * math.Pi * rhoOf(s) },
					func(s float64) float64 { rho := rhoOf(s); return -sg * rho * math.Acos(ah/rho) })
			}
			q := qOf(rhoLo, h[i], h[i])
			amp := proofbound.AbsSumUpper(math.Pi, 2/q)
			pieceErr = proofbound.AbsSumUpper(pieceErr, proofbound.ProductUpper(proofbound.AbsSumUpper(evalRho, 16*ulp*rhoHi), amp))
		}
		v, c := bracketIntegral(terms, pc[0], pc[1], bracketSteps)
		blend += v
		charge = proofbound.AbsSumUpper(charge, proofbound.ProductUpper(r*phi, proofbound.AbsSumUpper(c, 2*(pc[1]-pc[0])*pieceErr)))
	}
	if !hasPerp {
		blend = r * phi * blend
	}
	// 64 ulp of the blend's own scale charge the rounding of the constants the blend's integrand reads (the span, the
	// rim's radius).
	blendScale := r * phi * a.radius * (a.span + 2*math.Pi)
	charge = proofbound.AbsSumUpper(charge, 64*ulp*blendScale)

	zB := sec.zB
	wall = a.wallZoneArea(zB)
	rs := a.sphereRadius
	for i := range 2 {
		if a.perp[i] == nil {
			continue
		}
		v, c, err := a.perpWallTerm(i, zB)
		if err != nil {
			return 0, caps, 0, 0, err
		}
		wall += v
		charge = proofbound.AbsSumUpper(charge, c)
	}
	// A closed form's terms are acos, asin and atan of ratios that approach their ends where the circle of radius
	// ρ_s(z) grazes an end plane, so each loses at most 16 ulp·(1/q)·(1/min(1, ρ/R)) of its size over [0, zB],
	// where ρ_s is smallest at the two ends of the interval.
	rhoMin := math.Min(a.radius, sec.rhoB)
	// Λ is at least 1 where a plane end reads it, and the zone's constant term R_s·span·zB is charged even when both ends
	// are cylinders.
	lambda := 1.0
	for i := range 2 {
		if a.perp[i] != nil {
			continue
		}
		lambda = max(lambda, 1/(math.Min(qOf(a.radius, h[i], h[i]), qOf(sec.rhoB, h[i], h[i]))*math.Min(1, rhoMin/rs)))
	}
	zoneScale := rs * ((a.span+2*math.Pi)*(math.Abs(zB)+rs) + 4*rs)
	charge = proofbound.AbsSumUpper(charge, proofbound.ProductUpper(256*ulp*lambda, zoneScale))
	if math.IsNaN(wall) || math.IsInf(wall, 0) || math.IsNaN(blend) || math.IsInf(blend, 0) {
		return 0, caps, 0, 0, errAreaNotFinite()
	}

	for i := range 2 {
		if a.perp[i] != nil {
			v, c, err := a.perpCapArea(i, sec)
			if err != nil {
				return 0, caps, 0, 0, err
			}
			caps[i] = v
			charge = proofbound.AbsSumUpper(charge, c)
			continue
		}
		hi := math.Abs(h[i])
		rhoE := func(z float64) float64 { return sec.rhoC - kappa*math.Sqrt(z*(2*r-z)) }
		xe := func(z float64) float64 { rho := rhoE(z); return math.Sqrt((rho - hi) * (rho + hi)) }
		zPieces := [][2]float64{{0, min(r, zB)}}
		if zB > r {
			zPieces = append(zPieces, [2]float64{r, zB})
		}
		integral := 0.0
		for _, pc := range zPieces {
			v, c := bracketIntegral([]func(float64) float64{xe}, pc[0], pc[1], bracketSteps)
			integral += v
			rhoLo := math.Min(rhoE(pc[0]), rhoE(pc[1]))
			q := qOf(rhoLo, hi, hi)
			xErr := proofbound.AbsSumUpper(proofbound.DivUpper(proofbound.AbsSumUpper(evalRho, 16*ulp*sec.rhoC), q), 16*ulp*sec.rhoC)
			charge = proofbound.AbsSumUpper(charge, c, proofbound.ProductUpper(2*(pc[1]-pc[0]), xErr))
		}
		inG := a.wallInG(i, zB)
		caps[i] = kappa * (integral - inG)
		gScale := rs * rs * math.Pi
		charge = proofbound.AbsSumUpper(charge, proofbound.ProductUpper(256*ulp*lambda, gScale))
		if math.IsNaN(caps[i]) || math.IsInf(caps[i], 0) {
			return 0, caps, 0, 0, errAreaNotFinite()
		}
	}
	return blend, caps, wall, charge, nil
}

// qOf is the smallest √(ρ² − h²)/ρ over the circles of radius rho about an end plane at distance h, h2 being a
// second end plane's: the sine of the angle at which the circle meets the plane. It is 0 where a circle misses a
// plane, so a charge read through it is infinite.
func qOf(rho, h, h2 float64) float64 {
	q := math.Inf(1)
	for _, x := range []float64{h, h2} {
		if !(rho > math.Abs(x)) {
			return math.SmallestNonzeroFloat64
		}
		q = math.Min(q, math.Sqrt((rho-math.Abs(x))*(rho+math.Abs(x)))/rho)
	}
	return math.Max(q, math.SmallestNonzeroFloat64)
}

// chargeCuspChords charges the last gap, from the profile parameter star to 1, of every end after the rows were spaced
// again (perpCuspStar): its chord on each end face no longer lies within tau of its end curve. The two ends of the
// chord state how far it does (endChord), and how far the wall's cut vertex at the other end of the chord may lie
// from the exact point (rewriteArc's argument: a chord end that moves by eps moves the chord's points by at most
// eps). last and cut are the last row's and the wall's cut row's vertex at each end.
func (w *work) chargeCuspChords(ends []endSection, star float64, last, cut [2]int, slack float64) error {
	for i, e := range ends {
		chord, err := endChord(e, star, 1, w.tau)
		if err != nil {
			return err
		}
		w.beta[last[i]] = max(w.beta[last[i]], proofbound.AbsSumUpper(chord, w.beta[cut[i]], slack))
	}
	return nil
}

// seamVerticesNearCut holds the vertices of the wall's chains along the end faces that lie within their band of the cut
// height tb, β + slack + τ over it or margin + β under it, and that may take the side their held heights give (§4.6).
// Walking a chain away from the arc, the band's vertices and the first vertex past them that clears the cut by
// β + slack + τ must each be used by exactly the sphere face wall and its end face; the band's held heights must lie
// farther than 64·ulp·scale from tb, so that the cut vertex stands apart from them, and once one lies over the cut
// none may lie under it; and no facet of any other face
// may come within its bound, the run's largest bound, slack and margin of the run from the vertex before the band to
// the clearing vertex (runClear). A band that a rim vertex, a vertex decided under the cut, or the chain's end follows is
// not read. Any vertex left out falls to the wall's clearance gate.
func (w *work) seamVerticesNearCut(wall int, endFaces [2]int, a sphereArc, tb float64, run edgeRun,
	margin float64) map[int]bool {
	slack := a.slack()
	var faces map[int]map[int]bool
	onSeam := func(v, i int) bool {
		if faces == nil {
			faces = w.faceOfVertex()
		}
		fs := faces[v]
		return len(fs) == 2 && fs[wall] && fs[endFaces[i]]
	}
	out := map[int]bool{}
	for i := range 2 {
		var band []int
		over := false
		before := a.ends[i].v
		for _, v := range run.chain[i] {
			p := w.verts[v]
			beta := w.beta[v]
			if a.onRim(p, beta) {
				// A rim vertex takes height −tb.
				if len(band) > 0 {
					break
				}
				before = v
				continue
			}
			gv := a.side*a.height(p) - tb
			if gv < -margin-beta {
				if len(band) > 0 {
					// The held heights fall back under the cut: the side of the band is not read.
					break
				}
				before = v
				continue
			}
			if gv > beta+slack+w.tau {
				if len(band) > 0 && onSeam(v, i) {
					runVerts := append(append([]int{before}, band...), v)
					if w.runClear(runVerts, slack, margin, wall, endFaces[i]) {
						for _, x := range band {
							out[x] = true
						}
					}
				}
				break
			}
			if !(math.Abs(gv) > 64*ulp*a.scale) || (over && gv < 0) || !onSeam(v, i) {
				break
			}
			over = over || gv > 0
			band = append(band, v)
		}
	}
	return out
}

// runClear reports whether every facet of a face not in exclude lies farther from the held run of vertices verts, and
// the edges between them, than the run's largest bound, the facet's bound δ(t), slack and margin. The distance read is
// the gap between the axis-aligned boxes of the run and of the facet, which no point of either exceeds: a lower bound,
// so the check only refuses.
func (w *work) runClear(verts []int, slack, margin float64, exclude ...int) bool {
	box := func(vs []int) (lo, hi r3.Vec) {
		lo, hi = w.verts[vs[0]], w.verts[vs[0]]
		for _, v := range vs {
			p := w.verts[v]
			lo = r3.NewVec(min(lo.X, p.X), min(lo.Y, p.Y), min(lo.Z, p.Z))
			hi = r3.NewVec(max(hi.X, p.X), max(hi.Y, p.Y), max(hi.Z, p.Z))
		}
		return lo, hi
	}
	lo, hi := box(verts)
	reach := 0.0
	for _, v := range verts {
		reach = max(reach, w.beta[v])
	}
	for k, tri := range w.fp.Tris {
		if slices.Contains(exclude, w.fp.FaceOf[k]) {
			continue
		}
		tlo, thi := box(tri[:])
		delta := max(w.beta[tri[0]], w.beta[tri[1]], w.beta[tri[2]])
		gap := max(tlo.X-hi.X, lo.X-thi.X, tlo.Y-hi.Y, lo.Y-thi.Y, tlo.Z-hi.Z, lo.Z-thi.Z)
		if !(gap > proofbound.AbsSumUpper(reach, delta, slack, margin)) {
			return false
		}
	}
	return true
}

// chainCrossing walks the sphere's chain from the arc's end v along the end face, with g the height of each wall vertex
// above the setback height: it returns the vertices below the setback height, which the cut removes, and the cut
// vertex on the chain edge that crosses it.
func (w *work) chainCrossing(v int, chain []int, g map[int]float64) ([]int, int, error) {
	seq := append([]int{v}, chain...)
	var rem []int
	for k := 1; k < len(seq); k++ {
		if g[seq[k]] <= 0 {
			rem = append(rem, seq[k])
			continue
		}
		if g[seq[k-1]] > 0 {
			break
		}
		id, ok := w.cuts[[2]int{min(seq[k-1], seq[k]), max(seq[k-1], seq[k])}]
		if !ok {
			return rem, 0, fmt.Errorf("%w: the wall's generator edge at the setback height was not cut", decaderr.ErrUnsupported)
		}
		return rem, id, nil
	}
	return rem, 0, fmt.Errorf("%w: the wall's generator ends before the blend's setback height", decaderr.ErrDegenerate)
}
