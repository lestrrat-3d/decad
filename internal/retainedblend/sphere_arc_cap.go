package retainedblend

import (
	"fmt"
	"maps"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// This file builds the cap a plane-sphere arc's blend gives a cylinder end G perpendicular to the rim's axis
// (agent-docs/modify-design.md Part E §4.6). G is not re-triangulated: its held facets stay, the ones that keep an
// edge of A's chain along G or of the sphere's chain along G are split where the cap's vertices fall on the edge,
// and the cap's facets join them, as arc_end_cyl_cap.go does for a cylinder parallel to the axis. The cap's chart
// is (x, z): x the distance from V along d, the sense A's chain along G leaves V, and z the height above A.

// perpChart is p in end i's cap chart: the distance x from V along d, measured in the foot line of p's height,
// and the height z. A point of G lies at F(z) + T·a, so x is its T read along d from V's.
func (a sphereArc) perpChart(i int, p r3.Vec) pt2 {
	pe := a.perp[i]
	z := a.height(p)
	x := pe.d.Dot(p.Sub(a.foot(i, z))) - pe.d.Dot(a.ends[i].exact.Sub(a.foot(i, 0)))
	return pt2{x, z}
}

// outwardPerp is G's outward normal at p, away from G's axis: G's material lies inside it.
func (a sphereArc) outwardPerp(i int, p r3.Vec) r3.Vec {
	pe := a.perp[i]
	q := p.Sub(pe.g0)
	return q.Sub(pe.axis.Scale(q.Dot(pe.axis)))
}

// angleAboutPerp is the angle of p about G's axis, in the frame (n, e).
func (a sphereArc) angleAboutPerp(i int, p r3.Vec) float64 {
	pe := a.perp[i]
	q := p.Sub(pe.g0)
	return math.Atan2(q.Dot(pe.e), q.Dot(a.n))
}

// perpEndChecks are endFaceRun's gates for a cylinder end perpendicular to the axis: V's loop in G runs between A's
// chain and the sphere's chain, G is reflex at V by the exact directions of the two chains (the edge is concave),
// and no other part of G comes within reach of the cap. Every check only refuses. Where the flat end runs past the
// chain's far vertex W (endPastCorner), G's boundary leaves W below the plane, and a segment whose ends are each V, a
// vertex of A's chain or a point below the plane by more than its bound and margin cannot meet the cap, which lies on
// the plane's air side. A vertex of the run pastCornerTangent read past W counts as below: the exact curve it stands
// for lies below the plane. A vertex of the sphere's chain, which lies on the air side, is not skipped with a point
// below.
func (w *work) perpEndChecks(a sphereArc, i int, g faceLoops, chainA, chainB []int, kind planeEndKind, reachIDs []int,
	margin float64) error {
	pe := a.perp[i]
	end := a.ends[i]
	li, ok := g.loopWith(end.v)
	if !ok {
		return fmt.Errorf("%w: an end face does not hold the edge's corner", decaderr.ErrUnsupported)
	}
	loop := g.loops[li]
	n := len(loop)
	at := indexIn(loop, end.v)
	prev, next := loop[(at+n-1)%n], loop[(at+1)%n]
	var aFirst bool
	switch {
	case next == chainA[0] && prev == chainB[0]:
	case next == chainB[0] && prev == chainA[0]:
		aFirst = true
	default:
		return fmt.Errorf("%w: an end face's chains disagree with the faces beside the edge", decaderr.ErrUnsupported)
	}
	undecided := fmt.Errorf("%w: an end face's turn at the edge's corner is undecided", decaderr.ErrUnsupported)
	// A's chain leaves V along the cylinder's axis in the sense of d. The sphere's chain leaves it along the
	// meeting of the sphere and G, whose direction is N_S × N_G, toward the chain's last vertex.
	nS, ok := end.exact.Sub(a.sphere).Normalize()
	nG, ok2 := a.outwardPerp(i, end.exact).Normalize()
	if !ok || !ok2 {
		return undecided
	}
	dirB, ok := nS.Cross(nG).Normalize()
	if !ok {
		return undecided
	}
	lastB := chainB[len(chainB)-1]
	s := dirB.Dot(w.verts[lastB].Sub(end.exact))
	if !(math.Abs(s) > w.beta[lastB]+margin) {
		return undecided
	}
	if s < 0 {
		dirB = dirB.Scale(-1)
	}
	dirA := pe.d
	in, out := dirB, dirA
	if aFirst {
		in, out = dirA, dirB
	}
	switch cornerTurn(in, out, nG) {
	case 0:
		return undecided
	case 1:
		return fmt.Errorf("%w: an end face's corner does not match the edge's convexity", decaderr.ErrUnsupported)
	}
	reach := 0.0
	for _, v := range reachIDs {
		reach = max(reach, w.verts[v].Sub(end.exact).Len())
	}
	reach += margin
	skip := map[int]bool{end.v: true}
	for _, v := range chainA {
		skip[v] = true
	}
	for _, v := range chainB {
		skip[v] = true
	}
	below := func(v int) bool {
		return v == end.v || slices.Contains(chainA, v) || slices.Contains(w.pastRun[i], v) ||
			a.height(w.verts[v]) < -(w.beta[v]+margin)
	}
	for _, lp := range g.loops {
		for k, v := range lp {
			q := lp[(k+1)%len(lp)]
			if skip[v] && skip[q] || kind == endPastCorner && below(v) && below(q) {
				continue
			}
			if distToSegment(end.exact, w.verts[v], w.verts[q]) < reach+w.beta[v]+w.beta[q] {
				return fmt.Errorf("%w: another part of an end face comes within the blend's reach of the corner",
					decaderr.ErrUnsupported)
			}
		}
	}
	return nil
}

// perpCapPoly is the cap's loop in end i's chart, P_A first: the rows' end points E_0 … E_{m−1}, the wall's cut
// vertex pB at the loop's second cusp, the sphere's chain back down to V (remB, listed from V upward), and V.
// Points are taken relative to the first, as capPoly does.
func (w *work) perpCapPoly(a sphereArc, i int, rows []arcRow, remB []int, pB int) []pt2 {
	m := len(rows) - 1
	pts := make([]r3.Vec, 0, m+len(remB)+3)
	for _, row := range rows[:m] {
		pts = append(pts, a.atTheta(row.rho, row.theta[i], row.z))
	}
	pts = append(pts, w.verts[pB])
	for _, v := range slices.Backward(remB) {
		pts = append(pts, w.verts[v])
	}
	pts = append(pts, a.ends[i].exact)
	ps := make([]pt2, len(pts))
	for k, p := range pts {
		ps[k] = a.perpChart(i, p)
	}
	for k := len(ps) - 1; k >= 0; k-- {
		ps[k] = pt2{ps[k].u - ps[0].u, ps[k].w - ps[0].w}
	}
	return ps
}

// perpCuspStar is the cusp path of D5.4. The torus touches the sphere along the setback circle, so on G the end
// curve and the sphere's curve meet tangentially at pB, and the held sphere chain, which lies within its bounds of
// the true curve, can cross the last rows' ends. Where the cap's loop of a cylinder end is not simple, the last row
// before the wall's must lie farther from the wall's cut than that cut can stray: it returns the smallest profile
// parameter s′ that every such end's curve allows (cuspParamPerp), or 1 when every loop is simple. rows are the
// rows of ss, remB the removed part of each end's sphere chain and pB the cut vertex on it.
func (w *work) perpCuspStar(a sphereArc, tp tubeProfile, ss []float64, rows []arcRow, remB [2][]int, pB [2]int,
	margin float64) (float64, error) {
	m := len(rows) - 1
	star := 1.0
	for i := range 2 {
		if a.perp[i] == nil || capSimple2(w.perpCapPoly(a, i, rows, remB[i], pB[i]), m) == nil {
			continue
		}
		reach := w.beta[pB[i]]
		for _, v := range remB[i] {
			if a.height(w.verts[v]) > rows[m-1].z {
				reach = max(reach, w.beta[v])
			}
		}
		s, err := a.cuspParamPerp(i, tp, ss, proofbound.AbsSumUpper(reach, margin))
		if err != nil {
			return 0, err
		}
		star = min(star, s)
	}
	return star, nil
}

// perpCapFacets builds end i's cap and the split of the held facets of G it needs, emitting both into w.out
// under G's group. chainA is A's chain along G and remA its vertices the plane loses, endIDs the rows' end
// vertices from P_A (row 0) to the wall's cut vertex pB (row m), chainB the sphere's chain along G and remB its
// vertices below pB. Where the plane trims at the corner (endTrims), P_A falls on a held edge of A's chain and splits
// it. Where the flat end runs past the chain (endPastCorner), remA stops short of the far vertex W that G's loop holds:
// the cap's bottom runs along the chain to W and on to P_A, which lies past G's held facets and splits none. It
// returns the cap's range of w.out. Every check only refuses.
func (w *work) perpCapFacets(a sphereArc, i int, g faceLoops, chainA, remA []int, kind planeEndKind, endIDs, chainB,
	remB []int) ([2]int, error) {
	pe := a.perp[i]
	slack := a.slack()
	v0 := a.ends[i].v
	m := len(endIDs) - 1
	pa, pB := endIDs[0], endIDs[m]
	x := func(id int) float64 { return a.perpChart(i, w.verts[id]).u }
	z := func(id int) float64 { return a.height(w.verts[id]) }
	folds := fmt.Errorf("%w: the cap on a cylinder end face folds", decaderr.ErrUnsupported)
	noCol := fmt.Errorf("%w: a cap column falls on a vertex of the end face's top edge", decaderr.ErrUnsupported)
	past := kind == endPastCorner
	if len(chainA) <= len(remA) || len(chainB) <= len(remB) {
		return [2]int{}, noCol
	}

	// The bottom chain's held part and the chain edge P_A falls on. A past-corner end holds the chain up to its far
	// vertex W, which G's loop holds, and ends on P_A beyond it: W is the chain's vertex after the removed ones.
	base := append([]int{v0}, remA...)
	if past {
		base = append(base, chainA[len(remA)])
	}
	seqA := slices.Clone(base)
	if !past {
		seqA = append(seqA, chainA[len(remA)])
	}
	for k := 1; k < len(seqA); k++ {
		if !(x(seqA[k]) > x(seqA[k-1])) {
			return [2]int{}, noCol
		}
	}
	if past && !(x(pa) > x(seqA[len(seqA)-1])) {
		return [2]int{}, noCol
	}
	// The sphere's chain up to the edge the wall's cut crossed, by height.
	seqB := append([]int{v0}, remB...)
	seqB = append(seqB, chainB[len(remB)])
	for k := 1; k < len(seqB); k++ {
		if !(z(seqB[k]) > z(seqB[k-1])) {
			return [2]int{}, noCol
		}
	}
	zs := make([]float64, m+1)
	for j, id := range endIDs {
		zs[j] = z(id)
		if j > 0 && !(zs[j] > zs[j-1]) {
			return [2]int{}, folds
		}
	}
	if !(z(seqB[len(seqB)-1]) > zs[m]) {
		return [2]int{}, noCol
	}

	// Row end j gets a point on the sphere's chain beneath it at its height, unless a held vertex of the chain
	// lies within a quarter of the gap to its neighbouring rows' heights.
	var fresh []int
	for j := 1; j < m; j++ {
		gap := min(zs[j]-zs[j-1], zs[j+1]-zs[j])
		serves := false
		for _, v := range remB {
			serves = serves || math.Abs(z(v)-zs[j]) <= gap/4
		}
		if serves {
			continue
		}
		k := 0
		for ; k+2 < len(seqB); k++ {
			if zs[j] < z(seqB[k+1]) {
				break
			}
		}
		p0, p1 := w.verts[seqB[k]], w.verts[seqB[k+1]]
		t := (zs[j] - z(seqB[k])) / (z(seqB[k+1]) - z(seqB[k]))
		hits := w.chainFacets(g, seqB[k], seqB[k+1])
		if len(hits) != 1 {
			return [2]int{}, fmt.Errorf("%w: an edge of the end face's top boundary does not border one facet",
				decaderr.ErrUnsupported)
		}
		fresh = append(fresh, w.vertex(p0.Add(p1.Sub(p0).Scale(t)), proofbound.AbsSumUpper(w.facetBound(w.fp.Tris[hits[0]]), slack)))
	}

	// Each held facet that keeps a chain edge with new points is fanned from its apex through them.
	type edgeKey struct {
		onA bool
		k   int
	}
	edges := map[edgeKey]*splitEdge{}
	add := func(onA bool, seq []int, k, id int) {
		key := edgeKey{onA, k}
		if edges[key] == nil {
			edges[key] = &splitEdge{u: seq[k], v: seq[k+1]}
		}
		edges[key].pts = append(edges[key].pts, id)
	}
	if !past {
		xp := x(pa)
		k := 0
		for ; k+1 < len(seqA); k++ {
			if x(seqA[k]) < xp && xp < x(seqA[k+1]) {
				break
			}
		}
		if k+1 >= len(seqA) {
			return [2]int{}, noCol
		}
		add(true, seqA, k, pa)
	}
	for _, id := range append(slices.Clone(fresh), pB) {
		zp := z(id)
		k := 0
		for ; k+1 < len(seqB); k++ {
			if z(seqB[k]) < zp && zp < z(seqB[k+1]) {
				break
			}
		}
		if k+1 >= len(seqB) {
			return [2]int{}, noCol
		}
		add(false, seqB, k, id)
	}
	split := map[int]bool{}
	for _, key := range slices.SortedFunc(maps.Keys(edges), func(p, q edgeKey) int {
		if p.onA != q.onA {
			if p.onA {
				return -1
			}
			return 1
		}
		return p.k - q.k
	}) {
		e := edges[key]
		hits := w.chainFacets(g, e.u, e.v)
		if len(hits) != 1 || split[hits[0]] {
			return [2]int{}, fmt.Errorf("%w: an edge of the end face's top boundary does not border one facet",
				decaderr.ErrUnsupported)
		}
		split[hits[0]] = true
		if err := a.splitChainEdge(w, g, hits[0], e, slack); err != nil {
			return [2]int{}, err
		}
	}
	capFrom := len(w.out)

	// The cap: the right chain from V along A's chain to P_A and up the rows' ends to pB, and the left chain from V
	// up the sphere's chain to pB.
	right := append(slices.Clone(base), pa)
	right = append(right, endIDs[1:]...)
	left := append([]int{v0}, remB...)
	left = append(left, fresh...)
	left = append(left, pB)
	slices.SortFunc(left[1:len(left)-1], func(p, q int) int { return cmpFloat(z(p), z(q)) })
	K, L := len(right)-1, len(left)-1
	if K < 2 || L < 1 {
		return [2]int{}, folds
	}
	// R's bottom vertices count as height 0 and go first.
	keyR := func(k int) float64 {
		if k < len(base)+1 {
			return 0
		}
		return z(right[k])
	}
	pt := func(id int) pt2 { return a.perpChart(i, w.verts[id]) }
	var ps []pt2
	var loop []int
	for _, id := range right {
		ps, loop = append(ps, pt(id)), append(loop, len(loop))
	}
	for k := L - 1; k >= 1; k-- {
		ps, loop = append(ps, pt(left[k])), append(loop, len(loop))
	}
	sgn := 1.0
	if signedArea2(ps, loop) < 0 {
		sgn = -1
	}
	positive := func(p, q, r int) bool {
		a2, b2, c2 := pt(p), pt(q), pt(r)
		scale := 0.0
		for _, s := range []pt2{a2, b2, c2} {
			scale = max(scale, math.Abs(s.u), math.Abs(s.w))
		}
		area := ((b2.u-a2.u)*(c2.w-a2.w) - (b2.w-a2.w)*(c2.u-a2.u)) * sgn
		return area > 32*ulp*scale*scale
	}
	tris := [][3]int{{v0, right[1], left[1]}}
	if L == 1 {
		return [2]int{}, folds
	}
	if !positive(tris[0][0], tris[0][1], tris[0][2]) {
		return [2]int{}, folds
	}
	bi, ti := 1, 1
	for bi < K-1 || ti < L-1 {
		type move struct {
			tri  [3]int
			isB  bool
			able bool
		}
		mb := move{[3]int{right[bi], right[min(bi+1, K)], left[ti]}, true, bi < K-1}
		mt := move{[3]int{right[bi], left[min(ti+1, L)], left[ti]}, false, ti < L-1}
		order := []move{mb, mt}
		if mb.able && mt.able && !(keyR(bi+1) < z(left[ti+1])) {
			order = []move{mt, mb}
		}
		took := false
		for _, mv := range order {
			if !mv.able || !positive(mv.tri[0], mv.tri[1], mv.tri[2]) {
				continue
			}
			tris = append(tris, mv.tri)
			if mv.isB {
				bi++
			} else {
				ti++
			}
			took = true
			break
		}
		if !took {
			return [2]int{}, folds
		}
	}
	last := [3]int{right[K-1], pB, left[L-1]}
	if !positive(last[0], last[1], last[2]) {
		return [2]int{}, folds
	}
	tris = append(tris, last)

	// The cap's loop is simple in the chart, from P_A round to V and back along the bottom.
	poly := make([]pt2, 0, len(right)+len(left))
	poly = append(poly, pt(pa))
	for _, id := range endIDs[1:] {
		poly = append(poly, pt(id))
	}
	for k := L - 1; k >= 1; k-- {
		poly = append(poly, pt(left[k]))
	}
	poly = append(poly, pt(v0))
	for k := range slices.Backward(poly) {
		poly[k] = pt2{poly[k].u - poly[0].u, poly[k].w - poly[0].w}
	}
	if err := capSimple2(poly, m); err != nil {
		return [2]int{}, err
	}

	// Each triangle is wound to G's outward normal at its centroid, and charged: a triangle's points lie within the
	// largest corner bound of the true points of G, and the plane triangle lies within r_G·Δψ²/2 of the cylinder
	// over the true angles' span Δψ, widened by the angle G's tilt moves a point of distance x along its axis.
	before := slices.Clone(w.beta)
	charge := func(t [3]int) {
		va, vb, vc := w.verts[t[0]], w.verts[t[1]], w.verts[t[2]]
		beta, hi, xMax := 0.0, t[0], 0.0
		psi := [3]float64{}
		for k, v := range t {
			if before[v] > beta {
				beta, hi = before[v], v
			}
			psi[k] = wrapPi(a.angleAboutPerp(i, w.verts[v]) - a.angleAboutPerp(i, w.verts[t[0]]))
			xMax = max(xMax, math.Abs(pt(v).u))
		}
		span := max(psi[0], psi[1], psi[2]) - min(psi[0], psi[1], psi[2])
		dpsi := proofbound.AbsSumUpper(span, 2*math.Asin(math.Min(1, beta/pe.rG)),
			proofbound.DivUpper(proofbound.ProductUpper(2*pe.eps, proofbound.AbsSumUpper(xMax, pe.rG)), pe.rG))
		d := proofbound.AbsSumUpper(beta, proofbound.ProductUpper(pe.rG/2, proofbound.ProductUpper(dpsi, dpsi)), slack)
		w.beta[hi] = max(w.beta[hi], d)
		w.capHeld = proofbound.AbsSumUpper(w.capHeld, vb.Sub(va).Cross(vc.Sub(va)).Len()/2)
	}
	// The chart (x, z) maps to G by ∂p/∂x = d and ∂p/∂z = n + h′·e, so it winds with G's outward normal where
	// d × (n + h′·e) points along it. The 3D cross product of a triangle is not read: the cap is thinner than the held
	// mesh's bounds, which can turn a sliver the wrong way. Every triangle has the polygon's sense in the chart.
	nG, _ := a.outwardPerp(i, a.ends[i].exact).Normalize()
	hand := pe.d.Cross(a.n.Add(pe.e.Scale(pe.hPrime(0)))).Dot(nG)
	flip := sgn*hand < 0
	for _, t := range tris {
		if flip {
			t[1], t[2] = t[2], t[1]
		}
		charge(t)
		w.emit(t, g.group)
	}
	for _, t := range w.out[capFrom:] {
		w.capEps = max(w.capEps, w.beta[t[0]], w.beta[t[1]], w.beta[t[2]])
	}
	return [2]int{capFrom, len(w.out)}, nil
}

// chainFacets are the facets of g that keep the edge between held vertices u and v.
func (w *work) chainFacets(g faceLoops, u, v int) []int {
	var hits []int
	for _, f := range g.facets {
		if t := w.fp.Tris[f]; slices.Contains(t[:], u) && slices.Contains(t[:], v) {
			hits = append(hits, f)
		}
	}
	return hits
}

// perpCapArea is the exact area of the cap cylinder end i gains: ∫_0^{zB} |T_e(z) − T_s(z)|·k(z) dz, with
// T_e = √(ρ_e(z)² − h(z)²) the end curve's and T_s = √(ρ_s(z)² − h(z)²) the sphere's distance along G's axis from
// the foot of the row's plane, and k(z) = R_G/√(R_G² − (z − z_G)²) the area element on G per unit of z and T. The
// curves meet only at the sphere's setback circle, so T_e − T_s keeps one sign, read at z = zB/2. It returns the
// charge that covers the quadrature and evaluation error (D6, "Variation-bounded areas"). ρ_e turns at z = r, ρ_s
// at zS, h and k at z_G, so the pieces split there: on a piece every factor is monotone and a piece's variation
// comes from its end values.
func (a sphereArc) perpCapArea(i int, sec meridian) (float64, float64, error) {
	p := a.perp[i]
	r, zB, kappa := sec.r, sec.zB, a.kappa
	rs, zS := a.sphereRadius, a.height(a.sphere)
	rhoE := func(z float64) float64 { return sec.rhoC - kappa*math.Sqrt(z*(2*r-z)) }
	rhoS := func(z float64) float64 { return math.Sqrt((rs - (z - zS)) * (rs + (z - zS))) }
	chord := func(rho, h float64) float64 { return math.Sqrt((rho - math.Abs(h)) * (rho + math.Abs(h))) }
	kOf := func(z float64) float64 { dz := z - p.zG; return p.rG / math.Sqrt((p.rG-dz)*(p.rG+dz)) }
	diff := func(z float64) float64 { h := p.hOf(z); return chord(rhoE(z), h) - chord(rhoS(z), h) }
	sgn := 1.0
	if diff(zB/2) < 0 {
		sgn = -1
	}
	evalRho := proofbound.ProductUpper(16*ulp, proofbound.AbsSumUpper(math.Abs(sec.rhoC), 2*r, rs))
	dzMax := math.Max(math.Abs(p.zG), math.Abs(zB-p.zG))
	hErr := p.hErr(dzMax)
	breaks := pieceBreaks(0, zB, r, p.zG, zS)
	total, charge := 0.0, 0.0
	for k := range len(breaks) - 1 {
		z0, z1 := breaks[k], breaks[k+1]
		h0, h1 := p.hOf(z0), p.hOf(z1)
		hmax := math.Max(math.Abs(h0), math.Abs(h1))
		dh := math.Abs(h1 - h0)
		// tvRoot bounds the variation of √(ρ² − h²) for ρ monotone between ρ0 and ρ1: TV(u) ≤ |Δρ²| + 2·|h|max·TV(h)
		// and TV(√u) ≤ TV(u)/(2·√u_lo).
		tvRoot := func(rho0, rho1 float64) (float64, float64, bool) {
			rlo, rhi := math.Min(rho0, rho1), math.Max(rho0, rho1)
			ulo := (rlo - hmax) * (rlo + hmax)
			if !(ulo > 0) {
				return 0, 0, false
			}
			tvu := proofbound.AbsSumUpper(rhi*rhi-rlo*rlo, 2*hmax*dh)
			return proofbound.DivUpper(tvu, 2*math.Sqrt(ulo)), math.Sqrt(ulo), true
		}
		tve, tlo, ok1 := tvRoot(rhoE(z0), rhoE(z1))
		tvs, tlos, ok2 := tvRoot(rhoS(z0), rhoS(z1))
		if !ok1 || !ok2 {
			return 0, 0, errAreaNotFinite()
		}
		k0, k1 := kOf(z0), kOf(z1)
		supK := math.Max(k0, k1)
		tvd := proofbound.AbsSumUpper(tve, tvs)
		supD := proofbound.AbsSumUpper(math.Abs(diff(z0)), tvd)
		tv := proofbound.AbsSumUpper(proofbound.ProductUpper(tvd, supK), proofbound.ProductUpper(math.Abs(k1-k0), supD))
		f := func(z float64) float64 { return sgn * diff(z) * kOf(z) }
		v, c := bracketIntegralTV([]tvTerm{{f: f, tv: tv, max: proofbound.ProductUpper(supK, supD)}}, z0, z1, bracketSteps)
		total += v
		// The computed T's read ρ and h, each within its rounding, divided by T (≥ √u_lo); k reads (z − z_G) and a
		// root, a relative error that grows as the root falls.
		dT := proofbound.AbsSumUpper(
			proofbound.DivUpper(proofbound.AbsSumUpper(proofbound.ProductUpper(math.Max(rhoE(z0), rhoE(z1)), evalRho),
				proofbound.ProductUpper(hmax, hErr)), tlo),
			proofbound.DivUpper(proofbound.AbsSumUpper(proofbound.ProductUpper(math.Max(rhoS(z0), rhoS(z1)), evalRho),
				proofbound.ProductUpper(hmax, hErr)), tlos), 16*ulp*math.Max(math.Abs(sec.rhoC), rs))
		dK := proofbound.ProductUpper(16*ulp, proofbound.ProductUpper(supK, 1+supK*supK))
		ferr := proofbound.AbsSumUpper(proofbound.ProductUpper(dT, supK), proofbound.ProductUpper(dK, supD))
		charge = proofbound.AbsSumUpper(charge, c, proofbound.ProductUpper(2*(z1-z0), ferr))
	}
	if math.IsNaN(total) || math.IsInf(total, 0) || math.IsInf(charge, 0) {
		return 0, 0, errAreaNotFinite()
	}
	return total, charge, nil
}
