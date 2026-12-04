package retainedblend

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/spherepipe"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// The reach gate of a sphere chain (agent-docs/modify-design.md Part E §4.11, "Reach and bounds", D6.6).

// checkReach builds one box per station cell, holding the cell's strip vertices grown by eps, its window corners
// and cut vertices on every face and the held edge's vertices nearest it, and refuses when a facet of a face other
// than the base, the walls and the end planes, or a boundary segment of the base, a wall or an end plane outside the
// replaced runs, meets a box grown by its own bound plus slack (D6.6, D7 row 22). Exempt are a seam's segment from
// the replaced run to beyond its corner, an end circle's segment from the replaced arc to beyond Q_end, and the
// segments on an end's generator G ∩ wall beyond V_e. An open end's last cell also holds the cap: the wall's cut
// vertices on G ∩ wall and Q_end. At an open end of a chain of two or more members, a facet or segment that meets
// a box is also exempt when every vertex lies past G's record plane by more than D plus its bound plus slack
// (pastEnds): it then stays clear of the change. At an open end a boundary segment on the end circle's run past
// the replaced arc is exempt too (endRun, "Reach and bounds"), and so is a facet or segment of a foreign face whose
// exact torus tag lies past D and inside the base sphere's open ball (torusPastClear).
func (r *chainRewrite) checkReach(plan *chainWindows, eps float64) error {
	ch := r.ch
	var boxes []facetBox
	grow := func(b facetBox, d float64) facetBox {
		v := r3.Vec{X: d, Y: d, Z: d}
		return facetBox{lo: b.lo.Sub(v), hi: b.hi.Add(v)}
	}
	point := func(p r3.Vec) facetBox { return facetBox{lo: p, hi: p} }
	ringIn := func(ring []ringPt, lo, hi float64, b facetBox) facetBox {
		for _, p := range ring {
			if p.ang >= lo && p.ang <= hi {
				b = b.join(point(r.verts[p.idx]))
			}
		}
		return b
	}
	cells := len(plan.stations)
	if !ch.closed {
		cells--
	}
	for g := range cells {
		st := plan.stations[g]
		s := r.strips[st.k]
		b := point(r.verts[s.grid[st.i][0]])
		for _, col := range [][]int{s.grid[st.i], s.grid[st.i+1]} {
			for _, v := range col {
				b = b.join(point(r.verts[v]))
			}
		}
		b = grow(b, eps)
		base := plan.base
		b = b.join(point(base.corners[g])).join(point(base.corners[(g+1)%len(base.corners)]))
		b = ringIn(plan.baseRing, float64(g), float64(g+1), b)
		if win := plan.walls[st.k]; win != nil {
			off := plan.wallOff[st.k]
			b = b.join(point(win.corners[st.i+off])).join(point(win.corners[st.i+1+off]))
			b = ringIn(plan.wallRings[st.k], float64(st.i), float64(st.i+1), b)
		}
		for i, ec := range plan.ends {
			if ec == nil || (i == 0 && g != 0) || (i == 1 && g != cells-1) {
				continue
			}
			b = b.join(point(r.verts[ec.baseCorner])).join(point(r.verts[ch.ends[i].held]))
			for _, v := range ec.capSide {
				b = b.join(point(r.verts[v]))
			}
			if win := plan.walls[ec.k]; win != nil {
				for _, v := range win.closing {
					b = b.join(point(r.verts[v]))
				}
			}
		}
		boxes = append(boxes, b)
	}
	// The held edge's vertices, removed with the base's and the walls' facets beside them, join the box of the
	// cell nearest each.
	for k := range ch.members {
		for _, v := range r.oldHeld(k) {
			p := r.verts[v]
			best, at := math.Inf(1), 0
			for g := range cells {
				st := plan.stations[g]
				if d := r.verts[r.strips[st.k].grid[st.i][0]].Sub(p).Len(); d < best {
					best, at = d, g
				}
			}
			boxes[at] = boxes[at].join(grow(point(p), proofbound.AbsSumUpper(r.beta[v], r.slack)))
		}
	}
	// A bridged corner's cap, deleted whole, lies in its bridge box (D4.5).
	boxes = append(boxes, r.bridgeBoxes()...)
	grid := newBoxGrid(boxes)
	var near []int
	meets := func(b facetBox) bool {
		near = grid.near(b, near[:0])
		for _, i := range near {
			if b.meets(boxes[i]) {
				return true
			}
		}
		return false
	}
	own := map[int]bool{r.faceIndex[ch.base]: true}
	for fi := range plan.wallFaces {
		own[fi] = true
	}
	for fi := range plan.endFaces {
		own[fi] = true
	}
	caps := r.capFaces()
	// pastEnds reads the ends once, at the first box hit.
	var past [2]*pastEnd
	pastRead := false
	exemptPast := func(pts []r3.Vec, margin float64) bool {
		if !pastRead {
			past, pastRead = r.pastEnds(plan, boxes), true
		}
		return past[0].exempts(pts, margin) || past[1].exempts(pts, margin)
	}
	// lineChain reports whether the chain is in Lemma BB's class: every member a plane or cylinder wall, none
	// bridged, every seam a line seam of zero gap, none bridged.
	lineChain := func() bool {
		for _, m := range ch.members {
			if m.bridge != nil || (m.spec.Kind != spherepipe.PlaneWall && m.spec.Kind != spherepipe.CylinderWall) {
				return false
			}
		}
		for _, sm := range ch.seams {
			if sm.kind != seamLine || sm.gap != 0 || sm.bridge {
				return false
			}
		}
		return true
	}
	// faceClear reports whether face fi's true surface misses the change at open end i (torusPastClear), cached per
	// end and face.
	var byIndex map[int]*topo.Face
	clearCache := map[[2]int]bool{}
	faceClear := func(i, fi int) bool {
		key := [2]int{i, fi}
		if v, ok := clearCache[key]; ok {
			return v
		}
		if byIndex == nil {
			byIndex = map[int]*topo.Face{}
			for f, x := range r.faceIndex {
				byIndex[x] = f
			}
		}
		res := false
		f, pe := byIndex[fi], past[i]
		if pe != nil && f != nil && f.RetainedTag && f.TagDeparture == 0 && tagIsRecord(f) && lineChain() {
			if t, isTorus := f.Surface.(surfacegeom.Torus); isTorus {
				major, errMajor := t.Major.In(units.Millimeter)
				minor, errMinor := t.Minor.In(units.Millimeter)
				res = errMajor == nil && errMinor == nil && torusPastClear(t.Center, t.Axis, major, minor, pe.n, pe.o,
					pe.reachL(r.slack), ch.sphere.Centre, ch.sphere.Radius)
			}
		}
		clearCache[key] = res
		return res
	}
	// clearPast reports whether every point lies exactly past some open end's D and face fi is clear there.
	clearPast := func(fi int, pts []r3.Vec) bool {
		if !pastRead {
			past, pastRead = r.pastEnds(plan, boxes), true
		}
		for i := range past {
			if past[i].beyondD(pts) && faceClear(i, fi) {
				return true
			}
		}
		return false
	}
	// foreignOf names the one face that is neither own nor a cap whose facets have the edge (a, b). It reads the
	// edges at its first call; an edge two such faces share has no single face.
	var edgeFace map[undirected]int
	foreignOf := func(a, b int) (int, bool) {
		if edgeFace == nil {
			edgeFace = map[undirected]int{}
			for t, tri := range r.fp.Tris {
				fi := r.fp.FaceOf[t]
				if own[fi] || caps[fi] {
					continue
				}
				for j := range 3 {
					k := edgeKey(tri[j], tri[(j+1)%3])
					if old, seen := edgeFace[k]; seen && old != fi {
						edgeFace[k] = -1
					} else {
						edgeFace[k] = fi
					}
				}
			}
		}
		fi, ok := edgeFace[edgeKey(a, b)]
		return fi, ok && fi >= 0
	}
	for t, tri := range r.fp.Tris {
		if own[r.fp.FaceOf[t]] || caps[r.fp.FaceOf[t]] {
			continue
		}
		margin := proofbound.AbsSumUpper(r.facetBound(tri), r.slack)
		if !meets(grow(boxOf(r.verts, tri), margin)) {
			continue
		}
		pts := []r3.Vec{r.verts[tri[0]], r.verts[tri[1]], r.verts[tri[2]]}
		if exemptPast(pts, margin) || clearPast(r.fp.FaceOf[t], pts) {
			continue
		}
		return errReach()
	}
	tol := func(v int) float64 { return proofbound.AbsSumUpper(r.beta[v], r.slack) }
	// onSeam reports whether v lies on junction k's seam line, and where along it from the corner Q_J: positive
	// beyond the corner, away from the edge.
	onSeam := func(v, k int) (float64, bool) {
		seam := ch.seams[k]
		e, q := r.verts[seam.vertex], r.verts[plan.corners[k]]
		if seam.kind == seamCircle {
			// A circle seam is read along its arc, from E_J.
			if !onCircleSeam(seam, r.verts[v], tol(v)) {
				return 0, false
			}
			along := seamArcPos(seam, e, q)
			return (seamArcPos(seam, e, r.verts[v]) - along) * math.Copysign(1, along), true
		}
		if distToLine(r.verts[v], seam.g0, seam.dir) > tol(v) {
			return 0, false
		}
		along := q.Sub(e).Dot(seam.dir)
		return (r.verts[v].Sub(e).Dot(seam.dir) - along) * math.Copysign(1, along), true
	}
	// exempt reports a held segment that runs on from a replaced run along its own line or arc (D6.6): a seam's
	// past its corner Q_J, which the window clip splits there; an end circle's from its replaced arc past Q_end,
	// which the base's clip splits there and the end plane's rebuild takes; and an end's generator G ∩ wall beyond
	// V_e, which the end plane and the wall past it keep. The run of end-circle segments beyond the first one is
	// not read here: it needs the base's loops, so onRun reads it at the first segment that would refuse (endRun,
	// "Reach and bounds"). Nor is an edge of a foreign torus face past G that misses the change (Rule D): foreignOf
	// and clearPast read it at that point.
	exempt := func(a, b int) bool {
		for k := range ch.joins {
			sa, oka := onSeam(a, k)
			sb, okb := onSeam(b, k)
			if oka && okb && ((plan.replaced[a] && sb > 0) || (plan.replaced[b] && sa > 0)) {
				return true
			}
		}
		for i, end := range ch.ends {
			if end == nil {
				continue
			}
			ec := plan.ends[i]
			n, _ := end.plane.Normal.Normalize()
			onPlane := func(v int) bool { return math.Abs(n.Dot(r.verts[v].Sub(end.plane.Origin))) <= tol(v) }
			onSphere := func(v int) bool {
				return math.Abs(r.verts[v].Sub(ch.sphere.Centre).Len()-ch.sphere.Radius) <= tol(v)
			}
			if onPlane(a) && onPlane(b) && onSphere(a) && onSphere(b) && (plan.replaced[a] != plan.replaced[b]) {
				return true
			}
			onLine := func(v int) bool { return v == end.held || ec.onLine[v] }
			if onLine(a) && onLine(b) {
				return true
			}
		}
		return false
	}
	// onRun reports a base boundary segment on an end circle's run (endRun). It reads the base's loops and both
	// runs at the first call.
	var runs [2]map[undirected]bool
	runsRead := false
	onRun := func(a, b int) bool {
		if !runsRead {
			runsRead = true
			if loops, err := boundaryLoops(r.fp.Tris, facetsOfFace(r.fp.FaceOf, r.faceIndex[ch.base])); err == nil {
				for i := range runs {
					runs[i] = r.endRun(plan, i, loops)
				}
			}
		}
		k := edgeKey(a, b)
		return runs[0][k] || runs[1][k]
	}
	for fi := range own {
		loops, err := boundaryLoops(r.fp.Tris, facetsOfFace(r.fp.FaceOf, fi))
		if err != nil {
			return err
		}
		for _, loop := range loops {
			for i, a := range loop {
				b := loop[(i+1)%len(loop)]
				if (plan.replaced[a] && plan.replaced[b]) || exempt(a, b) {
					continue
				}
				bx := boxOf(r.verts, [3]int{a, b, b})
				margin := proofbound.AbsSumUpper(max(r.beta[a], r.beta[b]), r.slack)
				if !meets(grow(bx, margin)) {
					continue
				}
				pts := []r3.Vec{r.verts[a], r.verts[b]}
				if exemptPast(pts, margin) || onRun(a, b) {
					continue
				}
				if f2, ok := foreignOf(a, b); ok && clearPast(f2, pts) {
					continue
				}
				return errReach()
			}
		}
	}
	return nil
}

// endRun is open end i's run of the end circle past its replaced arc (agent-docs/modify-design.md Part E §4.11,
// "Reach and bounds"): the base boundary edges from the first vertex after the arc on, each an edge of a facet of
// G, neither vertex replaced, not split by the base window's clip, both vertices strictly past the plane through
// Q_end normal to Q_end − V_e (an exact sign). It is nil when the end is closed or the walk is ambiguous.
//
// The base's clip keeps such an edge whole and G's rebuild keeps it, so it borders only the base and G on both
// sides of the rewrite, and Claim F′ already bounds both surfaces. The guard and the stops only withhold: the
// guard confines the walk to the arc of the end circle from Q_end to the point opposite V_e, so the walk cannot
// wrap back to the chain, and its float normal cannot admit anything.
func (r *chainRewrite) endRun(plan *chainWindows, i int, baseLoops [][]int) map[undirected]bool {
	ch := r.ch
	end, ec := ch.ends[i], plan.ends[i]
	if end == nil || ec == nil || plan.base == nil {
		return nil
	}
	gi, ok := r.faceIndex[end.g]
	if !ok {
		return nil
	}
	gEdges := map[undirected]bool{}
	for _, t := range facetsOfFace(r.fp.FaceOf, gi) {
		tri := r.fp.Tris[t]
		for j := range 3 {
			gEdges[edgeKey(tri[j], tri[(j+1)%3])] = true
		}
	}
	q := r.verts[ec.baseCorner]
	m := q.Sub(r.verts[end.held])
	past := func(v int) bool { return pastPlane(m, q, r.verts[v]).Sign() > 0 }
	run := map[undirected]bool{}
	for _, loop := range baseLoops {
		at := slices.Index(loop, end.held)
		if at < 0 {
			continue
		}
		n := len(loop)
		idx := func(j int) int { return loop[((j%n)+n)%n] }
		// The walk leaves V_e toward the replaced arc, or toward its unreplaced neighbour when the arc is empty.
		step := 0
		for _, s := range []int{1, -1} {
			nb := idx(at + s)
			if (len(ec.arc) > 0 && nb == ec.arc[0]) || (len(ec.arc) == 0 && !plan.replaced[nb]) {
				if step != 0 {
					return nil
				}
				step = s
			}
		}
		if step == 0 {
			return nil
		}
		for j, v := range ec.arc {
			if idx(at+step*(j+1)) != v {
				return nil
			}
		}
		w := at + step*(1+len(ec.arc))
		for j := 0; j+1 < n; j++ {
			a, b := idx(w+step*j), idx(w+step*(j+1))
			key := edgeKey(a, b)
			if plan.replaced[a] || plan.replaced[b] || !gEdges[key] || plan.base.crossed[key] || !past(a) || !past(b) {
				break
			}
			run[key] = true
		}
		return run
	}
	return run
}

// pastEnd is open end i's reading for the exemption past its plane: G's record plane (n = recN, o = recO) and D_i,
// in units of s(x) = n·(x − o), that is |recN| times a Euclidean distance.
type pastEnd struct {
	n, o  r3.Vec
	delta proofarith.Dyadic
}

// clearsPast reports whether every point p lies more than margin (a Euclidean distance) past the level set
// n·(x − o) = delta: s = pastPlane(n, o, p) − delta > 0 and s² > margin²·(n·n), all in exact dyadic arithmetic. A
// margin DyOf cannot represent answers false.
func clearsPast(n, o r3.Vec, delta proofarith.Dyadic, pts []r3.Vec, margin float64) bool {
	m, ok := proofarith.DyOf(margin)
	if !ok {
		return false
	}
	lim := proofarith.DyMul(proofarith.DyMul(m, m), proofarith.DvDot(proofarith.DyVec(n), proofarith.DyVec(n)))
	for _, p := range pts {
		s := proofarith.DySubScalar(pastPlane(n, o, p), delta)
		if s.Sign() <= 0 || proofarith.DyCmp(proofarith.DyMul(s, s), lim) <= 0 {
			return false
		}
	}
	return true
}

// torusPastClear reports whether the torus (centre c, axis axis, major and minor radii) has its part with
// n̂·(x − o) ≤ l strictly inside the open ball (S, R), n̂ = n/|n|, proven with outward-rounded enclosures. The
// axis must be exactly parallel to n. A band with no points is clear.
//
// A torus point is c + (major + minor·cos φ)·u + minor·sin φ·n̂ with u ⊥ n̂ a unit vector, since the axis is
// parallel to n. Its level is t = h + minor·sin φ, h = n̂·(c − o). In the band t ≤ l gives sin φ ≤ −σ with
// σ = (h − l)/minor. When σ > 1 the band is empty. When σ > 0, |cos φ| ≤ √(1 − σ²) ≤ κ. So the point's distance
// from the axis is at most ρ = major + minor·κ, its axial level lies in [h − minor, l], and its offset from S
// splits into an axial part and a radial part of at most ρ + |w|, w = (S − c) off the axis. The parts are
// orthogonal, so |x − S|² ≤ |ax|² + (ρ + |w|)².
func torusPastClear(c, axis r3.Vec, major, minor float64, n, o r3.Vec, l float64, S r3.Vec, R float64) bool {
	if !(major > 0) || !(minor > 0) || !(l >= 0) || !(R > 0) || math.IsInf(major, 0) || math.IsInf(minor, 0) ||
		math.IsInf(l, 0) || math.IsInf(R, 0) || !proofbound.FiniteVec(c) || !proofbound.FiniteVec(axis) ||
		!proofbound.FiniteVec(n) || !proofbound.FiniteVec(o) || !proofbound.FiniteVec(S) {
		return false
	}
	da := proofarith.DyVec(axis)
	if proofarith.DvIsZero(da) || !proofarith.DvIsZero(proofarith.DvCross(da, proofarith.DyVec(n))) {
		return false
	}
	nv, ok := ivecOf(n).unit()
	if !ok {
		return false
	}
	h := ivDot(nv, ivecOf(c).sub(ivecOf(o)))
	rt := intervaljet.Point(minor)
	sig, ok := h.Sub(intervaljet.Point(l)).Div(rt)
	if !ok || !sig.FiniteOrdered() {
		return false
	}
	if sig.Lo > 1 {
		return true
	}
	kappa := 1.0
	if sig.Lo > 0 {
		k2 := intervaljet.Point(1).Sub(intervaljet.Point(sig.Lo).Sq())
		kappa = min(1, intervaljet.Up(math.Sqrt(max(0, k2.Hi))))
	}
	rho := intervaljet.Point(major).Add(rt.Mul(intervaljet.Point(kappa)))
	w, ok := ivecOf(S).sub(ivecOf(c)).offAxis(nv)
	if !ok {
		return false
	}
	aS := ivDot(nv, ivecOf(S).sub(ivecOf(o)))
	ax := intervaljet.Interval{Lo: min(h.Sub(rt).Lo, l), Hi: l}.Sub(aS)
	m2 := intervaljet.Point(ax.Abs()).Sq().Add(rho.Add(w).Sq())
	return m2.Hi < intervaljet.Point(R).Sq().Lo
}

// reachL is D/|n| + slack rounded up: the largest s/|n| of the change at this end (Claim F′), D ≥ 0.
func (e *pastEnd) reachL(slack float64) float64 {
	nn := proofarith.DvDot(proofarith.DyVec(e.n), proofarith.DyVec(e.n))
	return proofbound.AbsSumUpper(proofbound.DivUpper(proofarith.DyFloatUp(e.delta), proofarith.DySqrtDown(nn)), slack)
}

// beyondD reports whether every point has s − D > 0 exactly, s = n·(p − o). A nil e reports false.
func (e *pastEnd) beyondD(pts []r3.Vec) bool {
	if e == nil {
		return false
	}
	for _, p := range pts {
		if proofarith.DySubScalar(pastPlane(e.n, e.o, p), e.delta).Sign() <= 0 {
			return false
		}
	}
	return true
}

// exempts reports clearsPast(e.n, e.o, e.delta, pts, margin), and false for a nil e.
func (e *pastEnd) exempts(pts []r3.Vec, margin float64) bool {
	return e != nil && clearsPast(e.n, e.o, e.delta, pts, margin)
}

// boxCorners lists b's eight corners.
func boxCorners(b facetBox) [8]r3.Vec {
	var out [8]r3.Vec
	for i := range out {
		c := b.lo
		if i&1 != 0 {
			c.X = b.hi.X
		}
		if i&2 != 0 {
			c.Y = b.hi.Y
		}
		if i&4 != 0 {
			c.Z = b.hi.Z
		}
		out[i] = c
	}
	return out
}

// boxPast returns the largest n·(c − o) over b's corners, exactly: the corner that takes b.hi on each axis where n's
// component is positive and b.lo elsewhere.
func boxPast(n, o r3.Vec, b facetBox) proofarith.Dyadic {
	c := b.lo
	if n.X > 0 {
		c.X = b.hi.X
	}
	if n.Y > 0 {
		c.Y = b.hi.Y
	}
	if n.Z > 0 {
		c.Z = b.hi.Z
	}
	return pastPlane(n, o, c)
}

// circleReach bounds n·(x − o) from above over the whole circle where the plane through oj with normal nj meets
// the sphere (S, R): n·(C − o) + ρ·|n − n̂j·(n̂j·n)|, with n̂j = nj/|nj|, C = S + n̂j·(n̂j·(oj − S)) and
// ρ = √(R² − (n̂j·(oj − S))²), enclosed in intervals and returned exactly as DyOf of the upper float ends, added in
// dyadics. ok is false when nj has no unit enclosure, the plane misses the sphere or a value is not finite.
func circleReach(S r3.Vec, R float64, nj, oj, n, o r3.Vec) (proofarith.Dyadic, bool) {
	nv, ok := ivecOf(nj).unit()
	if !ok {
		return proofarith.Dyadic{}, false
	}
	sv := ivecOf(S)
	d := ivDot(nv, ivecOf(oj).sub(sv))
	rad := intervaljet.Point(R).Sq().Sub(d.Sq())
	if !(rad.Hi >= 0) {
		return proofarith.Dyadic{}, false
	}
	ni := ivecOf(n)
	perp := ni.sub(nv.scale(ivDot(nv, ni)))
	rho := intervaljet.Up(math.Sqrt(rad.Hi))
	slant := intervaljet.Up(math.Sqrt(ivDot(perp, perp).Hi))
	centre := ivDot(ni, sv.add(nv.scale(d)).sub(ivecOf(o)))
	b0, ok0 := proofarith.DyOf(centre.Hi)
	b1, ok1 := proofarith.DyOf(proofbound.ProductUpper(rho, slant))
	if !ok0 || !ok1 {
		return proofarith.Dyadic{}, false
	}
	return proofarith.DyAdd(b0, b1), true
}

// normalGap bounds |nf − n/|n|| from above: n's unit enclosure less nf, its squared length's upper end,
// square-rooted and rounded up. ok is false when n has no unit enclosure.
func normalGap(n, nf r3.Vec) (float64, bool) {
	u, ok := ivecOf(n).unit()
	if !ok {
		return 0, false
	}
	diff := u.sub(ivecOf(nf))
	return intervaljet.Up(math.Sqrt(ivDot(diff, diff).Hi)), true
}

// pastEnds reads both open ends of the chain for the exemption past the end plane (agent-docs/modify-design.md
// Part E §4.11, "Reach and bounds"). boxes are the reach boxes, complete. Entry i is nil when end i is not open,
// when the chain has no junction beside end i's member (a one-member chain), when that junction's seam is not a
// line seam or is bridged, when edgeVertex fails, when a term is not finite or not representable, when the
// junction side check or the normal check fails, or when the base sphere's far pole beyond G_i may lie in a box.
func (r *chainRewrite) pastEnds(plan *chainWindows, boxes []facetBox) [2]*pastEnd {
	ch := r.ch
	n := len(ch.members)
	cells := len(plan.stations)
	if !ch.closed {
		cells--
	}
	var out [2]*pastEnd
	for i, end := range ch.ends {
		if end == nil {
			continue
		}
		// ke is the end member, nb its neighbour and jk the junction between them.
		ke, nb, jk := 0, 1, 0
		if i == 1 {
			ke, nb, jk = n-1, n-2, n-2
		}
		// B_J is the neighbour's cell at the junction: its first cell at end 0, its last at end 1.
		gJ := -1
		for g := range cells {
			if plan.stations[g].k == nb && (gJ < 0 || i == 1) {
				gJ = g
			}
		}
		if gJ < 0 || jk < 0 || jk >= len(ch.seams) || ch.seams[jk].kind != seamLine || ch.seams[jk].bridge {
			continue
		}
		out[i] = r.pastEndAt(plan, boxes, i, ke, jk, gJ, cells)
	}
	return out
}

// pastEndAt reads open end i, whose end member is ke, whose junction with its neighbour is jk and whose neighbour's
// cell at that junction is gJ. It returns nil when the end is not read (pastEnds).
//
// D_i is the larger of 0, δ_mesh and δ_true, in units of s_i(x) = recN·(x − recO). δ_mesh is the largest s_i of any
// point the rewrite builds the changed mesh from. δ_true bounds the true change away from the end member: the
// corners of the other members' cell boxes, the other members' held segments grown by their bounds, the
// junction's base arc and the other open end's circle.
func (r *chainRewrite) pastEndAt(plan *chainWindows, boxes []facetBox, i, ke, jk, gJ, cells int) *pastEnd {
	ch := r.ch
	rn, ro := ch.ends[i].recN, ch.ends[i].recO
	nl := proofbound.DvLenUpper(proofarith.DyVec(rn))
	at := func(p r3.Vec) proofarith.Dyadic { return pastPlane(rn, ro, p) }
	ok := true
	// grown is DyOf(d·|recN|), the reach of a bound d on s_i.
	grown := func(d float64) proofarith.Dyadic {
		g, okG := proofarith.DyOf(proofbound.ProductUpper(d, nl))
		ok = ok && okG
		return g
	}

	// δ_mesh: the largest s_i of any point the rewrite builds the changed mesh from.
	mesh := proofarith.DyZero()
	reads := func(p r3.Vec) { mesh = proofarith.DyMax(mesh, at(p)) }
	for _, s := range r.strips {
		for _, col := range s.grid {
			for _, v := range col {
				reads(r.verts[v])
			}
		}
	}
	for _, win := range append([]*chainWindow{plan.base}, plan.walls...) {
		if win == nil {
			continue
		}
		for _, q := range win.corners {
			reads(q)
		}
		for _, v := range win.readIn {
			reads(r.verts[v])
		}
		for _, v := range win.closing {
			reads(r.verts[v])
		}
	}
	for _, ring := range append([][]ringPt{plan.baseRing}, plan.wallRings...) {
		for _, q := range ring {
			reads(r.verts[q.idx])
		}
	}
	for j, ec := range plan.ends {
		if ec == nil {
			continue
		}
		reads(r.verts[ec.baseCorner])
		reads(r.verts[ch.ends[j].held])
		for _, v := range ec.capSide {
			reads(r.verts[v])
		}
	}
	for k := range ch.members {
		for _, v := range r.oldHeld(k) {
			reads(r.verts[v])
		}
	}

	// δ_true, term (a): the corners of the other members' cell boxes.
	truth := proofarith.MustDyOf(-math.MaxFloat64)
	for g := range cells {
		if plan.stations[g].k != ke {
			truth = proofarith.DyMax(truth, boxPast(rn, ro, boxes[g]))
		}
	}
	// Term (b): per held segment of another member, the larger s_i of its ends plus its larger bound plus slack.
	for k := range ch.members {
		if k == ke {
			continue
		}
		held := r.oldHeld(k)
		for x := 0; x+1 < len(held); x++ {
			a, b := held[x], held[x+1]
			reach := grown(proofbound.AbsSumUpper(max(r.beta[a], r.beta[b]), r.slack))
			truth = proofarith.DyMax(truth, proofarith.DyAdd(proofarith.DyMax(at(r.verts[a]), at(r.verts[b])), reach))
		}
	}
	// Term (c): the junction's base arc E_J → T1_J. s_i(E_J) = s_i(T2_J) ≤ boxPast(B_J) and T1_J lies in B_J, so
	// the arc stays within its sagitta h_J of boxPast(B_J), c_J being a bound of its chord.
	e, rE, okE := r.edgeVertex(jk)
	if !okE {
		return nil
	}
	bJ := boxPast(rn, ro, boxes[gJ])
	chord := 0.0
	for _, c := range boxCorners(boxes[gJ]) {
		chord = max(chord, proofbound.DvLenUpper(proofarith.DvSub(proofarith.DyVec(c), proofarith.DyVec(e))))
	}
	cJ := proofbound.AbsSumUpper(chord, rE)
	hJ := proofbound.DivUpper(proofbound.ProductUpper(cJ, cJ), 4*ch.sphere.Radius)
	truth = proofarith.DyMax(truth, proofarith.DyAdd(bJ, grown(hJ)))
	// Term (d): the other open end's circle G_j ∩ base, whole.
	if j := 1 - i; ch.ends[j] != nil {
		reach, okC := circleReach(ch.sphere.Centre, ch.sphere.Radius, ch.ends[j].recN, ch.ends[j].recO, rn, ro)
		if !okC {
			return nil
		}
		truth = proofarith.DyMax(truth, reach)
	}
	if !ok {
		return nil
	}
	delta := proofarith.DyMax(proofarith.DyZero(), proofarith.DyMax(mesh, truth))

	// The junction side check, through B_J: boxPast(B_J) < −slack·|recN|, exactly.
	lim, okL := proofarith.DyOf(proofbound.ProductUpper(r.slack, nl))
	if !okL || proofarith.DyCmp(bJ, proofarith.DyNeg(lim)) >= 0 {
		return nil
	}
	// The normal check: the float unit normal EndColumn reads differs from recN/|recN| by at most slack over the
	// boxes.
	gap, okN := normalGap(rn, ch.ends[i].plane.Normal)
	if !okN {
		return nil
	}
	reach := 0.0
	for _, b := range boxes {
		for _, c := range boxCorners(b) {
			reach = max(reach, proofbound.DvLenUpper(proofarith.DvSub(proofarith.DyVec(c), proofarith.DyVec(ro))))
		}
	}
	if !(proofbound.ProductUpper(gap, reach) <= r.slack) {
		return nil
	}
	// The pole check: the base sphere's far pole beyond G_i must lie in no box.
	u, okU := ivecOf(rn).unit()
	if !okU {
		return nil
	}
	pole := ivecOf(ch.sphere.Centre).add(u.scale(intervaljet.Point(ch.sphere.Radius)))
	pb := facetBox{
		lo: r3.Vec{X: pole[0].Lo, Y: pole[1].Lo, Z: pole[2].Lo},
		hi: r3.Vec{X: pole[0].Hi, Y: pole[1].Hi, Z: pole[2].Hi},
	}
	if slices.ContainsFunc(boxes, pb.meets) {
		return nil
	}
	return &pastEnd{n: rn, o: ro, delta: delta}
}
