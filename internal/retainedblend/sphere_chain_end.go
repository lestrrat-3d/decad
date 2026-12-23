package retainedblend

import (
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/spherepipe"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// The open ends of a sphere chain (agent-docs/modify-design.md Part E §4.11, "Ends"): a chain whose first or last
// member is a canal ending at a corner V_e where the base, the member's cylinder and an end plane G meet, G
// parallel to the cylinder's axis, the base and G convex at V_e and the cylinder running on past G.

// sphereChainEnd is a read open end of a chain: its corner vertex, the end face G and its plane, the held corner
// vertex and the exact corner, where the generator G ∩ wall meets the base. recN and recO are G's record plane, read
// exactly: recN is the tag frame's normal as stored (not normalised), negated when the face is reversed so that it
// points out of the chain's material, and recO is the frame's origin.
type sphereChainEnd struct {
	vertex     *topo.Vertex
	g          *topo.Face
	plane      spherepipe.Plane
	held       int
	corner     r3.Vec
	recN, recO r3.Vec
}

// pastPlane returns n·(p − o) exactly, in dyadic arithmetic.
func pastPlane(n, o, p r3.Vec) proofarith.Dyadic {
	return proofarith.DvDot(proofarith.DyVec(n), proofarith.DvSub(proofarith.DyVec(p), proofarith.DyVec(o)))
}

// planeDistUpper bounds |n·(p − o)|/|n| from above. It is +Inf when n has no positive length.
func planeDistUpper(n, o, p r3.Vec) float64 {
	nn := proofarith.DvDot(proofarith.DyVec(n), proofarith.DyVec(n))
	return proofbound.DivUpper(proofarith.DyFloatUp(proofarith.DyAbs(pastPlane(n, o, p))), proofarith.DySqrtDown(nn))
}

// errSphereChainEnd is D7 row 15's refusal.
func errSphereChainEnd() error {
	return fmt.Errorf("%w: an end of a sphere chain is built only where a cylinder member's wall continues past a "+
		"convex end plane parallel to its axis", decaderr.ErrUnsupported)
}

// readSphereChainEnd reads the open end at vertex v of member m (D5.1). The corner must be exactly three faces, the
// base, the wall and a retained plane G, both in the body's topology and in the held mesh; the member must be a
// canal whose axis lies in G's direction exactly (n_G·â = 0 in rationals), so that G meets the wall in a generator;
// and, read from the exact lines at the corner each oriented by the face loop's held neighbour, the base and G must
// be convex there and the wall reflex (it runs on past G). The held corner must lie within its bound of the exact
// one, where the generator meets the base.
func readSphereChainEnd(b *topo.Body, fp facetedrecord.Payload, v *topo.Vertex, m chainMember, base *topo.Face,
	sphere spherepipe.Base, faceIndex map[*topo.Face]int, slack float64) (*sphereChainEnd, error) {
	corner := 0
	for _, e := range topobuild.Edges(b) {
		if e.Start == v || e.End == v {
			corner++
		}
	}
	if corner != 3 {
		return nil, fmt.Errorf("%w: an edge end is not a corner of exactly three faces", decaderr.ErrUnsupported)
	}
	held, third, err := cornerOf(v, fp, faceIndex, faceIndex[base], faceIndex[m.wall])
	if err != nil {
		return nil, err
	}
	gp, ok := retainedPlane(third)
	if !ok || gp.delta != 0 || m.spec.Kind != spherepipe.CylinderWall {
		return nil, errSphereChainEnd()
	}
	gw, okG := chainGeometry(third)
	cw, okW := readChainTagMode(m.wall, false)
	if !okG || !okW || gw.n.dot(cw.a).Sign() != 0 {
		return nil, errSphereChainEnd()
	}
	axis, ok := m.spec.Dir.Normalize()
	if !ok {
		return nil, errSphereChainEnd()
	}
	ve, ok := endCorner(gp, m.spec, axis, sphere, fp.Verts[held])
	if !ok {
		return nil, errSphereChainEnd()
	}
	if ve.Sub(fp.Verts[held]).Len() > proofbound.AbsSumUpper(fp.VertexBound[held], slack) {
		return nil, errChainHeldEdge(fp.Verts[held])
	}
	nb, okB := ve.Sub(sphere.Centre).Normalize()
	radial := ve.Sub(m.spec.Point)
	nw, okR := radial.Sub(axis.Scale(radial.Dot(axis))).Normalize()
	if !okB || !okR {
		return nil, errSphereChainEnd()
	}
	edgeDir, ok1 := nb.Cross(nw).Normalize()
	baseDir, ok2 := gp.n.Cross(nb).Normalize()
	if !ok1 || !ok2 {
		return nil, errSphereChainEnd()
	}
	onEdge := map[int]bool{}
	for _, x := range m.held {
		onEdge[x] = true
	}
	baseVerts := faceVertSet(fp, faceIndex[base])
	r := endTurns{fp: fp, at: held, corner: ve, slack: slack}
	baseTurn, err := r.turn(faceIndex[base], nb, func(x int) r3.Vec {
		if onEdge[x] {
			return edgeDir
		}
		return baseDir
	})
	if err != nil {
		return nil, err
	}
	wallTurn, err := r.turn(faceIndex[m.wall], nw, func(x int) r3.Vec {
		if onEdge[x] {
			return edgeDir
		}
		return axis
	})
	if err != nil {
		return nil, err
	}
	gTurn, err := r.turn(faceIndex[third], gp.n, func(x int) r3.Vec {
		if _, on := baseVerts[x]; on {
			return baseDir
		}
		return axis
	})
	if err != nil {
		return nil, err
	}
	switch {
	case baseTurn == 0 || wallTurn == 0:
		return nil, fmt.Errorf("%w: a chain end's base or wall turn at the corner is undecided", decaderr.ErrUnsupported)
	case gTurn == 0:
		return nil, fmt.Errorf("%w: an end face's turn at the chain's corner is undecided", decaderr.ErrUnsupported)
	case baseTurn < 0 || wallTurn > 0 || gTurn < 0:
		return nil, errSphereChainEnd()
	}
	n := gp.n
	recN := gw.fn
	if gw.reversed {
		recN = recN.Scale(-1)
	}
	return &sphereChainEnd{vertex: v, g: third, held: held, corner: ve,
		plane: spherepipe.Plane{Normal: n, Origin: gp.o}, recN: recN, recO: gw.fo}, nil
}

// faceVertSet is the set of the vertices of face fi's facets.
func faceVertSet(fp facetedrecord.Payload, fi int) map[int]struct{} {
	out := map[int]struct{}{}
	for _, t := range facetsOfFace(fp.FaceOf, fi) {
		for _, x := range fp.Tris[t] {
			out[x] = struct{}{}
		}
	}
	return out
}

// endCorner is the exact corner of an open end in floats from the tags: G (outward unit normal g.n, through g.o)
// meets the cylinder w (unit axis â) in two generators, p_a − d·n_G ± √(R_c² − d²)·(n_G × â) along â with d the
// axis's signed distance from G; the one nearer the held corner meets the base sphere at the root nearer it. ok is
// false when G misses the cylinder or a generator misses the sphere.
func endCorner(g plane, w spherepipe.Wall, axis r3.Vec, s spherepipe.Base, held r3.Vec) (r3.Vec, bool) {
	d := g.n.Dot(w.Point.Sub(g.o))
	rad := w.Radius*w.Radius - d*d
	if !(rad > 0) {
		return r3.Vec{}, false
	}
	side := g.n.Cross(axis)
	foot := w.Point.Sub(g.n.Scale(d))
	best, found := math.Inf(1), r3.Vec{}
	for _, k := range []float64{1, -1} {
		p := foot.Add(side.Scale(k * math.Sqrt(rad)))
		q := p.Sub(s.Centre)
		bq := q.Dot(axis)
		disc := bq*bq - (q.Dot(q) - s.Radius*s.Radius)
		if !(disc >= 0) {
			continue
		}
		for _, t := range []float64{-bq + math.Sqrt(disc), -bq - math.Sqrt(disc)} {
			x := p.Add(axis.Scale(t))
			if l := x.Sub(held).Len(); l < best {
				best, found = l, x
			}
		}
	}
	return found, !math.IsInf(best, 1)
}

// endTurns reads face turns at an open end's held corner vertex at.
type endTurns struct {
	fp     facetedrecord.Payload
	at     int
	corner r3.Vec
	slack  float64
}

// turn is face fi's cornerTurn at the corner about its outward normal n there: its boundary loop enters the corner
// along one line and leaves along the other, each the exact direction lineOf gives for the loop's vertices on it,
// oriented toward the first of them along the loop that lies beyond its bound plus slack from the corner along the
// line; a held mesh may put its nearest vertices within their bounds of the corner. A line whose vertices run out
// before one does cannot be oriented and refuses as undecided (turn 0).
func (r endTurns) turn(fi int, n r3.Vec, lineOf func(int) r3.Vec) (int, error) {
	loops, err := boundaryLoops(r.fp.Tris, facetsOfFace(r.fp.FaceOf, fi))
	if err != nil {
		return 0, err
	}
	for _, loop := range loops {
		i := slices.Index(loop, r.at)
		if i < 0 {
			continue
		}
		var dirs [2]r3.Vec
		for k, step := range []int{-1, 1} {
			first := loop[(i+step+len(loop))%len(loop)]
			line := lineOf(first)
			found := false
			for j := 1; j < len(loop) && !found; j++ {
				x := loop[((i+step*j)%len(loop)+len(loop))%len(loop)]
				if lineOf(x) != line {
					break
				}
				dirs[k], found = r.toward(x, line)
			}
			if !found {
				return 0, nil
			}
		}
		return cornerTurn(dirs[0], dirs[1], n), nil
	}
	return 0, fmt.Errorf("%w: an end face does not hold the chain's corner", decaderr.ErrUnsupported)
}

// toward orients the unit line direction dir toward the held vertex x, which must lie along it beyond its bound
// plus slack.
func (r endTurns) toward(x int, dir r3.Vec) (r3.Vec, bool) {
	along := r.fp.Verts[x].Sub(r.corner).Dot(dir)
	if !(math.Abs(along) > proofbound.AbsSumUpper(r.fp.VertexBound[x], r.slack)) {
		return r3.Vec{}, false
	}
	if along < 0 {
		return dir.Scale(-1), true
	}
	return dir, true
}

// endCut is an open end in the rewrite (D6.2-D6.5): the base window's end corner Q_end, on the end plane's circle
// beyond T1 ∩ G, with the held arc of the base's boundary it replaces from V_e up to it; the wall's held boundary
// vertices on G ∩ wall beyond V_e; and, once the wall is clipped, the wall's cut vertices on G ∩ wall between V_e
// and T2 ∩ G, which the cap's boundary takes. A held vertex strictly inside the closing side's span is a span vertex
// (chainWindow.onSpan): it is a cut vertex like the others, and spanBand holds those of them that the band's last edge
// takes, beyond T2 ∩ G.
type endCut struct {
	k, col     int // the end member and its end column's grid column
	baseCorner int
	arc        []int
	onLine     map[int]bool
	capSide    []int
	spanBand   []int
}

// spanEps is the bound a band facet split at a span vertex on the band's last edge can need: the largest
// AbsSumUpper(beta[v], epsBands, slack) over every open end's spanBand, and 0 when there is none. Each piece
// splitSeams makes has the span vertex as a corner, so it lies within the vertex's bound plus the band's sagitta.
func (plan *chainWindows) spanEps(beta []float64, slack float64) float64 {
	eps := 0.0
	for _, ec := range plan.ends {
		if ec == nil {
			continue
		}
		for _, v := range ec.spanBand {
			eps = max(eps, proofbound.AbsSumUpper(beta[v], plan.epsBands, slack))
		}
	}
	return eps
}

// endCircle is the circle where an open end's plane meets the base: its centre, radius and the unit normal.
func (r *chainRewrite) endCircle(i int) (r3.Vec, float64, r3.Vec, bool) {
	end := r.ch.ends[i]
	n, ok := end.plane.Normal.Normalize()
	S, R := r.ch.sphere.Centre, r.ch.sphere.Radius
	d := n.Dot(end.plane.Origin.Sub(S))
	if !ok || !(R*R-d*d > 0) {
		return r3.Vec{}, 0, r3.Vec{}, false
	}
	return S.Add(n.Scale(d)), math.Sqrt(R*R - d*d), n, true
}

// circleFrame is the in-plane frame of an end circle with centre c and unit normal n: ea toward p's projection, and
// eb = n × ea.
func circleFrame(c, n, p r3.Vec) (r3.Vec, r3.Vec, bool) {
	d := p.Sub(c)
	ea, ok := d.Sub(n.Scale(d.Dot(n))).Normalize()
	return ea, n.Cross(ea), ok
}

// circlePoint is the float point at angle gamma on the circle of centre c and radius rho in the frame (ea, eb).
func circlePoint(c, ea, eb r3.Vec, rho, gamma float64) r3.Vec {
	return c.Add(ea.Scale(rho * math.Cos(gamma))).Add(eb.Scale(rho * math.Sin(gamma)))
}

// circleGap bounds from above the distance from the float point q to the exact circle where the plane g meets the
// sphere of centre S and radius R, in intervals from the tags: with N̂ = g's normal made unit, h = N̂·(q − o) and
// w = q − N̂·h − C the part of q − C in the plane, C = S + N̂·(N̂·(o − S)) and ρ² = R² − (N̂·(o − S))², the distance
// is √(h² + (|w| − ρ)²) ≤ |h| + ||w| − ρ|. The float centre, radius and rotation that place a point on the circle
// round at the scale of |S| and |o − S|, and the radius's error grows by d/ρ as the plane nears tangency, so no
// fixed multiple of the mesh's scale covers it. It returns +Inf when ρ² or |N| may be zero.
func circleGap(S r3.Vec, R float64, g spherepipe.Plane, q r3.Vec) float64 {
	nv, ok := ivecOf(g.Normal).unit()
	if !ok {
		return math.Inf(1)
	}
	o, sv, qv := ivecOf(g.Origin), ivecOf(S), ivecOf(q)
	d := ivDot(nv, o.sub(sv))
	rad := intervaljet.Point(R).Sq().Sub(d.Sq())
	if !(rad.Lo > 0) {
		return math.Inf(1)
	}
	rho, ok1 := rad.Sqrt()
	h := ivDot(nv, qv.sub(o))
	w := qv.sub(nv.scale(h)).sub(sv.add(nv.scale(d)))
	l, ok2 := ivDot(w, w).Sqrt()
	gap := l.Sub(rho).Abs()
	if !ok1 || !ok2 || !(gap >= 0) {
		return math.Inf(1)
	}
	return proofbound.AbsSumUpper(h.Abs(), gap)
}

// readSphereEndCut reads open end i at window margin factor f: Q_end stands on the end plane's circle beyond
// T1 ∩ G, the end column's row 0 point, by the angle m_B·f/ρ_G, m_B = r/32 (D6.2), on the side away from V_e; the
// base's held boundary vertices on the circle strictly between V_e and Q_end are the replaced arc; the wall's held
// boundary vertices on G ∩ wall other than V_e lie on the closing plane of its window.
func (r *chainRewrite) readSphereEndCut(i int, f float64) (*endCut, error) {
	ch := r.ch
	end := ch.ends[i]
	k := 0
	if i == 1 {
		k = len(ch.members) - 1
	}
	s := r.strips[k]
	col := 0
	if i == 1 {
		col = len(s.grid) - 1
	}
	ec := &endCut{k: k, col: col, onLine: map[int]bool{}}
	c, rho, n, ok := r.endCircle(i)
	ea, eb, ok1 := circleFrame(c, n, r.verts[s.grid[col][0]])
	if !ok || !ok1 {
		return nil, errSphereChainEnd()
	}
	angle := func(p r3.Vec) float64 {
		d := p.Sub(c)
		return math.Atan2(d.Dot(eb), d.Dot(ea))
	}
	bv := angle(end.corner)
	gamma := -math.Copysign(r.rho*windowMargin*f/rho, bv)
	q := circlePoint(c, ea, eb, rho, gamma)
	ec.baseCorner = r.vertex(q, r.slack)
	onCircle := func(v int) bool {
		p := r.verts[v]
		tol := proofbound.AbsSumUpper(r.beta[v], r.slack)
		return math.Abs(n.Dot(p.Sub(end.plane.Origin))) <= tol &&
			math.Abs(p.Sub(ch.sphere.Centre).Len()-ch.sphere.Radius) <= tol
	}
	// The replaced arc runs along the base's boundary loop from V_e on the circle up to the first vertex past
	// Q_end: a held vertex next to V_e may lie within its bound behind the exact corner.
	loops, err := boundaryLoops(r.fp.Tris, facetsOfFace(r.fp.FaceOf, r.faceIndex[ch.base]))
	if err != nil {
		return nil, err
	}
	onEdge := map[int]bool{}
	for _, v := range r.oldHeld(k) {
		onEdge[v] = true
	}
	walked := false
	for _, loop := range loops {
		at := slices.Index(loop, end.held)
		if at < 0 {
			continue
		}
		for _, step := range []int{1, -1} {
			first := loop[(at+step+len(loop))%len(loop)]
			if onEdge[first] || !onCircle(first) {
				continue
			}
			walked = true
			for j := 1; j < len(loop); j++ {
				v := loop[((at+step*j)%len(loop)+len(loop))%len(loop)]
				if !onCircle(v) {
					return nil, errCrossed()
				}
				if (angle(r.verts[v])-gamma)*math.Copysign(1, gamma-bv) >= 0 {
					break
				}
				ec.arc = append(ec.arc, v)
			}
		}
	}
	if !walked {
		return nil, errSphereChainEnd()
	}
	axis, _ := ch.members[k].spec.Dir.Normalize()
	for v := range faceVertSet(r.fp, r.faceIndex[ch.members[k].wall]) {
		p := r.verts[v]
		tol := proofbound.AbsSumUpper(r.beta[v], r.slack)
		if !onEdge[v] && math.Abs(n.Dot(p.Sub(end.plane.Origin))) <= tol &&
			distToLine(p, end.corner, axis) <= tol {
			ec.onLine[v] = true
		}
	}
	return ec, nil
}

// closeWall reads member k's wall window's closing side once the wall is clipped (D6.5, "Wall past the end"): the
// cut vertices on G ∩ wall run from V_e past T2 ∩ G, the end column's row m point, to the corner beyond it, the
// band's last cut vertex. Those between V_e and T2 ∩ G go to the cap's boundary; those beyond T2 ∩ G lie on the
// band's last edge, from T2 ∩ G to the corner, which splitSeams splits at them; and the kept wall's edge on the line
// that passes T2 ∩ G is split there, so the band, the cap and the kept wall meet without a T-junction.
func (r *chainRewrite) closeWall(plan *chainWindows, k int) error {
	win := plan.walls[k]
	i := 1
	if win.close == 0 {
		i = 0
	}
	ec := plan.ends[i]
	mr := len(r.rows) - 1
	t2 := r.strips[k].grid[ec.col][mr]
	ring := plan.wallRings[k]
	qw := ring[len(ring)-1].idx
	if i == 0 {
		qw = ring[0].idx
	}
	ve := win.closeV
	dir, ok := r.verts[qw].Sub(r.verts[ve]).Normalize()
	if !ok {
		return errWindow(win.face)
	}
	at := func(v int) float64 { return r.verts[v].Sub(r.verts[ve]).Dot(dir) }
	aT, aQ := at(t2), at(qw)
	if !(aT > clipTol && aT < aQ-clipTol) {
		return errWindow(win.face)
	}
	seq := append(append([]int{ve}, win.closing...), qw)
	for j := 1; j < len(seq); j++ {
		if !(at(seq[j]) > at(seq[j-1])) {
			return errWindowMoves
		}
	}
	ec.capSide, ec.spanBand = nil, nil
	var band []int
	for _, v := range win.closing {
		a := at(v)
		switch {
		case math.Abs(a-aT) <= clipTol:
			return errWindowMoves
		case a < aT:
			ec.capSide = append(ec.capSide, v)
		default:
			band = append(band, v)
			if _, span := win.onSpan[v]; span {
				ec.spanBand = append(ec.spanBand, v)
			}
		}
	}
	if len(band) > 0 {
		r.seam[[2]int{min(t2, qw), max(t2, qw)}] = band
	}
	for j := 1; j < len(seq); j++ {
		if at(seq[j-1]) < aT && aT < at(seq[j]) {
			key := [2]int{min(seq[j-1], seq[j]), max(seq[j-1], seq[j])}
			r.seam[key] = append(r.seam[key], t2)
		}
	}
	return nil
}

// rebuildEnd triangulates end plane G again with the cap it takes (D6.5): its loop's run from V_e along the held
// arc of G ∩ base to Q_end gives way to V_e, the wall's cut vertices down G ∩ wall to T2 ∩ G, the end column from
// row m to row 0 (T1 ∩ G) and Q_end. G keeps V_e and its chain along G ∩ wall.
func (r *chainRewrite) rebuildEnd(plan *chainWindows, i int) error {
	ch := r.ch
	end := ch.ends[i]
	ec := plan.ends[i]
	g, ok := retainedPlane(end.g)
	if !ok {
		return errSphereChainEnd()
	}
	fl, err := r.faceLoops(r.faceIndex[end.g], &g)
	if err != nil {
		return err
	}
	li, ok := fl.loopWith(end.held)
	if !ok {
		return fmt.Errorf("%w: an end face does not hold the chain's corner", decaderr.ErrUnsupported)
	}
	loop := slices.Clone(fl.loops[li])
	at := slices.Index(loop, end.held)
	loop = append(loop[at:], loop[:at]...)
	arc := map[int]bool{}
	for _, v := range ec.arc {
		arc[v] = true
	}
	// The arc leaves V_e on one side of the loop; work with the loop turned so that it follows V_e.
	reversed := len(ec.arc) > 0 && arc[loop[len(loop)-1]]
	if len(ec.arc) == 0 {
		// No held vertex between V_e and Q_end: the arc's side is the one whose first vertex lies on the base.
		_, reversed = faceVertSet(r.fp, r.faceIndex[ch.base])[loop[len(loop)-1]]
	}
	if reversed {
		slices.Reverse(loop)
		loop = append(loop[len(loop)-1:], loop[:len(loop)-1]...)
	}
	for j := 1; j <= len(ec.arc); j++ {
		if j >= len(loop) || !arc[loop[j]] {
			return errCrossed()
		}
	}
	col := r.strips[ec.k].grid[ec.col]
	run := []int{end.held}
	run = append(run, ec.capSide...)
	for _, v := range slices.Backward(col) {
		run = append(run, v)
	}
	run = append(run, ec.baseCorner)
	next := append(run, loop[1+len(ec.arc):]...)
	if reversed {
		slices.Reverse(next)
	}
	loops := slices.Clone(fl.loops)
	loops[li] = next
	if err := r.retriangulate(g.n, loops, fl.group); err != nil {
		return err
	}
	r.removed = append(r.removed, fl.facets...)
	return nil
}

// endEdgeParam encloses member k's own station parameter at open end i's corner V_e, where the generator G ∩ wall
// meets the base: lineRootParam over the generator from the tags in intervals, p_a − d·n̂ ± √(R_c² − d²)·(n̂ × â)
// with d = n̂·(p_a − o_G), the one through the float corner, and the float corner as the root (Part E §4.11,
// "Edge parameters").
func (r *chainRewrite) endEdgeParam(k, i int) (intervaljet.Interval, bool) {
	u, _, ok := r.endRoot(k, i)
	return u, ok
}

// endRoot is endEdgeParam's enclosure with an upper bound of the distance from the float corner to the exact one.
func (r *chainRewrite) endRoot(k, i int) (intervaljet.Interval, float64, bool) {
	end := r.ch.ends[i]
	m := r.ch.members[k]
	nv, ok0 := ivecOf(end.plane.Normal).unit()
	hat, ok1 := ivecOf(m.spec.Dir).unit()
	if !ok0 || !ok1 {
		return intervaljet.Interval{}, 0, false
	}
	pa := ivecOf(m.spec.Point)
	d := ivDot(nv, pa.sub(ivecOf(end.plane.Origin)))
	rad := intervaljet.Point(m.spec.Radius).Sq().Sub(d.Sq())
	if !(rad.Lo > 0) {
		return intervaljet.Interval{}, 0, false
	}
	root, _ := rad.Sqrt()
	side := nv.cross(hat)
	foot := pa.sub(nv.scale(d))
	// The generator through the float corner: the side of the axis's foot on G that the corner lies on.
	sign := intervaljet.Point(1)
	if (r3.Vec{X: midpointOf(side[0]), Y: midpointOf(side[1]), Z: midpointOf(side[2])}).Dot(
		end.corner.Sub(r3.Vec{X: midpointOf(foot[0]), Y: midpointOf(foot[1]), Z: midpointOf(foot[2])})) < 0 {
		sign = intervaljet.Point(-1)
	}
	g := foot.add(side.scale(root.Mul(sign)))
	return r.lineRootParam(k, g, hat, 0, end.corner, r.fp.Verts[end.held], m.spec.Point, ivec{})
}

// endLune encloses the area between the great-circle arc and the arc of open end i's circle on the base between the
// exact points the floats a and b stand for, within da and db of them (D6.7's A_lune): R_s²·|Δ·(1 − cos β) − E|
// with β the circle's angular radius from the pole on the plane's side away from the base's centre, Δ the arcs'
// central angle about the plane's normal and tan(E/2) = tan²(β/2)·sin Δ/(1 + tan²(β/2)·cos Δ), the isosceles
// spherical triangle's excess. With c = cos β = |d|/R_s, d = n̂·(o − S), and t = tan²(β/2) = (1 − c)/(1 + c),
// 1 − t = 2c/(1 + c), so |∂E/∂Δ| = |2t(cos Δ + t)/(1 + 2t·cos Δ + t²)| ≤ 2t(1 + t)/(1 − t)² = (1 − c)/c² and
// |∂E/∂t| ≤ 2/(1 − t)²; the area's slopes are |∂/∂Δ| ≤ R_s²·(1 − c)·(1 + 1/c²) and |∂/∂c| ≤ R_s²·(Δ + 1/c²), both
// falling in c, so they are read at the lower end of c's enclosure.
//
// Every reading is taken relative to S, never through the float circle's centre, which rounds at the scale of |S|
// and |o − S| rather than R_s. c is the midpoint of its enclosure from the tags, within that enclosure's half width
// of the exact one. Each point's part in the plane, (p − S) − n̂·(n̂·(p − S)), is read in floats and enclosed from
// the tags; it lies within its box's farthest corner, plus the point's stated distance, of the exact point's part,
// whose length is ρ_G, so a move of e turns it by at most e/(ρ_G − e) about the circle's centre. The float angle
// between two float vectors takes 64 ulp more (below 12 ulp: the cross product's and dot product's errors are
// within 6 ulp of |u|·|v|, atan2's own within 4). The float evaluation from the float Δ and c then errs by less
// than R_s²·(22 + 9/c²) ulp (t within 3 ulp/2 times 2/c², the sine, cosine and products within 12/c, atan2 within
// 4, Δ·(1 − c) and the difference within 5, R_s² and its product within 7), which a 64-ulp charge of
// R_s²·(1 + 1/c²) covers.
func (r *chainRewrite) endLune(i int, a, b r3.Vec, da, db float64) (float64, float64) {
	end := r.ch.ends[i]
	S, R := r.ch.sphere.Centre, r.ch.sphere.Radius
	nv, ok := ivecOf(end.plane.Normal).unit()
	n, okN := end.plane.Normal.Normalize()
	if !ok || !okN || !(da >= 0) || !(db >= 0) {
		return 0, math.Inf(1)
	}
	sv := ivecOf(S)
	d := ivDot(nv, ivecOf(end.plane.Origin).sub(sv))
	if d.Hi < 0 {
		d = d.Neg()
	}
	rad := intervaljet.Point(R).Sq().Sub(d.Sq())
	rho, okR := rad.Sqrt()
	cb, okC := d.Div(intervaljet.Point(R))
	if !(d.Lo > 0) || !(rad.Lo > 0) || !okR || !okC || !cb.FiniteOrdered() || !(cb.Lo > 0) {
		return 0, math.Inf(1)
	}
	inPlane := func(p r3.Vec) (r3.Vec, float64) {
		w := p.Sub(S)
		wi := ivecOf(p).sub(sv)
		u := w.Sub(n.Scale(w.Dot(n)))
		return u, boxGap(u, wi.sub(nv.scale(ivDot(nv, wi))))
	}
	u, ea := inPlane(a)
	v, eb := inPlane(b)
	shift := proofbound.AbsSumUpper(da, db, ea, eb)
	if !(rho.Lo > shift) {
		return 0, math.Inf(1)
	}
	cosB := midpointOf(cb)
	delta := math.Atan2(u.Cross(v).Len(), u.Dot(v))
	t2 := (1 - cosB) / (1 + cosB)
	e := 2 * math.Atan2(t2*math.Sin(delta), 1+t2*math.Cos(delta))
	val := R * R * math.Abs(delta*(1-cosB)-e)
	inv := proofbound.DivUpper(1, intervaljet.Down(cb.Lo*cb.Lo))
	slopeD := proofbound.ProductUpper(intervaljet.Up(1-cb.Lo), proofbound.AbsSumUpper(1, inv))
	slopeC := proofbound.AbsSumUpper(delta, inv)
	turn := proofbound.AbsSumUpper(proofbound.DivUpper(shift, intervaljet.Down(rho.Lo-shift)), 64*ulp)
	cWidth := max(intervaljet.Up(cosB-cb.Lo), intervaljet.Up(cb.Hi-cosB))
	charge := proofbound.ProductUpper(proofbound.ProductUpper(R, R), proofbound.AbsSumUpper(
		proofbound.ProductUpper(slopeD, turn), proofbound.ProductUpper(slopeC, cWidth),
		proofbound.ProductUpper(64*ulp, proofbound.AbsSumUpper(1, inv))))
	return max(0, intervaljet.Down(val-charge)), intervaljet.Up(val + charge)
}

// boxGap bounds from above the distance from the float point p to any point of the box b.
func boxGap(p r3.Vec, b ivec) float64 {
	s := 0.0
	for k, x := range [3]float64{p.X, p.Y, p.Z} {
		m := max(intervaljet.Up(x-b[k].Lo), intervaljet.Up(b[k].Hi-x))
		s = proofbound.AbsSumUpper(s, proofbound.ProductUpper(m, m))
	}
	return intervaljet.Up(math.Sqrt(s))
}

// endSide is the exact sign of n_G·(o_G − S) for open end i's plane G and the base's centre S, from the tags in
// dyadic arithmetic: +1 when S lies on the chain's side of G (behind its outward normal), −1 when it lies beyond and
// 0 when G passes through it. ok is false for a non-finite tag.
func (r *chainRewrite) endSide(i int) (int, bool) {
	g, S := r.ch.ends[i].plane, r.ch.sphere.Centre
	if !proofbound.FiniteVec(g.Normal) || !proofbound.FiniteVec(g.Origin) || !proofbound.FiniteVec(S) {
		return 0, false
	}
	return proofarith.DvDot(proofarith.DyVec(g.Normal), proofbound.HeldDelta(g.Origin, S)).Sign(), true
}

// endChange encloses open end i's part of the exact area change (D6.7): the lune between the base patch's
// great-circle end V_e → T1 ∩ G and the arc of G ∩ base, added when the base's centre lies on the chain's side of G
// (the patch overcounts the base's loss by it), subtracted when it lies beyond and nothing when G passes through
// it, where G ∩ base is a great circle and the patch's end follows it; plus the cap G gains.
func (r *chainRewrite) endChange(plan *chainWindows, i int) (float64, float64, error) {
	ch := r.ch
	end := ch.ends[i]
	ec := plan.ends[i]
	t1 := r.strips[ec.k].grid[ec.col][0]
	_, cornerErr, ok := r.endRoot(ec.k, i)
	side, okS := r.endSide(i)
	if !ok || !okS {
		return 0, 0, errWindow(r.faceIndex[ch.base])
	}
	lo, hi := 0.0, 0.0
	if side != 0 {
		ll, lh := r.endLune(i, end.corner, r.verts[t1], cornerErr, r.exactBound[t1])
		lo, hi = ll, lh
		if side < 0 {
			lo, hi = -lh, -ll
		}
	}
	cl, chi, _ := r.endCap(plan, i)
	return intervaljet.Down(lo + cl), intervaljet.Up(hi + chi), nil
}

// endCap encloses open end i's cap area (D6.7's A_cap) and returns the float polygon P's area, the held outline of
// the cap's facets: V_e, T2 ∩ G and the end column's points from row m to row 0 (T1 ∩ G).
//
// The exact cap C is bounded by the generator G ∩ wall from the exact corner V_e to row m's root X_m, the end curve
// back through the rows' roots to X_0 and the arc of G ∩ base from X_0 to V_e. Its boundary is a simple closed curve,
// so A(C) = σ·∮ ½·x × dx about G's normal, σ = ±1 its orientation, and the integral splits along any decomposition of
// the boundary into the exact polygon P* = (V_e, X_m, …, X_0) and loops over its edges:
//   - Each vertex of P* lies within e of P's, its projection into G too: the corner within endRoot's distance, a root
//     within the member's Sample (an end point is fan column Fan's held vertex). Moving vertex p_k by a_k changes
//     ½·Σ p_k × p_{k+1} by exactly ½·Σ a_k × (p_{k+1} − p_{k−1}) + ½·Σ a_k × a_{k+1}, so |S(P*) − S(P)| ≤
//     e·perimeter(P) + n·e²/2 over P's n vertices.
//   - Row gap j's loop runs along the end curve from X_{j+1} to X_j and back along the chord. With x along P's chord
//     d_j = P_{j+1} − P_j and y off its line, its signed area is −∮ y·dx: on the curve |y| ≤ Chord (EndColumn's) and
//     ∫|dx| is at most the curve's length (EndColumn.Length), and on the exact chord |y| ≤ Sample over a run of at
//     most |d_j| + 2·Sample. So it is at most Chord·Length_j + Sample·(|d_j| + 2·Sample) in size, whatever the
//     curve's shape.
//   - The arc's loop with the chord X_0 → V_e bounds the circular segment, which lies outside C (the cap lies outside
//     the ball), so it adds −σ times the segment's area. For the exact radius ρ_G and chord length ℓ, the shorter
//     arc's segment has area A(ρ, ℓ) = ρ²·atan2(ℓ/2, h) − (ℓ/2)·h, h = √(ρ² − ℓ²/4), which grows with ℓ and falls
//     with ρ (∂A/∂ℓ = ρ·sin²(β/2)/cos(β/2) and ∂A/∂ρ = 2ρ·(β/2 − tan(β/2)) for the arc's angle β). ρ is enclosed
//     from the tags (circleGap's reading), and ℓ lies within the corner's error plus Sample of |P_0 − V_e|.
//
// The arc is the shorter one when the circle's centre O lies beyond the exact closing edge X_0 → V_e, away from the
// cap: the cap lies outside the disc, so its arc bounds the disc's part on the cap's side of the chord, the part
// without O. With P's signed area decided and above the vertex term, S(P*) has S(P)'s sign. Where σ equals that sign,
// C lies on the same side of the arc X_0 → V_e as P* does of the chord X_0 → V_e, so the arc is the shorter one
// exactly when O lies on the chord's other side. Where σ is the other sign, the lower end is 0, which needs no
// segment, and the upper end subtracts the shorter arc's segment, which no arc's segment is smaller than. O is
// enclosed from the tags. Its signed distance from the float edge, (O − P_0)·(n̂ × û) with n̂ G's unit normal and û
// the float edge's unit direction in space (it may leave G), lies within s + θ·|O − P_0| of (O − X_0)·(n̂ × û*) from
// the exact edge, û* in G: s = Sample plus the corner's error bounds |X_0 − P_0| with |n̂ × û*| = 1, and
// |n̂ × (û − û*)| ≤ |û − û*| is at most the angle between the two edges in space, at most
// asin(2s/|P_0 − V_e|) ≤ 2s/(|P_0 − V_e| − 2s) = θ. Every length is the one in space, so the float edge's tilt out of
// G needs no charge. A distance beyond that margin on the side away from P's inside certifies the arc, and anything
// else refuses.
//
// So A(C) lies within the vertex and loop terms of |S(P)| − A: where S(P*) has the sign of −σ, the loop terms exceed
// |S(P*)| and the lower end is 0. S(P) is enclosed in intervals about the float corner with G's normal made unit,
// and atan2 is charged 8 ulp. It returns +Inf for the upper end when an enclosure does not form.
func (r *chainRewrite) endCap(plan *chainWindows, i int) (float64, float64, float64) {
	ec := plan.ends[i]
	end := r.ch.ends[i]
	s := r.strips[ec.k]
	col := s.end
	if i == 0 {
		col = s.start
	}
	c, _, n, ok := r.endCircle(i)
	if !ok {
		return 0, math.Inf(1), math.Inf(1)
	}
	mr := len(r.rows) - 1
	pts := []r3.Vec{end.corner}
	for j := mr; j >= 0; j-- {
		pts = append(pts, col.Points[j])
	}
	area := 0.0
	for j, p := range pts {
		q := pts[(j+1)%len(pts)]
		area += p.Sub(c).Cross(q.Sub(c)).Dot(n) / 2
	}
	poly := math.Abs(area)
	_, cornerErr, okR := r.endRoot(ec.k, i)
	nv, okN := ivecOf(end.plane.Normal).unit()
	S, R := r.ch.sphere.Centre, r.ch.sphere.Radius
	if !okR || !okN || len(col.Length) != mr || !proofbound.AllFinite(pts) {
		return 0, math.Inf(1), poly
	}
	// The polygon's signed area and perimeter.
	var signed intervaljet.Interval
	perimeter := 0.0
	at := ivecOf(end.corner)
	for j, p := range pts {
		q := pts[(j+1)%len(pts)]
		signed = signed.Add(ivDot(ivecOf(p).sub(at).cross(ivecOf(q).sub(at)), nv))
		perimeter = proofbound.AbsSumUpper(perimeter, proofbound.DvLenUpper(proofbound.HeldDelta(q, p)))
	}
	signed = signed.Mul(intervaljet.Point(0.5))
	absLo := 0.0
	if signed.Lo > 0 || signed.Hi < 0 {
		absLo = min(math.Abs(signed.Lo), math.Abs(signed.Hi))
	}
	e := max(s.proof.Sample, cornerErr)
	vertex := proofbound.AbsSumUpper(proofbound.ProductUpper(e, perimeter),
		proofbound.ProductUpper(float64(len(pts))/2, proofbound.ProductUpper(e, e)))
	loops := 0.0
	for j := range mr {
		run := proofbound.AbsSumUpper(proofbound.DvLenUpper(proofbound.HeldDelta(col.Points[j+1], col.Points[j])),
			2*s.proof.Sample)
		loops = proofbound.AbsSumUpper(loops, proofbound.ProductUpper(col.Chord, col.Length[j]),
			proofbound.ProductUpper(s.proof.Sample, run))
	}
	// The segment between the exact chord X_0 → V_e and the arc.
	d := ivDot(nv, ivecOf(end.plane.Origin).sub(ivecOf(S)))
	rho, okP := intervaljet.Point(R).Sq().Sub(d.Sq()).Sqrt()
	chord, okC := ivDot(ivecOf(col.Points[0]).sub(at), ivecOf(col.Points[0]).sub(at)).Sqrt()
	shift := proofbound.AbsSumUpper(s.proof.Sample, cornerErr)
	if !(absLo > vertex) || !shorterArc(nv, ivecOf(S).add(nv.scale(d)), col.Points[0], end.corner, chord.Lo, shift,
		signed.Lo > 0) {
		return 0, math.Inf(1), poly
	}
	segLo, okL := capSegment(rho.Hi, max(0, intervaljet.Down(chord.Lo-shift)))
	segHi, okH := capSegment(rho.Lo, proofbound.AbsSumUpper(chord.Hi, shift))
	if !okP || !okC || !okL || !okH || !(rho.Lo > 0) {
		return 0, math.Inf(1), poly
	}
	widen := proofbound.AbsSumUpper(vertex, loops)
	lo := max(0, intervaljet.Down(absLo-proofbound.AbsSumUpper(widen, segHi.Hi)))
	hi := intervaljet.Up(proofbound.AbsSumUpper(signed.Abs(), widen) - segLo.Lo)
	if proofbound.IsNonFinite(hi) || math.IsNaN(lo) {
		return 0, math.Inf(1), poly
	}
	return lo, hi, poly
}

// shorterArc reports whether the circle's centre, within the box c, lies beyond the exact chord from a point within
// s of p0 to one within s of v by a decided margin, on the right of p0 → v about the unit normal nv when left is set
// (the polygon's inside on the left) and on its left otherwise. chordLo bounds |v − p0| from below. The float chord
// need not lie in the plane: dist divides by its length in space, and the turn bound reads that length too (endCap).
func shorterArc(nv, c ivec, p0, v r3.Vec, chordLo, s float64, left bool) bool {
	if !(chordLo > 2*s) {
		return false
	}
	p := ivecOf(p0)
	e := ivecOf(v).sub(p)
	length, ok1 := ivDot(e, e).Sqrt()
	reach, ok2 := ivDot(c.sub(p), c.sub(p)).Sqrt()
	dist, ok3 := ivDot(e.cross(c.sub(p)), nv).Div(length)
	if !ok1 || !ok2 || !ok3 {
		return false
	}
	turn := proofbound.DivUpper(2*s, intervaljet.Down(chordLo-2*s))
	margin := proofbound.AbsSumUpper(s, proofbound.ProductUpper(turn, reach.Hi))
	if left {
		return dist.Hi < -margin
	}
	return dist.Lo > margin
}

// capSegment encloses A(ρ, ℓ) = ρ²·atan2(ℓ/2, h) − (ℓ/2)·h, h = √(ρ² − ℓ²/4), the area of the circular segment of
// radius ρ under a chord of length ℓ on the shorter arc, for the floats ρ and ℓ: h in intervals, and atan2, which
// falls with h, within 4 ulp of its value, charged 8. ok is false when ℓ/2 may reach ρ.
func capSegment(rho, l float64) (intervaljet.Interval, bool) {
	half := l / 2
	q := intervaljet.Point(rho).Sq().Sub(intervaljet.Point(half).Sq())
	h, ok := q.Sqrt()
	if !ok || !(q.Lo > 0) || !(half >= 0) {
		return intervaljet.Interval{}, false
	}
	a := intervaljet.Interval{Lo: intervaljet.Down(math.Atan2(half, h.Hi) * (1 - 0x1p-49)),
		Hi: intervaljet.Up(math.Atan2(half, h.Lo) * (1 + 0x1p-49))}
	return intervaljet.Point(rho).Sq().Mul(a).Sub(intervaljet.Point(half).Mul(h)), true
}
