package retainedblend

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/spherepipe"
	"github.com/lestrrat-3d/r3"
)

// The windows of a sphere chain's rewrite (agent-docs/modify-design.md Part E §4.11, "Windows"): each window's
// corners per station, its sides and sectors, and the proof that every side keeps a margin outside the contact curve
// and the edge piece.

// station is one station of the chain in window order: its member, its column in the member's strip, and its
// station parameter at row 0.
type station struct {
	k, i int
	u    intervaljet.Interval
}

// chainWindows is the cut of every curved face and the rebuild of every plane wall.
type chainWindows struct {
	stations []station
	base     *chainWindow
	baseRing []ringPt
	// walls[k] is member k's cylinder window and cut ring; nil for a plane member. wallOff[k] is the corner of
	// the window at its member's grid column 0: one where an end plane closes the window before it.
	walls     []*chainWindow
	wallRings [][]ringPt
	wallOff   []int
	// baseCorners and wallCorners[k] are the windows' corner stations, for the bands' exact areas.
	baseCorners []cornerAt
	wallCorners [][]cornerAt
	// corners[k] is junction k's seam corner vertex.
	corners []int
	// ends[i] is an open end's reading in the rewrite: its corner vertices and runs (sphere_chain_end.go).
	ends [2]*endCut
	// bands holds the base's and walls' band ranges of w.out, caps the rebuilt end planes'.
	bands [][2]int
	caps  [][2]int
	// replaced are the boundary-loop vertices the rewrite replaces.
	replaced map[int]bool
	epsBands float64
	heldBand float64
	// wallFaces holds every wall face index, endFaces every end plane's.
	wallFaces map[int]bool
	endFaces  map[int]bool
}

// cutWindows places every window at margin factor f, proves its margins, clips the faces, zips the bands and
// rebuilds the plane walls and the end planes (D6.2-D6.5). errWindowMoves asks the caller to try a larger factor.
func (r *chainRewrite) cutWindows(f, shift float64) (*chainWindows, error) {
	ch := r.ch
	n := len(ch.members)
	mr := len(r.rows) - 1
	plan := &chainWindows{walls: make([]*chainWindow, n), wallRings: make([][]ringPt, n), wallOff: make([]int, n),
		wallCorners: make([][]cornerAt, n), replaced: map[int]bool{}, wallFaces: map[int]bool{},
		endFaces: map[int]bool{}}
	for k, m := range ch.members {
		for _, v := range r.oldHeld(k) {
			plan.replaced[v] = true
		}
		if m.bridge != nil {
			// Every held vertex of the deleted cap's boundary is replaced (D4.3).
			for _, v := range m.bridge.capHeld {
				plan.replaced[v] = true
			}
		}
		plan.wallFaces[r.faceIndex[m.wall]] = true
	}
	// The seam corners, made once per junction and shared by both walls' loops.
	plan.corners = make([]int, len(ch.joins))
	for k, jn := range ch.joins {
		q := jn.Wall.Add(jn.Corner.Sub(jn.Wall).Scale(f))
		if seam := ch.seams[k]; seam.kind == seamCircle {
			q = circleCorner(seam, jn, f)
		}
		plan.corners[k] = r.vertex(q, r.slack)
	}
	for k, s := range r.strips {
		last := len(s.grid) - 1
		if !ch.closed && k == n-1 {
			// An open chain's last column is a station of its own: the base window's end corner.
			last++
		}
		for i := range last {
			plan.stations = append(plan.stations, station{k: k, i: i, u: s.colU(i, 0)})
		}
	}
	// Every wall's seam vertices below its corners are replaced.
	for k := range ch.joins {
		for _, v := range r.seamRun(k, plan.corners[k]) {
			plan.replaced[v] = true
		}
	}
	// Each open end's base corner, on the end plane's circle beyond T1 ∩ G, and the held arc it replaces.
	for i, end := range ch.ends {
		if end == nil {
			continue
		}
		ec, err := r.readSphereEndCut(i, f)
		if err != nil {
			return nil, err
		}
		plan.ends[i] = ec
		plan.endFaces[r.faceIndex[end.g]] = true
		for _, v := range ec.arc {
			plan.replaced[v] = true
		}
	}
	r.movedFace = r.faceIndex[ch.base]
	if err := r.baseWindow(plan, f, shift); err != nil {
		return nil, err
	}
	for k, m := range ch.members {
		if m.spec.Kind != spherepipe.CylinderWall {
			continue
		}
		r.movedFace = r.faceIndex[m.wall]
		if err := r.wallWindow(plan, k, f, shift); err != nil {
			return nil, err
		}
	}
	for k, m := range ch.members {
		if m.cap == nil {
			continue
		}
		r.movedFace = r.faceIndex[m.wall]
		if err := r.capWindow(plan, k, f, shift); err != nil {
			return nil, err
		}
	}
	// The bands.
	baseSurf := bandSurface{centre: ch.sphere.Centre, radius: ch.sphere.Radius}
	exact := make([]ringPt, len(plan.stations))
	for g, st := range plan.stations {
		exact[g] = ringPt{idx: r.strips[st.k].grid[st.i][0], ang: float64(g)}
	}
	baseGroup, err := r.groupOf(facetsOfFace(r.fp.FaceOf, r.faceIndex[ch.base]))
	if err != nil {
		return nil, err
	}
	from := len(r.out)
	eps, held, err := r.zipBand(plan.baseRing, exact, baseSurf, baseGroup, r.faceIndex[ch.base], ch.closed,
		plan.base.span(), r.exactBound)
	if err != nil {
		return nil, err
	}
	plan.bands = append(plan.bands, [2]int{from, len(r.out)})
	plan.epsBands, plan.heldBand = eps, held
	for k, m := range ch.members {
		win := plan.walls[k]
		if win == nil {
			continue
		}
		s := r.strips[k]
		exact := make([]ringPt, len(s.grid))
		for i := range s.grid {
			exact[i] = ringPt{idx: s.grid[i][mr], ang: float64(i)}
		}
		axis, _ := m.spec.Dir.Normalize()
		surf := bandSurface{centre: m.spec.Point, axis: axis, radius: m.spec.Radius, cylinder: true}
		if m.spec.Kind == spherepipe.SphereWall {
			surf = bandSurface{centre: m.spec.Point, radius: m.spec.Radius}
		}
		group, err := r.groupOf(facetsOfFace(r.fp.FaceOf, win.face))
		if err != nil {
			return nil, err
		}
		from := len(r.out)
		eps, held, err := r.zipBand(plan.wallRings[k], exact, surf, group, win.face, false, len(s.grid)-1,
			r.exactBound)
		if err != nil {
			return nil, err
		}
		plan.bands = append(plan.bands, [2]int{from, len(r.out)})
		plan.epsBands = max(plan.epsBands, eps)
		plan.heldBand = proofbound.AbsSumUpper(plan.heldBand, held)
	}
	for k, m := range ch.members {
		if m.spec.Kind != spherepipe.PlaneWall {
			continue
		}
		r.movedFace = r.faceIndex[m.wall]
		rebuild := r.rebuildPlane
		if m.bridge != nil {
			rebuild = r.rebuildFlat
		}
		if err := rebuild(plan, k); err != nil {
			return nil, err
		}
	}
	for i, ec := range plan.ends {
		if ec == nil {
			continue
		}
		r.movedFace = r.faceIndex[ch.ends[i].g]
		from := len(r.out)
		if err := r.rebuildEnd(plan, i); err != nil {
			return nil, err
		}
		plan.caps = append(plan.caps, [2]int{from, len(r.out)})
	}
	return plan, nil
}

// circleCorner is the shared corner of a circle seam's junction jn at margin factor f: W_J turned about the seam's
// axis through C2 by f·θ0, θ0 the signed angle from W_J − C2 to Q_J − C2. The turn keeps |q − C2| and â_Y·(q − C2)
// equal to W_J's up to rounding, as the line case's scaling keeps q on the seam line; the chord scaling would leave
// the corner sphere and the cylinder by about R2·θ0²·f·(f − 1)/2.
func circleCorner(seam chainSeam, jn spherepipe.Junction, f float64) r3.Vec {
	a, b := jn.Wall.Sub(seam.centre), jn.Corner.Sub(seam.centre)
	theta := math.Atan2(seam.axis.Dot(a.Cross(b)), a.Dot(b))
	// Rodrigues' rotation of a about the unit axis by f·theta.
	ang := f * theta
	turned := a.Scale(math.Cos(ang)).Add(seam.axis.Cross(a).Scale(math.Sin(ang))).
		Add(seam.axis.Scale(seam.axis.Dot(a) * (1 - math.Cos(ang))))
	return seam.centre.Add(turned)
}

// seamRun lists the held vertices of junction k's seam from its edge vertex up to, not including, the first one
// past the corner q: on both walls' boundaries, within their bounds plus slack of the seam, and not before
// the edge vertex by more than that. A line seam is measured along its line; a circle seam along its arc
// (seamArcPos), and a vertex belongs to it when it lies in the seam's plane and on its sphere.
func (r *chainRewrite) seamRun(k, q int) []int {
	seam := r.ch.seams[k]
	e := r.verts[seam.vertex]
	var along float64
	if seam.kind == seamCircle {
		along = seamArcPos(seam, e, r.verts[q])
	} else {
		along = r.verts[q].Sub(e).Dot(seam.dir)
	}
	var out []int
	n := len(r.ch.members)
	for _, m := range []chainMember{r.ch.members[k], r.ch.members[(k+1)%n]} {
		for _, t := range facetsOfFace(r.fp.FaceOf, r.faceIndex[m.wall]) {
			for _, v := range r.fp.Tris[t] {
				p := r.verts[v]
				tol := proofbound.AbsSumUpper(r.beta[v], r.slack)
				var s float64
				if seam.kind == seamCircle {
					if !onCircleSeam(seam, p, tol) {
						continue
					}
					s = seamArcPos(seam, e, p) * math.Copysign(1, along)
				} else {
					if distToLine(p, seam.g0, seam.dir) > tol {
						continue
					}
					s = p.Sub(e).Dot(seam.dir) * math.Copysign(1, along)
				}
				if s >= -tol && s < math.Abs(along) && !slices.Contains(out, v) {
					out = append(out, v)
				}
			}
		}
	}
	return out
}

// cornerAt is a window corner's station: its member, its station parameter at the window's contact row, its
// contact points there and its position among the chain's stations (or the member's, on a wall).
type cornerAt struct {
	k      int
	u      intervaljet.Interval
	t1, t2 r3.Vec
	pos    float64
}

// cornerStation places a corner of the window on contact row j (0 on the base, m on a wall) the fraction s of
// the way through member k's grid cell i: at the column itself, with its strip vertices, when s is zero.
func (r *chainRewrite) cornerStation(k, i, j int, s, pos float64) cornerAt {
	mr := len(r.rows) - 1
	st := r.strips[k]
	if s == 0 {
		col := st.grid[i]
		return cornerAt{k: k, u: st.colU(i, j), t1: r.verts[col[0]], t2: r.verts[col[mr]], pos: pos}
	}
	a, b := midpointOf(st.colU(i, j)), midpointOf(st.colU(i+1, j))
	u := a + s*(b-a)
	pipe := r.ch.members[k].pipe
	return cornerAt{k: k, u: intervaljet.Point(u), t1: pipe.Point(u, 0), t2: pipe.Point(u, 1), pos: pos + s}
}

func midpointOf(x intervaljet.Interval) float64 { return x.Lo + (x.Hi-x.Lo)/2 }

// fixedColumn reports whether grid column i of member k keeps its corner when the window shifts: a junction's
// column, or an open end's end point.
func (r *chainRewrite) fixedColumn(k, i int) bool {
	return i == 0 || i == len(r.strips[k].grid)-1
}

// baseWindow places the base's window, proves its margins and cuts the base (D6.2, D6.3). Each corner lies on the
// great circle from its station's edge point E(u_k) through T1(u_k), beyond T1 by the angle m_B/R_s; each side is
// the great circle through two corners, and each sector the plane through S, E(u_k) and T1(u_k), which holds its
// corner. E(u_k) is the member's edge piece (spherepipe.Member.Edge) at the station parameter, the curve the margin
// proof reads, so the edge enters each sector at its corner's station. With shift s every corner but a junction's
// and an end's moves the fraction s through its station cell, so that each side stays within one member. An open
// chain's window is open: its end corners stand on the end planes' circles beyond T1 ∩ G (readSphereEndCut), on the
// base's boundary, and the end planes are its end sectors. A closed chain's window is a fan of great circles about S,
// which the fan search reads (fanSector); fanReady checks what that search relies on, and a window that fails it moves.
func (r *chainRewrite) baseWindow(plan *chainWindows, f, shift float64) error {
	ch := r.ch
	S, R := ch.sphere.Centre, ch.sphere.Radius
	gamma := r.rho * windowMargin * f / R
	M := len(plan.stations)
	win := &chainWindow{face: r.faceIndex[ch.base], closed: ch.closed, ends: [2]int{-1, -1}, centre: S}
	edges, ok := r.edgeCurves()
	if !ok {
		return errWindow(win.face)
	}
	cs := make([]cornerAt, M)
	inner := make([]r3.Vec, M)
	for g, st := range plan.stations {
		at := shift
		if r.fixedColumn(st.k, st.i) {
			at = 0
		}
		c := r.cornerStation(st.k, st.i, 0, at, float64(g))
		cs[g], inner[g] = c, c.t1
		end := -1
		switch {
		case !ch.closed && g == 0:
			end = 0
		case !ch.closed && g == M-1:
			end = 1
		}
		if end >= 0 {
			ec := plan.ends[end]
			win.corners = append(win.corners, r.verts[ec.baseCorner])
			win.ends[end] = ec.baseCorner
			win.cpos = append(win.cpos, c.pos)
			pl := ch.ends[end].plane
			win.sectors = append(win.sectors, sidePlane{n: pl.Normal, o: pl.Origin})
			continue
		}
		e, ok0 := spherepipe.CurvePoint(edges[st.k], midpointOf(c.u))
		rad, ok1 := c.t1.Sub(S).Normalize()
		d := c.t1.Sub(e)
		d, ok2 := d.Sub(rad.Scale(d.Dot(rad))).Normalize()
		if !ok0 || !ok1 || !ok2 {
			return errWindow(win.face)
		}
		win.corners = append(win.corners, S.Add(rad.Scale(R*math.Cos(gamma)).Add(d.Scale(R*math.Sin(gamma)))))
		win.cpos = append(win.cpos, c.pos)
		win.sectors = append(win.sectors, sidePlane{n: e.Sub(S).Cross(c.t1.Sub(S)), o: S})
	}
	plan.baseCorners = cs
	win.setInner(inner)
	sides := M
	if !ch.closed {
		sides = M - 1
	}
	for g := range M {
		// Each sector plane is positive past its corner in station order.
		ref, past := inner[(g+1)%M], true
		if !ch.closed && g == M-1 {
			ref, past = inner[g-1], false
		}
		if (win.sectors[g].at(ref) < 0) == past {
			win.sectors[g].n = win.sectors[g].n.Scale(-1)
		}
		if g >= sides {
			continue
		}
		next := (g + 1) % M
		sd := sidePlane{n: win.corners[g].Sub(S).Cross(win.corners[next].Sub(S)), o: S}
		if sd.at(inner[g]) > 0 {
			sd.n = sd.n.Scale(-1)
		}
		win.sides = append(win.sides, sd)
	}
	win.leftIn = leftInside(win, inner, S, false, r3.Vec{})
	if win.fan() && !win.fanReady() {
		// A closed window the fan search cannot read must move (D6.3).
		return errWindowMoves
	}
	if err := r.proveMargins(win, cs, 0); err != nil {
		return err
	}
	facets := facetsOfFace(r.fp.FaceOf, win.face)
	loops, err := boundaryLoops(r.fp.Tris, facets)
	if err != nil {
		return err
	}
	grow := 4 * r.rho * windowMargin * f
	extra := slices.Clone(inner)
	for k := range ch.members {
		for _, v := range r.oldHeld(k) {
			extra = append(extra, r.verts[v])
		}
	}
	near := r.windowFacets(facets, win, extra, grow+0.5)
	if err := r.checkClear(win, near, grow); err != nil {
		return err
	}
	ring, err := r.clipByWindow(win, near, loops, plan.replaced, r.slack)
	if err != nil {
		return err
	}
	plan.base, plan.baseRing = win, ring
	return nil
}

// wallWindow places member k's cylinder window, open from one seam corner to the other (D6.2): each interior corner
// stands m = R_c′/32 beyond T2 along the axis, away from the base, and each side is the plane through two corners
// that holds the radial direction at their mid-angle. Each interior sector plane holds its corner's line, the
// meeting of the two sides there, and the axis direction, so that in every facet's plane a sector boundary passes
// through the window's corner, and it holds T2 at the corner's station; the end sectors are the meridian planes
// through the seams, or at a circle seam the seam's plane Π, normal to the axis through C2. With shift s every interior
// corner moves the fraction s through its station cell.
//
// At an open end the corner of the end column's last column stands m beyond T2 ∩ G on the generator G ∩ wall, and
// the end plane G closes the window from it to the held corner V_e, the window's end on the face's boundary: the
// wall runs on past G, and its facets across G inside the window are cut by G's plane. The sector at the corner
// beyond T2 ∩ G is the plane through the corner's line whose normal is G's unit normal less the side's: it parts
// the side's half-plane from G's, and either side reads a point near the corner as the other does.
func (r *chainRewrite) wallWindow(plan *chainWindows, k int, f, shift float64) error {
	ch := r.ch
	n := len(ch.members)
	m := ch.members[k]
	s := r.strips[k]
	axis, ok := m.spec.Dir.Normalize()
	if !ok {
		return errWindow(r.faceIndex[m.wall])
	}
	pa := m.spec.Point
	perp := func(p r3.Vec) r3.Vec {
		d := p.Sub(pa)
		return d.Sub(axis.Scale(d.Dot(axis)))
	}
	win := &chainWindow{face: r.faceIndex[m.wall], centre: pa, axis: axis, cylinder: true}
	mr := len(r.rows) - 1
	last := len(s.grid) - 1
	cs := make([]cornerAt, last+1)
	inner := make([]r3.Vec, last+1)
	for i := range cs {
		at := shift
		if r.fixedColumn(k, i) {
			at = 0
		}
		cs[i] = r.cornerStation(k, i, mr, at, float64(i))
		inner[i] = cs[i].t2
	}
	// σ points away from the base along the axis: from the held edge's midpoint toward T2 at the mid-station.
	order := m.inOrder()
	sigma := math.Copysign(1, inner[last/2].Sub(r.verts[order[len(order)/2]]).Dot(axis))
	margin := chainMargin(m.spec, r.rho) * f
	ends := [2]int{-1, -1}
	for i, c := range cs {
		q := c.t2.Add(axis.Scale(sigma * margin))
		switch {
		case i == 0 && s.start == nil:
			ends[0] = plan.corners[(k+n-1)%n]
			q = r.verts[ends[0]]
		case i == last && s.end == nil:
			ends[1] = plan.corners[k]
			q = r.verts[ends[1]]
		}
		win.corners = append(win.corners, q)
		win.cpos = append(win.cpos, c.pos)
	}
	// An end plane closes the window before its first corner or after its last, at the held corner V_e.
	closeAt := -1
	var endPlane spherepipe.Plane
	for i, end := range ch.ends {
		if end == nil || (i == 0 && s.start == nil) || (i == 1 && s.end == nil) {
			continue
		}
		endPlane = end.plane
		ve := end.held
		win.hasClose, win.closeV, win.onClose = true, ve, plan.ends[i].onLine
		win.closeN, win.closeO = end.recN, end.recO
		if i == 0 {
			closeAt, ends[0] = 0, ve
			win.corners = append([]r3.Vec{r.verts[ve]}, win.corners...)
			win.cpos = append([]float64{cs[0].pos}, win.cpos...)
			inner = append([]r3.Vec{r.verts[ve]}, inner...)
			cs = append([]cornerAt{cs[0]}, cs...)
			plan.wallOff[k] = 1
			continue
		}
		ends[1] = ve
		win.corners = append(win.corners, r.verts[ve])
		win.cpos = append(win.cpos, cs[last].pos)
		inner = append(inner, r.verts[ve])
		cs = append(cs, cs[last])
		closeAt = len(win.corners) - 2
	}
	win.ends = ends
	win.close = closeAt
	win.setInner(inner)
	nc := len(win.corners)
	gn, _ := endPlane.Normal.Normalize()
	for i := range nc - 1 {
		if i == closeAt {
			// G's plane, negative on the chain's side.
			win.sides = append(win.sides, sidePlane{n: gn, o: endPlane.Origin})
			continue
		}
		p0, ok0 := perp(win.corners[i]).Normalize()
		p1, ok1 := perp(win.corners[i+1]).Normalize()
		mid, ok2 := p0.Add(p1).Normalize()
		if !ok0 || !ok1 || !ok2 {
			return errWindow(win.face)
		}
		sd := sidePlane{n: mid.Cross(win.corners[i+1].Sub(win.corners[i])), o: win.corners[i]}
		if sd.at(inner[i]) > 0 {
			sd.n = sd.n.Scale(-1)
		}
		win.sides = append(win.sides, sd)
	}
	for i := range nc {
		var sp sidePlane
		ref := inner[min(i+1, nc-1)]
		if i == nc-1 {
			ref = inner[nc-2]
		}
		switch {
		case win.hasClose && i == closeAt && closeAt == 0, win.hasClose && i == closeAt+1 && closeAt > 0:
			// The end corner V_e: the plane normal to the generator through it.
			sp = sidePlane{n: axis, o: win.corners[i]}
		case win.hasClose && (i == 1 && closeAt == 0 || i == closeAt && closeAt > 0):
			// The corner beyond T2 ∩ G, between a side and G.
			other := win.sides[i-1]
			if closeAt == 0 {
				other = win.sides[i]
			}
			on, _ := other.n.Normalize()
			sp = sidePlane{n: gn.Sub(on), o: win.corners[i]}
			// The contact points near the corner lie by G's half-plane; the next corner lies on the half-plane
			// past it.
			ref = win.corners[i+1]
		case i == 0 || i == nc-1:
			sp = sidePlane{n: axis.Cross(perp(inner[i])), o: pa}
			// At a circle seam the end sector is the seam plane Π, which holds the corner and W_J.
			jk := k
			if i == 0 {
				jk = (k + n - 1) % n
			}
			if jk < len(ch.seams) && ch.seams[jk].kind == seamCircle {
				sp = sidePlane{n: ch.seams[jk].axis, o: ch.seams[jk].centre}
			}
		default:
			sp = sidePlane{n: win.sides[i-1].n.Cross(win.sides[i].n).Cross(axis), o: win.corners[i]}
		}
		if (sp.at(ref) < 0) != (i == nc-1) {
			sp.n = sp.n.Scale(-1)
		}
		win.sectors = append(win.sectors, sp)
	}
	win.leftIn = leftInside(win, inner, pa, true, axis)
	if err := r.proveMargins(win, cs, 1); err != nil {
		return err
	}
	facets := facetsOfFace(r.fp.FaceOf, win.face)
	loops, err := boundaryLoops(r.fp.Tris, facets)
	if err != nil {
		return err
	}
	extra := slices.Clone(inner)
	for _, v := range r.oldHeld(k) {
		extra = append(extra, r.verts[v])
	}
	grow := 4 * margin
	if win.hasClose {
		win.splitClosing(r.verts)
	}
	near := r.windowFacets(facets, win, extra, grow+0.5)
	if err := r.checkClear(win, near, grow); err != nil {
		return err
	}
	ring, err := r.clipByWindow(win, near, loops, plan.replaced, r.slack)
	if err != nil {
		return err
	}
	plan.walls[k], plan.wallRings[k], plan.wallCorners[k] = win, ring, cs
	if win.hasClose {
		return r.closeWall(plan, k)
	}
	return nil
}

// leftInside reports whether the window's inside lies left of its corners' order seen from outside the surface:
// at the middle side, the turn from the side's direction to the inside point has the sign of the outward normal.
func leftInside(win *chainWindow, inner []r3.Vec, centre r3.Vec, cylinder bool, axis r3.Vec) bool {
	g := win.span() / 2
	if win.hasClose && g == win.close {
		g = (g + 1) % win.span()
	}
	q0, q1 := win.corners[g], win.corners[(g+1)%len(win.corners)]
	out := q0.Sub(centre)
	if cylinder {
		out = out.Sub(axis.Scale(out.Dot(axis)))
	}
	in := inner[g].Add(inner[(g+1)%len(inner)]).Scale(0.5).Sub(q0)
	return q1.Sub(q0).Cross(in).Dot(out) > 0
}

// marginPiece is one member's part of a side's sector: its station range.
type marginPiece struct {
	k      int
	u0, u1 intervaljet.Interval
}

// sidePieces are the members' station ranges between two corners: one member's, or the end of one and the start
// of the next across a junction.
func (r *chainRewrite) sidePieces(a, b cornerAt) []marginPiece {
	if a.k == b.k {
		return []marginPiece{{a.k, a.u, b.u}}
	}
	out := []marginPiece{{a.k, a.u, r.strips[a.k].u1}}
	start := r.strips[b.k].u0
	if b.u != start {
		out = append(out, marginPiece{b.k, start, b.u})
	}
	return out
}

// edgeCurves are the members' base pieces of their old boundaries, each with its junction vertices at its junction
// stations and, at an open end, the corner V_e at the row's root on the end plane (oldBoundaryOf).
func (r *chainRewrite) edgeCurves() ([]spherepipe.Curve, bool) {
	olds, ok := r.oldBoundaries()
	if !ok {
		return nil, false
	}
	out := make([]spherepipe.Curve, len(olds))
	for k, ob := range olds {
		out[k] = ob.base
	}
	return out, true
}

// proveMargins proves that each side keeps its contact curve (row 0 on the base, row m on a wall: which) strictly
// inside the window over the side's sector, the station range between its two corners, and the member's old
// boundary (oldBoundaryOf) over that range widened by a station cell, the base piece on the base and each wall piece
// on a wall (D6.2), else D7 row 21. The sector planes hold the float points of the
// edge and the contact curve at their stations (E(u_k) and T1(u_k) on the base, T2(u_k) and the axis direction on a
// wall), so each curve enters a sector within rounding of its corner's station; the edge's one-cell widening covers
// that rounding. A closing end plane's side holds neither curve's piece: the end column's root on it ends both.
func (r *chainRewrite) proveMargins(win *chainWindow, cs []cornerAt, which int) error {
	ch := r.ch
	olds, ok := r.oldBoundaries()
	if !ok {
		return errWindow(win.face)
	}
	row := 0
	if which == 1 {
		row = len(r.rows) - 1
	}
	inside := func(c spherepipe.Curve, side sidePlane, u0, u1 intervaljet.Interval) bool {
		for _, pieces := range []int{2, 8, 32} {
			_, hi, ok := spherepipe.SideDistance(c, side.n, side.o, u0, u1, pieces)
			if ok && hi < 0 {
				return true
			}
		}
		return false
	}
	for g := range win.span() {
		if win.hasClose && g == win.close {
			continue
		}
		side := win.sides[g]
		for _, p := range r.sidePieces(cs[g], cs[(g+1)%len(cs)]) {
			m, s := ch.members[p.k], r.strips[p.k]
			if !inside(m.pipe.Contact(which), side, p.u0, p.u1) {
				return errWindow(win.face)
			}
			lo, hi := s.rangeAt(row)
			cell := (midpointOf(hi) - midpointOf(lo)) / float64(len(s.grid)-1)
			e0 := intervaljet.Point(max(lo.Lo, intervaljet.Down(p.u0.Lo-cell)))
			e1 := intervaljet.Point(min(hi.Hi, intervaljet.Up(p.u1.Hi+cell)))
			if which == 0 {
				if !inside(olds[p.k].base, side, e0, e1) {
					return errWindow(win.face)
				}
				continue
			}
			// An empty widened range leaves no curve to check: refuse, as SideDistance does over it.
			if e0.Lo > e1.Hi {
				return errWindow(win.face)
			}
			// On a wall, each wall piece of the old boundary over its part of the widened range.
			for _, wp := range olds[p.k].wall {
				w0 := intervaljet.Point(max(e0.Lo, wp.u0.Lo))
				w1 := intervaljet.Point(min(e1.Hi, wp.u1.Hi))
				// A piece whose part of the range is empty or one point leaves no curve to check: the neighbouring
				// piece covers the point.
				if w0.Lo >= w1.Hi {
					continue
				}
				if !inside(wp.curve, side, w0, w1) {
					return errWindow(win.face)
				}
			}
		}
	}
	return nil
}
