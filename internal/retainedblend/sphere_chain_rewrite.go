package retainedblend

import (
	"context"
	"errors"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/spherepipe"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// The rewrite of a sphere chain (agent-docs/modify-design.md Part E §4.11, D6): the strip of exact pipes joined at
// the junctions, the base and every cylinder wall cut out of its window with a band to its contact ring, and every
// plane wall triangulated again from its loops. An open chain's ends (sphere_chain_end.go) close the strip with an
// end column on each end plane, close the windows on it and rebuild each end plane with the cap it takes.

// maxDoubling is how many times a member's stations are doubled while its proven chord exceeds 2τ (D3).
const maxDoubling = 3

// windowTurns is how many times the windows' margins grow, by 1/64 each, while a held vertex falls within clipTol of
// a side (D6.2). Each turn also moves every window corner away from the junctions the fraction windowShifts[turn]
// through its station cell: a corner held at a station can sit on a held edge whatever its margin, as on a meridian
// of a revolved sphere's mesh at a symmetric member's middle station. The base's corner at each junction's station
// and each wall's seam corners stay where they are.
const windowTurns = 8

var windowShifts = [windowTurns + 1]float64{0, 0.5, 0.25, 0.75, 0.125, 0.625, 0.375, 0.875, 0.0625}

// blendSphereChains applies rewriteSphereChain per chain on the evolving body, with findSphereChain before every
// chain after the first.
func blendSphereChains(ctx context.Context, env topo.Env, b *topo.Body, fp facetedrecord.Payload,
	chains []sphereChain, rho float64) (*topo.Body, error) {
	cur, curFP := b, fp
	for ci, ch := range chains {
		faceIndex := faceIndexOf(cur)
		if ci > 0 {
			var err error
			if ch, err = findSphereChain(cur, curFP, ch, rho, faceIndex); err != nil {
				return nil, err
			}
		}
		next, err := rewriteSphereChain(ctx, env, curFP, ch, rho, faceIndex)
		if err != nil {
			return nil, err
		}
		cur = next
		var ok bool
		if curFP, ok = next.Payload.(facetedrecord.Payload); !ok {
			return nil, fmt.Errorf("%w: the blended body lost its payload", decaderr.ErrBooleanFailed)
		}
	}
	return cur, nil
}

// memberStrip is one member's strip: its stations, its end columns at an open chain's ends, the vertex of each
// column and row, and its proof.
type memberStrip struct {
	// u0 and u1 are the member's parameters at its junctions, at its start and end; the side of an open end is
	// unused.
	u0, u1   intervaljet.Interval
	stations []intervaljet.Interval
	// start is the end column before the first station of an open chain's first member, end the one after the
	// last station of its last member.
	start, end *spherepipe.EndColumn
	// grid[i][j] is the vertex of column i and row j: the start column's fan from its end point in, the stations,
	// then the end column's fan out to its end point.
	grid  [][]int
	proof spherepipe.Proof
}

// first is the grid column of the first station.
func (s memberStrip) first() int {
	if s.start == nil {
		return 0
	}
	return s.start.Fan
}

// colU is the station parameter of grid column i at row j: a station's, or a fan column's at that row.
func (s memberStrip) colU(i, j int) intervaljet.Interval {
	f := s.first()
	switch {
	case i < f:
		return s.start.Station(f-i, j)
	case i-f < len(s.stations):
		return s.stations[i-f]
	}
	return s.end.Station(i-f-len(s.stations)+1, j)
}

// rangeAt is the member's parameters at its first and last columns at row j: its junctions' U, or at an open end
// the row's root on the end plane.
func (s memberStrip) rangeAt(j int) (intervaljet.Interval, intervaljet.Interval) {
	return s.colU(0, j), s.colU(len(s.grid)-1, j)
}

// endChord is the larger end-curve chord of the member's end columns, zero for a member with none.
func (s memberStrip) endChord() float64 {
	c := 0.0
	for _, col := range []*spherepipe.EndColumn{s.start, s.end} {
		if col != nil {
			c = max(c, col.Chord)
		}
	}
	return c
}

// endEps bounds from above, at the member's end columns, the distance from each part of the held surface to the
// exact one and back (Claim F′, "Ends"), zero for a member with none. Between a column's end edge, the chord between
// two rows' end points, and the end curve on G, the exact surface is a sliver of the pipe where the end curve bulges
// past the edge's parameter chord, and the held one a sliver of a fan triangle where it falls short. A pipe point of
// the sliver lies within Sliver of the end curve's point at its row parameter, which lies within Chord of the end
// edge; a held point lies within the strip's proven chord of the pipe at its parameters, which lies within Sliver of
// the end curve. G's rebuilt facets past the end curve lie within Chord of it.
func (s memberStrip) endEps() float64 {
	c := 0.0
	for _, col := range []*spherepipe.EndColumn{s.start, s.end} {
		if col != nil {
			c = max(c, proofbound.AbsSumUpper(max(col.Chord, s.proof.Chord), col.Sliver))
		}
	}
	return c
}

// chainRewrite is one chain's rewrite in progress.
type chainRewrite struct {
	*work
	ch     sphereChain
	rho    float64
	tau    float64
	slack  float64
	rows   []float64
	strips []memberStrip
	// sign is the chain's Jacobian sign.
	sign int
	// exactBound is the bound of each contact-ring vertex from its surface: its member's sample, and a junction's
	// gap.
	exactBound map[int]float64
	epsStrip   float64
	faceIndex  map[*topo.Face]int
	// movedFace is the face whose window last asked to move (errWindowMoves): D7 row 21 names it.
	movedFace int
}

// junctionPoint is F at row t of the junction's characteristic circle, from its centre and contact directions with
// F's float formula (spherepipe.Member.Point's rule).
func junctionPoint(j spherepipe.Junction, rho, t float64) r3.Vec {
	b := j.A1.Add(j.A2)
	b = b.Scale(1 / b.Len())
	var v r3.Vec
	if t <= 0.5 {
		v = j.A1.Scale(1 - 2*t).Add(b.Scale(2 * t))
	} else {
		v = b.Scale(2 - 2*t).Add(j.A2.Scale(2*t - 1))
	}
	return j.Centre.Add(v.Scale(rho / v.Len()))
}

// rewriteSphereChain fillets one planned chain and builds the body.
func rewriteSphereChain(ctx context.Context, env topo.Env, fp facetedrecord.Payload, ch sphereChain, rho float64,
	faceIndex map[*topo.Face]int) (*topo.Body, error) {
	r := &chainRewrite{
		work: &work{fp: fp, cuts: map[[2]int]int{}, seam: map[[2]int][]int{}},
		ch:   ch, rho: rho, tau: math.Ldexp(rho, -10), slack: ch.slack,
		exactBound: map[int]float64{}, faceIndex: faceIndex,
	}
	r.verts = slices.Clone(fp.Verts)
	r.beta = slices.Clone(fp.VertexBound)
	if err := r.buildStrip(ctx); err != nil {
		return nil, err
	}
	var plan *chainWindows
	var err error
	for turn := 0; turn <= windowTurns; turn++ {
		mark := r.snapshot()
		plan, err = r.cutWindows(1+float64(turn)/64, windowShifts[turn])
		if err == nil {
			break
		}
		r.restore(mark)
		if !errors.Is(err, errWindowMoves) {
			return nil, err
		}
	}
	if err != nil {
		return nil, errWindow(r.movedFace)
	}
	return r.finish(ctx, env, plan)
}

// buildStrip emits the strip's vertices and proves each member (D3, D6.1): the rows from the widest section angle
// over the chain, the junction vertices once, each member's stations and end columns, doubled while its chord
// exceeds both 2τ and its end columns' end-curve chord, which the rows set and no doubling lowers.
func (r *chainRewrite) buildStrip(ctx context.Context) error {
	ch := r.ch
	n := len(ch.members)
	phiStar := 0.0
	r.strips = make([]memberStrip, n)
	for k, m := range ch.members {
		s := &r.strips[k]
		s.u0, s.u1 = ch.memberRange(k)
		// An end member's φ range reaches past every root of its end column (EndReach).
		lo, hi := s.u0, s.u1
		if k == 0 && !ch.closed {
			u, err := m.pipe.EndReach(ch.ends[0].plane, s.u1, true)
			if err != nil {
				return err
			}
			lo = intervaljet.Point(u)
		}
		if k == n-1 && !ch.closed {
			u, err := m.pipe.EndReach(ch.ends[1].plane, s.u0, false)
			if err != nil {
				return err
			}
			hi = intervaljet.Point(u)
		}
		phi, err := m.pipe.PhiMax(lo, hi)
		if err != nil {
			return err
		}
		phiStar = max(phiStar, phi)
	}
	rows, err := spherepipe.Rows(phiStar)
	if err != nil {
		return err
	}
	r.rows = rows
	mr := len(rows) - 1
	jv := make([][]int, len(ch.joins))
	for k, jn := range ch.joins {
		jv[k] = make([]int, mr+1)
		for j, t := range rows {
			jv[k][j] = r.vertex(junctionPoint(jn, r.rho, t), 0)
		}
	}
	column := func(at func(j int) r3.Vec) []int {
		col := make([]int, mr+1)
		for j := range rows {
			col[j] = r.vertex(at(j), 0)
		}
		return col
	}
	fan := func(m chainMember, c *spherepipe.EndColumn, i int) []int {
		return column(func(j int) r3.Vec {
			if i == c.Fan {
				return c.Points[j]
			}
			return m.pipe.Point(c.Station(i, j).Lo, rows[j])
		})
	}
	for k, m := range ch.members {
		s := &r.strips[k]
		for d := 0; ; d++ {
			var start, end *spherepipe.EndColumn
			lo, hi := s.u0, s.u1
			if k == 0 && !ch.closed {
				col, err := m.pipe.EndColumn(ch.ends[0].plane, rows, s.u1, r.tau, d, true)
				if err != nil {
					return err
				}
				start, lo = &col, intervaljet.Point(col.Last)
			}
			if k == n-1 && !ch.closed {
				col, err := m.pipe.EndColumn(ch.ends[1].plane, rows, s.u0, r.tau, d, false)
				if err != nil {
					return err
				}
				end, hi = &col, intervaljet.Point(col.Last)
			}
			st, err := m.pipe.Stations(lo, hi, r.tau, d)
			if err != nil {
				return err
			}
			try := memberStrip{u0: s.u0, u1: s.u1, stations: st, start: start, end: end}
			var grid [][]int
			if start != nil {
				for i := start.Fan; i >= 1; i-- {
					grid = append(grid, fan(m, start, i))
				}
			}
			for i, u := range st {
				switch {
				case i == 0 && start == nil:
					grid = append(grid, jv[(k+len(ch.joins)-1)%len(ch.joins)])
				case i == len(st)-1 && end == nil:
					grid = append(grid, jv[k])
				default:
					grid = append(grid, column(func(j int) r3.Vec { return m.pipe.Point(u.Lo, rows[j]) }))
				}
			}
			if end != nil {
				for i := 1; i <= end.Fan; i++ {
					grid = append(grid, fan(m, end, i))
				}
			}
			try.grid = grid
			// A grid the doubling will discard stops at its chord, before its areas.
			enough := max(2*r.tau, try.endChord())
			chordMax := math.Inf(1)
			if d < maxDoubling {
				chordMax = enough
			}
			first := try.first()
			p, full, err := spherepipe.ProveWithin(ctx, m.pipe, spherepipe.Grid{Stations: st, Rows: rows, Start: start,
				End: end}, r.sign, func(i, j int) r3.Vec { return r.verts[grid[first+i][j]] }, chordMax)
			if err != nil {
				return err
			}
			if !full {
				continue
			}
			try.proof = p
			*s = try
			if p.Chord <= enough || d == maxDoubling {
				break
			}
		}
		if err := phiCovered(k, s.proof, phiStar); err != nil {
			return err
		}
		r.sign = s.proof.Sign
	}
	// Each strip vertex takes its member's chord; a junction's the larger of its two members' plus its gap.
	for k, s := range r.strips {
		for i, col := range s.grid {
			for j, v := range col {
				b := s.proof.Chord
				sample := s.proof.Sample
				jk, other := -1, memberStrip{}
				switch {
				case i == 0 && s.start == nil:
					// Column 0 is junction k−1, shared with member k−1.
					jk, other = (k+n-1)%n, r.strips[(k+n-1)%n]
				case i == len(s.grid)-1 && s.end == nil:
					// The last column is junction k, shared with member k+1.
					jk, other = k, r.strips[(k+1)%n]
				}
				if jk >= 0 {
					b = proofbound.AbsSumUpper(max(b, other.proof.Chord), ch.joins[jk].Gap)
					sample = proofbound.AbsSumUpper(max(sample, other.proof.Sample), ch.joins[jk].Gap)
				}
				r.beta[v] = max(r.beta[v], b)
				r.epsStrip = max(r.epsStrip, r.beta[v])
				if j == 0 || j == mr {
					r.exactBound[v] = max(r.exactBound[v], sample)
				}
			}
		}
	}
	return nil
}

// phiCovered refuses member k's proof when its cells' section angle may exceed φ*, the widest angle the chain's rows
// were built for (D3), with D7 row 17's "has no enclosure" text naming the widest cell. A NaN bound refuses too.
func phiCovered(k int, p spherepipe.Proof, phiStar float64) error {
	if p.PhiHi <= phiStar {
		return nil
	}
	return fmt.Errorf("%w: the sphere chain's member %d cell at station %d has no enclosure", decaderr.ErrUnsupported,
		k, p.PhiStation)
}

// workMark is the state of the work a failed window attempt rolls back to.
type workMark struct {
	verts, out, removed int
	beta                []float64
	planeVol            float64
	seam                map[[2]int][]int
}

func (r *chainRewrite) snapshot() workMark {
	seam := make(map[[2]int][]int, len(r.seam))
	for k, v := range r.seam {
		seam[k] = slices.Clone(v)
	}
	return workMark{verts: len(r.verts), out: len(r.out), removed: len(r.removed), beta: slices.Clone(r.beta),
		planeVol: r.planeVol, seam: seam}
}

func (r *chainRewrite) restore(m workMark) {
	r.verts, r.beta = r.verts[:m.verts], m.beta
	r.out, r.outSrc, r.removed = r.out[:m.out], r.outSrc[:m.out], r.removed[:m.removed]
	r.planeVol = m.planeVol
	r.seam = m.seam
}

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
	for _, m := range ch.members {
		for _, v := range m.held {
			plan.replaced[v] = true
		}
		plan.wallFaces[r.faceIndex[m.wall]] = true
	}
	// The seam corners, made once per junction and shared by both walls' loops.
	plan.corners = make([]int, len(ch.joins))
	for k, jn := range ch.joins {
		q := jn.Wall.Add(jn.Corner.Sub(jn.Wall).Scale(f))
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
		if err := r.rebuildPlane(plan, k); err != nil {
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

// seamRun lists the held vertices of junction k's seam from its edge vertex up to, not including, the first one
// past the corner q: on both walls' boundaries, within their bounds plus slack of the seam line, and not before
// the edge vertex by more than that.
func (r *chainRewrite) seamRun(k, q int) []int {
	seam := r.ch.seams[k]
	e := r.verts[seam.vertex]
	along := r.verts[q].Sub(e).Dot(seam.dir)
	var out []int
	n := len(r.ch.members)
	for _, m := range []chainMember{r.ch.members[k], r.ch.members[(k+1)%n]} {
		for _, t := range facetsOfFace(r.fp.FaceOf, r.faceIndex[m.wall]) {
			for _, v := range r.fp.Tris[t] {
				p := r.verts[v]
				tol := proofbound.AbsSumUpper(r.beta[v], r.slack)
				if distToLine(p, seam.g0, seam.dir) > tol {
					continue
				}
				s := p.Sub(e).Dot(seam.dir) * math.Copysign(1, along)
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
// base's boundary, and the end planes are its end sectors.
func (r *chainRewrite) baseWindow(plan *chainWindows, f, shift float64) error {
	ch := r.ch
	S, R := ch.sphere.Centre, ch.sphere.Radius
	gamma := r.rho * windowMargin * f / R
	M := len(plan.stations)
	win := &chainWindow{face: r.faceIndex[ch.base], closed: ch.closed, ends: [2]int{-1, -1}, centre: S}
	edges, ok := r.edgeCurves(0)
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
	for _, m := range ch.members {
		for _, v := range m.held {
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
// through the seams. With shift s every interior corner moves the fraction s through its station cell.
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
	for _, v := range m.held {
		extra = append(extra, r.verts[v])
	}
	grow := 4 * margin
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

// edgeCurves are the members' edge pieces for contact row j (0 on the base, m on a wall), each reparametrized so
// that its junction vertices fall at its junction stations and, at an open end, the corner V_e at the row's root
// on the end plane (spherepipe.Member.Edge).
func (r *chainRewrite) edgeCurves(which int) ([]spherepipe.Curve, bool) {
	ch := r.ch
	n := len(ch.members)
	row := 0
	if which == 1 {
		row = len(r.rows) - 1
	}
	out := make([]spherepipe.Curve, n)
	for k, m := range ch.members {
		s := r.strips[k]
		var eu [2]intervaljet.Interval
		var ok [2]bool
		if s.start != nil {
			eu[0], ok[0] = r.endEdgeParam(k, 0)
		} else {
			eu[0], ok[0] = r.edgeParam(k, (k+n-1)%n)
		}
		if s.end != nil {
			eu[1], ok[1] = r.endEdgeParam(k, 1)
		} else {
			eu[1], ok[1] = r.edgeParam(k, k)
		}
		if !ok[0] || !ok[1] {
			return nil, false
		}
		su0, su1 := s.rangeAt(row)
		out[k] = m.pipe.Edge(eu[0], eu[1], su0, su1)
	}
	return out, true
}

// proveMargins proves that each side keeps its contact curve (row 0 on the base, row m on a wall: which) strictly
// inside the window over the side's sector, the station range between its two corners, and the member's edge piece
// over that range widened by a station cell (D6.2), else D7 row 21. The sector planes hold the float points of the
// edge and the contact curve at their stations (E(u_k) and T1(u_k) on the base, T2(u_k) and the axis direction on a
// wall), so each curve enters a sector within rounding of its corner's station; the edge's one-cell widening covers
// that rounding. A closing end plane's side holds neither curve's piece: the end column's root on it ends both.
func (r *chainRewrite) proveMargins(win *chainWindow, cs []cornerAt, which int) error {
	ch := r.ch
	edges, ok := r.edgeCurves(which)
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
			if !inside(edges[p.k], side, e0, e1) {
				return errWindow(win.face)
			}
		}
	}
	return nil
}

// edgeParam encloses member k's own station parameter at junction jk's edge vertex E_J, where the seam meets the
// base (agent-docs/modify-design.md Part E §4.11, "Edge parameters"): Param of the float root e nearest the held
// vertex, widened by the angle the distance from e to E_J can turn about the member's axis. ok is false when the
// seam meets the base too nearly tangentially for its rounding, the held vertex cannot tell the two roots apart, or
// the widening reaches past |u| = 1.
//
// L is the seam line g + s·â from the walls' tags, enclosed in intervals; the member's seam line L_m lies parallel
// to it within the seam's gap (exactly on it for the plane). The distance δ from e to L_m is at most e's enclosed
// distance from L plus the gap. With F the foot of e on L_m and P = (e − S)·â = (F − S)·â, the roots of
// |F + s·â − S| = R_s are s = −P ± √(P² − f), where |f| = ||F − S|² − R_s²| is at most
// K = ||e − S|² − R_s²| + 2δ·|e − S| + δ². When P² > K the root nearest F, E_J, lies at |s| ≤ K/(|P| + √(P² − K)):
// the seam's error amplified by about R_s/|(E_J − S)·â|, which grows as the seam meets the sphere at a shallow
// angle. The other root lies at least |P| + √(P² − K) − δ from e, so E_J is the root nearest the held vertex
// unless that vertex is too far from e to tell, which refuses. E_J − e is s·â less e's offset from L_m, so its part
// normal to the member's axis is at most δ on the cylinder (whose axis is â) and √(δ² + s²) on the plane: Δ.
// Points Δ apart, at least ρ = dist(e, axis) − Δ from the axis, turn by at most 2·asin(Δ/(2ρ)) ≤
// Δ/(ρ·√(1 − (Δ/(2ρ))²)), and |du| ≤ |dθ| while |u| ≤ 1.
func (r *chainRewrite) edgeParam(k, jk int) (intervaljet.Interval, bool) {
	ch := r.ch
	n := len(ch.members)
	seam := ch.seams[jk]
	held := r.verts[seam.vertex]
	q := seam.g0.Sub(ch.sphere.Centre)
	b := q.Dot(seam.dir)
	disc := b*b - (q.Dot(q) - ch.sphere.Radius*ch.sphere.Radius)
	if !(disc >= 0) {
		return intervaljet.Interval{}, false
	}
	root := math.Sqrt(disc)
	e, best := r3.Vec{}, math.Inf(1)
	for _, t := range []float64{-b + root, -b - root} {
		p := seam.g0.Add(seam.dir.Scale(t))
		if d := p.Sub(held).Len(); d < best {
			e, best = p, d
		}
	}
	// The seam line L from the walls' tags: g = p_a − (n·(p_a − o))·n/(n·n) along â (D1.4).
	pl, cy := ch.members[jk].spec, ch.members[(jk+1)%n].spec
	if pl.Kind == spherepipe.CylinderWall {
		pl, cy = cy, pl
	}
	nv, pa := ivecOf(pl.Dir), ivecOf(cy.Point)
	kq, ok0 := ivDot(nv, pa.sub(ivecOf(pl.Point))).Div(ivDot(nv, nv))
	hat, ok1 := ivecOf(cy.Dir).unit()
	if !ok0 || !ok1 {
		return intervaljet.Interval{}, false
	}
	g := pa.sub(nv.scale(kq))
	u, _, ok := r.lineRootParam(k, g, hat, seam.gap, e, held, cy.Point, nv)
	return u, ok
}

// lineRootParam is edgeParam's enclosure for member k from the line g + s·â (g and the unit â enclosed from the
// tags), the gap by which the member's own line may stand off it, the float root e of the line on the base nearest
// the held vertex, the axis point of the line's cylinder and, for a plane member, the plane's normal nv. It also
// returns an upper bound of the distance from e to the exact root, √(δ² + s²).
func (r *chainRewrite) lineRootParam(k int, g, hat ivec, gap float64, e, held, cyPoint r3.Vec,
	nv ivec) (intervaljet.Interval, float64, bool) {
	ch := r.ch
	ev, sv := ivecOf(e), ivecOf(ch.sphere.Centre)
	es := ev.sub(sv)
	off, ok2 := ev.sub(g).offAxis(hat)
	pv := ivDot(es, hat)
	if !ok2 || !(pv.Lo > 0 || pv.Hi < 0) {
		return intervaljet.Interval{}, 0, false
	}
	delta := proofbound.AbsSumUpper(off.Hi, gap)
	ee := ivDot(es, es)
	eLen, _ := ee.Sqrt()
	f := ee.Sub(intervaljet.Point(ch.sphere.Radius).Sq())
	bigK := proofbound.AbsSumUpper(f.Abs(), proofbound.ProductUpper(proofbound.ProductUpper(2, delta), eLen.Hi),
		proofbound.ProductUpper(delta, delta))
	p := min(math.Abs(pv.Lo), math.Abs(pv.Hi))
	rad := intervaljet.Point(p).Sq().Sub(intervaljet.Point(bigK))
	if !(rad.Lo > 0) {
		return intervaljet.Interval{}, 0, false
	}
	radRoot, _ := rad.Sqrt()
	near := intervaljet.Point(p).Add(radRoot).Lo
	s := intervaljet.Up(bigK / near)
	// Δ on the plane, and the whole distance from e to E_J: √(δ² + s²).
	full, _ := intervaljet.Point(delta).Sq().Add(intervaljet.Point(s).Sq()).Sqrt()
	// E_J is also the root nearest the held vertex: the other lies at least |P| + √(P² − K) − δ from e.
	toHeld, _ := ivDot(ivecOf(held).sub(ev), ivecOf(held).sub(ev)).Sqrt()
	if !(proofbound.AbsSumUpper(toHeld.Hi, toHeld.Hi, full.Hi) < intervaljet.Down(near-delta)) {
		return intervaljet.Interval{}, 0, false
	}
	m := ch.members[k]
	shift := delta
	axisPoint, axis := cyPoint, hat
	if m.spec.Kind == spherepipe.PlaneWall {
		shift = full.Hi
		var ok bool
		if axis, ok = nv.unit(); !ok {
			return intervaljet.Interval{}, 0, false
		}
		axisPoint = ch.sphere.Centre
	}
	dist, ok3 := ev.sub(ivecOf(axisPoint)).offAxis(axis)
	rho := intervaljet.Down(dist.Lo - shift)
	u := m.pipe.Param(e)
	if !ok3 || !(rho > 0) || !u.FiniteOrdered() {
		return intervaljet.Interval{}, 0, false
	}
	half, ok4 := intervaljet.Point(shift).Div(intervaljet.Point(rho).Add(intervaljet.Point(rho)))
	// cosHalf² = 1 − (Δ/(2ρ))², the cosine of the largest half-turn.
	cosHalf2 := intervaljet.Point(1).Sub(intervaljet.Point(half.Hi).Sq())
	if !ok4 || !(cosHalf2.Lo > 0) {
		return intervaljet.Interval{}, 0, false
	}
	cosHalf, _ := cosHalf2.Sqrt()
	wd := intervaljet.Up(shift / intervaljet.Point(rho).Mul(cosHalf).Lo)
	out := intervaljet.Interval{Lo: intervaljet.Down(u.Lo - wd), Hi: intervaljet.Up(u.Hi + wd)}
	if !out.FiniteOrdered() || !(out.Lo > -1 && out.Hi < 1) {
		return intervaljet.Interval{}, 0, false
	}
	return out, full.Hi, true
}

// ivec is a vector of intervals: edgeParam's enclosures of tag-exact points and directions.
type ivec [3]intervaljet.Interval

func ivecOf(v r3.Vec) ivec {
	return ivec{intervaljet.Point(v.X), intervaljet.Point(v.Y), intervaljet.Point(v.Z)}
}

func (a ivec) sub(b ivec) ivec { return ivec{a[0].Sub(b[0]), a[1].Sub(b[1]), a[2].Sub(b[2])} }

func (a ivec) add(b ivec) ivec { return ivec{a[0].Add(b[0]), a[1].Add(b[1]), a[2].Add(b[2])} }

func (a ivec) cross(b ivec) ivec {
	return ivec{
		a[1].Mul(b[2]).Sub(a[2].Mul(b[1])),
		a[2].Mul(b[0]).Sub(a[0].Mul(b[2])),
		a[0].Mul(b[1]).Sub(a[1].Mul(b[0])),
	}
}

func (a ivec) scale(k intervaljet.Interval) ivec { return ivec{a[0].Mul(k), a[1].Mul(k), a[2].Mul(k)} }

func ivDot(a, b ivec) intervaljet.Interval { return intervaljet.Dot3V(a, b) }

// unit encloses a/|a|; ok is false when |a| may be zero.
func (a ivec) unit() (ivec, bool) {
	l, ok := ivDot(a, a).Sqrt()
	if !ok || !(l.Lo > 0) {
		return ivec{}, false
	}
	var out ivec
	for i := range 3 {
		out[i], _ = a[i].Div(l)
	}
	return out, true
}

// offAxis encloses the length of a's part normal to the unit direction enclosed by axis, read from that part's
// coordinates so that a short part keeps a narrow enclosure.
func (a ivec) offAxis(axis ivec) (intervaljet.Interval, bool) {
	along := ivDot(a, axis)
	perp := a.sub(axis.scale(along))
	l, ok := ivDot(perp, perp).Sqrt()
	return l, ok && l.FiniteOrdered()
}

// rebuildPlane triangulates member k's plane wall again from its loops (D6.5): the held run from one junction's
// corner Q_J down its seam, along the edge and up the other seam to Q_J′ gives way to Q_J, W_J, the member's
// row-m vertices, W_J′ and Q_J′.
func (r *chainRewrite) rebuildPlane(plan *chainWindows, k int) error {
	ch := r.ch
	n := len(ch.members)
	mr := len(r.rows) - 1
	m := ch.members[k]
	g, ok := retainedPlane(m.wall)
	if !ok {
		return fmt.Errorf("%w: the sphere chain's plane wall changed kind", decaderr.ErrUnsupported)
	}
	fl, err := r.faceLoops(r.faceIndex[m.wall], &g)
	if err != nil {
		return err
	}
	order := m.inOrder()
	held := map[int]bool{}
	for _, v := range m.held {
		held[v] = true
	}
	jPrev, jNext := (k+n-1)%n, k
	v0, v1 := ch.seams[jPrev].vertex, ch.seams[jNext].vertex
	if order[0] != v0 || order[len(order)-1] != v1 {
		return errReach()
	}
	onSeam := func(jk int) func(int) bool {
		seam := ch.seams[jk]
		return func(v int) bool {
			return distToLine(r.verts[v], seam.g0, seam.dir) <= proofbound.AbsSumUpper(r.beta[v], r.slack)
		}
	}
	run, err := r.locateBy(fl, v0, v1, func(v int) bool { return held[v] }, [2]func(int) bool{onSeam(jPrev), onSeam(jNext)})
	if err != nil {
		return err
	}
	var rem [2][]int
	for i, jk := range []int{jPrev, jNext} {
		chain := run.chain[i]
		q := r.verts[plan.corners[jk]]
		e := r.verts[ch.seams[jk].vertex]
		dir := q.Sub(e)
		reach := dir.Len()
		dir = dir.Scale(1 / reach)
		last := chain[len(chain)-1]
		if !(r.verts[last].Sub(e).Dot(dir) > reach+proofbound.AbsSumUpper(r.beta[last], r.slack)) {
			return errReach()
		}
		for _, v := range chain {
			a := r.verts[v].Sub(e).Dot(dir)
			if math.Abs(a-reach) <= clipTol {
				return errWindowMoves
			}
			if a < reach {
				rem[i] = append(rem[i], v)
			}
		}
	}
	s := r.strips[k]
	seq := []int{plan.corners[jPrev]}
	for i := range s.grid {
		seq = append(seq, s.grid[i][mr])
	}
	seq = append(seq, plan.corners[jNext])
	loops, err := replaceRun(fl, run, [2]int{v0, v1}, rem, [2]sideKind{trims, trims}, seq)
	if err != nil {
		return err
	}
	if err := r.retriangulate(g.n, loops, fl.group); err != nil {
		return err
	}
	r.removed = append(r.removed, fl.facets...)
	return nil
}

// finish emits the strip, bounds every new vertex, checks the reach and the strip's clearance, encloses the exact
// area change and builds the body (D6.1, D6.6-D6.9).
func (r *chainRewrite) finish(ctx context.Context, env topo.Env, plan *chainWindows) (*topo.Body, error) {
	ch := r.ch
	fp := r.fp
	mr := len(r.rows) - 1
	groups := slices.Clone(fp.Groups)
	touched := []*topo.Face{ch.base}
	for _, m := range ch.members {
		touched = append(touched, m.wall)
	}
	for _, end := range ch.ends {
		if end != nil {
			touched = append(touched, end.g)
		}
	}
	for _, f := range touched {
		g, err := r.groupOf(facetsOfFace(fp.FaceOf, r.faceIndex[f]))
		if err != nil {
			return nil, err
		}
		groups[g].HasCentroid = false
		groups[g].Centroid = measurement.VecMeasurement{}
	}
	// The strip: one blend group per member, a ring member's tagged with its torus.
	stripFrom := len(r.out)
	flip := r.sign > 0
	for _, m := range ch.members {
		g := facetedrecord.Group{
			Origins: []provenance.Ref{{Producer: env.Ref, Role: fmt.Sprintf("fillet(%d)", m.ord)}},
			Source:  facetedrecord.BlendSource(env.Ref, m.ord),
		}
		if centre, axis, major, minor, ok := m.pipe.TorusTag(); ok {
			g.Surface = surfacegeom.Torus{Center: centre, Axis: axis, Major: units.Millimeters(major),
				Minor: units.Millimeters(minor)}
			g.Retained, g.Reversed = true, true
		}
		groups = append(groups, g)
	}
	for k, s := range r.strips {
		group := len(fp.Groups) + k
		for i := range len(s.grid) - 1 {
			for j := range mr {
				a, b := s.grid[i][j], s.grid[i+1][j]
				c, d := s.grid[i+1][j+1], s.grid[i][j+1]
				if a == b || c == d {
					return nil, refuseEndQuad()
				}
				for _, t := range [][3]int{{a, b, c}, {a, c, d}} {
					if flip {
						t[1], t[2] = t[2], t[1]
					}
					r.emit(t, group)
				}
			}
		}
	}
	// Every new vertex takes the largest bound of the pieces it may border; an end column's points also the
	// end curve's chord and the pipe's sliver past the end edge (endEps).
	eps := proofbound.AbsSumUpper(max(r.epsStrip, plan.epsBands), r.slack)
	for _, s := range r.strips {
		eps = max(eps, proofbound.AbsSumUpper(s.endEps(), r.slack))
	}
	for v := len(fp.Verts); v < len(r.verts); v++ {
		r.beta[v] = max(r.beta[v], eps)
	}
	if err := r.checkReach(plan, eps); err != nil {
		return nil, err
	}
	if err := r.checkStripClear(ctx, stripFrom, append(slices.Clone(plan.bands), plan.caps...)); err != nil {
		return nil, err
	}
	if err := r.clearOf(ctx, r.out[stripFrom:], r.out[stripFrom:], "the fillet", "the fillet's", nil); err != nil {
		return nil, err
	}
	trueLo, trueHi, blendHi, err := r.areas(ctx, plan)
	if err != nil {
		return nil, err
	}
	trueBand, err := r.bandsTrue(ctx, plan)
	if err != nil {
		return nil, err
	}
	// The caps' held and exact areas enter Claim F′ beside the strip's and the bands'.
	caps := 0.0
	for i, ec := range plan.ends {
		if ec == nil {
			continue
		}
		_, hi, held := r.endCap(plan, i)
		caps = proofbound.AbsSumUpper(caps, hi, held)
	}
	// The strip's held area enters the volume bound with its rounding, as zipBand's does.
	stripHeld, stripSlop := heldArea(r.verts, r.out[stripFrom:])
	areas := proofbound.AbsSumUpper(stripHeld, stripSlop, blendHi, plan.heldBand, trueBand, caps)
	return r.buildSphereChain(ctx, env, groups, trueLo, trueHi, eps, areas, r.faceIndex)
}

// refuseEndQuad is D7 row 16's refusal of a degenerate strip quad.
func refuseEndQuad() error {
	return fmt.Errorf("%w: the sphere chain's blend meets its end plane at a grazing angle", decaderr.ErrUnsupported)
}

// areas encloses the exact area change (D6.7): the blend added, each member's base patch between its edge and its
// contact T1 and its wall patch between the edge and T2 removed, up to its junctions or, at an open end, to the
// end column's roots on rows 0 and m, and each open end's lune and cap (endChange). It also returns the upper bound
// of the blend's exact area.
func (r *chainRewrite) areas(ctx context.Context, plan *chainWindows) (float64, float64, float64, error) {
	ch := r.ch
	mr := len(r.rows) - 1
	lo, hi := 0.0, 0.0
	blendHi := 0.0
	baseSurf := spherepipe.BaseSurface(ch.sphere)
	edges0, ok0 := r.edgeCurves(0)
	edges1, ok1 := r.edgeCurves(1)
	if !ok0 || !ok1 {
		return 0, 0, 0, errWindow(r.faceIndex[ch.base])
	}
	for k, m := range ch.members {
		s := r.strips[k]
		lo = intervaljet.Down(lo + s.proof.AreaLo)
		hi = intervaljet.Up(hi + s.proof.AreaHi)
		blendHi = intervaljet.Up(blendHi + s.proof.AreaHi)
		b0, b1 := s.rangeAt(0)
		bl, bh, err := chainBandArea(ctx, r.faceIndex[ch.base], baseSurf, edges0[k], m.pipe.Contact(0), b0, b1)
		if err != nil {
			return 0, 0, 0, err
		}
		w0, w1 := s.rangeAt(mr)
		wl, wh, err := chainBandArea(ctx, r.faceIndex[m.wall], spherepipe.WallSurface(m.spec), edges1[k],
			m.pipe.Contact(1), w0, w1)
		if err != nil {
			return 0, 0, 0, err
		}
		lo = intervaljet.Down(lo - bh - wh)
		hi = intervaljet.Up(hi - bl - wl)
	}
	for i, end := range ch.ends {
		if end == nil {
			continue
		}
		el, eh, err := r.endChange(plan, i)
		if err != nil {
			return 0, 0, 0, err
		}
		lo, hi = intervaljet.Down(lo+el), intervaljet.Up(hi+eh)
	}
	return lo, hi, blendHi, nil
}

// chainBandArea is spherepipe.BandArea with D7 row 18's text, which names the face.
func chainBandArea(ctx context.Context, face int, s spherepipe.Surface, from, to spherepipe.Curve,
	u0, u1 intervaljet.Interval) (float64, float64, error) {
	l, h, err := spherepipe.BandArea(ctx, s, from, to, u0, u1)
	if err == nil {
		return l, h, nil
	}
	return 0, 0, bandRefusal(ctx, face)
}

// bandRefusal is D7 row 18's text for face, or the context's error when the band area stopped on it.
func bandRefusal(ctx context.Context, face int) error {
	if ctx.Err() != nil {
		return ctx.Err()
	}
	return fmt.Errorf("%w: the sphere chain's band area on face %d has no decided enclosure",
		decaderr.ErrUnsupported, face)
}

// bandsTrue bounds from above the exact area of the surface the bands stand for (D6.4's bandArea.trueHi): per
// window side, spherepipe.BandAreaUpper over the patch from the contact curve to the side's curve between its two
// corners' stations. A side's ends lie in its sector planes, which hold the contact point and the corner of their
// station, so the patches tile each window's band region. Every base side lies within one member: a junction's
// corner keeps its station. An open end's base side ends on the end plane's circle, from T1 ∩ G to Q_end, where
// the patch's great-circle end misses the band's by the lune between them, which the bound adds; a wall's side ends
// on the generator G ∩ wall, and the end plane's closing side has no patch.
func (r *chainRewrite) bandsTrue(ctx context.Context, plan *chainWindows) (float64, error) {
	ch := r.ch
	total := 0.0
	side := func(face int, s spherepipe.Surface, k, which int, a, b cornerAt, qa, qb r3.Vec) error {
		u0, u1 := a.u, b.u
		if b.k != k {
			u1 = r.strips[k].u1
		}
		pipe := ch.members[k].pipe
		h, err := spherepipe.BandAreaUpper(ctx, s, pipe.Contact(which), spherepipe.WindowSide(s, pipe, qa, qb, u0, u1),
			u0, u1)
		if err != nil {
			return bandRefusal(ctx, face)
		}
		total = proofbound.AbsSumUpper(total, h)
		return nil
	}
	base := plan.base
	baseSurf := spherepipe.BaseSurface(ch.sphere)
	for g := range base.span() {
		a, b := plan.baseCorners[g], plan.baseCorners[(g+1)%len(plan.baseCorners)]
		if err := side(base.face, baseSurf, a.k, 0, a, b, base.corners[g], base.corners[(g+1)%len(base.corners)]); err != nil {
			return 0, err
		}
	}
	for i, ec := range plan.ends {
		if ec == nil {
			continue
		}
		// G through the base's centre meets it in a great circle, which the patch's end follows: no lune.
		side, ok := r.endSide(i)
		if !ok {
			return 0, bandRefusal(ctx, base.face)
		}
		if side == 0 {
			continue
		}
		t1 := r.strips[ec.k].grid[ec.col][0]
		q := r.verts[ec.baseCorner]
		_, lh := r.endLune(i, r.verts[t1], q, r.exactBound[t1], circleGap(ch.sphere.Centre, ch.sphere.Radius,
			ch.ends[i].plane, q))
		total = proofbound.AbsSumUpper(total, lh)
	}
	for k, win := range plan.walls {
		if win == nil {
			continue
		}
		cs := plan.wallCorners[k]
		s := spherepipe.WallSurface(ch.members[k].spec)
		for i := range win.span() {
			if win.hasClose && i == win.close {
				continue
			}
			if err := side(win.face, s, k, 1, cs[i], cs[i+1], win.corners[i], win.corners[i+1]); err != nil {
				return 0, err
			}
		}
	}
	return total, nil
}

// checkReach builds one box per station cell, holding the cell's strip vertices grown by eps, its window corners
// and cut vertices on every face and the held edge's vertices nearest it, and refuses when a facet of a face other
// than the base, the walls and the end planes, or a boundary segment of the base, a wall or an end plane outside the
// replaced runs, meets a box grown by its own bound plus slack (D6.6, D7 row 22). Exempt are a seam's segment from
// the replaced run to beyond its corner, an end circle's segment from the replaced arc to beyond Q_end, and the
// segments on an end's generator G ∩ wall beyond V_e. An open end's last cell also holds the cap: the wall's cut
// vertices on G ∩ wall and Q_end.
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
	for _, m := range ch.members {
		for _, v := range m.held {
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
	for t, tri := range r.fp.Tris {
		if own[r.fp.FaceOf[t]] {
			continue
		}
		if meets(grow(boxOf(r.verts, tri), proofbound.AbsSumUpper(r.facetBound(tri), r.slack))) {
			return errReach()
		}
	}
	tol := func(v int) float64 { return proofbound.AbsSumUpper(r.beta[v], r.slack) }
	// onSeam reports whether v lies on junction k's seam line, and where along it from the corner Q_J: positive
	// beyond the corner, away from the edge.
	onSeam := func(v, k int) (float64, bool) {
		seam := ch.seams[k]
		if distToLine(r.verts[v], seam.g0, seam.dir) > tol(v) {
			return 0, false
		}
		e, q := r.verts[seam.vertex], r.verts[plan.corners[k]]
		along := q.Sub(e).Dot(seam.dir)
		return (r.verts[v].Sub(e).Dot(seam.dir) - along) * math.Copysign(1, along), true
	}
	// exempt reports a held segment that runs on from a replaced run along its own line or arc (D6.6): a seam's
	// past its corner Q_J, which the window clip splits there; an end circle's from its replaced arc past Q_end,
	// which the base's clip splits there and the end plane's rebuild takes; and an end's generator G ∩ wall beyond
	// V_e, which the end plane and the wall past it keep.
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
				if meets(grow(bx, proofbound.AbsSumUpper(max(r.beta[a], r.beta[b]), r.slack))) {
					return errReach()
				}
			}
		}
	}
	return nil
}

// buildSphereChain builds the rewritten mesh: the kept and new facets (splitSeams applied), the held area change
// against the interval trueLo..trueHi (D6.7), the Claim F′ volume eps·areas plus w.planeVol, then buildCharged.
func (w *work) buildSphereChain(ctx context.Context, env topo.Env, groups []facetedrecord.Group,
	trueLo, trueHi, eps, areas float64, faceIndex map[*topo.Face]int) (*topo.Body, error) {
	fp := w.fp
	gone := map[int]bool{}
	for _, t := range w.removed {
		gone[t] = true
	}
	var facets [][3]int
	var src []int
	for i, t := range fp.Tris {
		if !gone[i] {
			facets = append(facets, t)
			src = append(src, fp.Src[i])
		}
	}
	facets = append(facets, w.out...)
	src = append(src, w.outSrc...)
	facets, src = w.splitSeams(facets, src)
	verts, beta, facets := compact(w.verts, w.beta, facets)

	oldArea, oldSlop := heldArea(fp.Verts, pick(fp.Tris, w.removed))
	newArea, newSlop := heldArea(w.verts, w.out)
	deltaHeld := newArea - oldArea
	gap := math.Max(math.Abs(deltaHeld-trueLo), math.Abs(deltaHeld-trueHi))
	scale := math.Max(math.Abs(deltaHeld), math.Max(math.Abs(trueLo), math.Abs(trueHi))) + oldArea + newArea + areas
	oldGeom, err := groupGeom(ctx, faceIndex, fp, true)
	if err != nil {
		return nil, err
	}
	areaSlack := proofbound.AbsSumUpper(gap, oldSlop, newSlop, 64*0x1p-52*scale)
	volume := proofbound.AbsSumUpper(proofbound.ProductUpper(eps, areas), 64*0x1p-52*eps*scale, w.planeVol)
	meshBound := facetproof.FacetBoundMax(facets, beta)
	next := facetedrecord.Payload{
		Verts: verts, VertexBound: beta, Tris: facets, Src: src, Groups: groups,
		MeshBound:   meshBound,
		VolSymDiff:  proofbound.AbsSumUpper(fp.VolSymDiff, volume),
		AreaSlack:   proofbound.AbsSumUpper(fp.AreaSlack, areaSlack),
		DPair:       facetedrecord.SourceDiameterUpper(verts, meshBound),
		Xform:       fp.Xform,
		ExactPlaced: fp.ExactPlaced,
	}
	if proofbound.IsNonFinite(next.VolSymDiff) || proofbound.IsNonFinite(next.AreaSlack) {
		return nil, fmt.Errorf("%w: the sphere chain has no finite bound", decaderr.ErrUnsupported)
	}
	return buildCharged(ctx, env, next, oldGeom)
}
