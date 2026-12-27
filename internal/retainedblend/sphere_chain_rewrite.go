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
	held := &heldRoute{source: b}
	for ci, ch := range chains {
		faceIndex := faceIndexOf(cur)
		if ci > 0 {
			var err error
			if ch, err = findSphereChain(cur, curFP, ch, rho, faceIndex); err != nil {
				return nil, err
			}
		}
		next, err := rewriteSphereChain(ctx, env, curFP, ch, rho, faceIndex)
		next, err = held.step(ctx, cur, next, err)
		if err != nil {
			return nil, err
		}
		cur = next
		var ok bool
		if curFP, ok = next.Payload.(facetedrecord.Payload); !ok {
			return nil, fmt.Errorf("%w: the blended body lost its payload", decaderr.ErrBooleanFailed)
		}
	}
	return held.finish(ctx, cur)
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
	// A bridged corner's burial and clearance checks need ctx, which planning has not, and run before anything is
	// built (D3).
	if err := checkBridges(ctx, ch, rho); err != nil {
		return nil, err
	}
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
		var proven spherepipe.Proven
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
				End: end, Proven: &proven}, r.sign, func(i, j int) r3.Vec { return r.verts[grid[first+i][j]] }, chordMax)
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
		return errCrossed()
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
			return errCrossed()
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
	// A bridged corner's cap is deleted whole, after the windows have succeeded and before the strip is emitted.
	r.deleteCaps()
	groups := slices.Clone(fp.Groups)
	// This rewrite builds its payload without the facet comparison route.go's build makes, so no group keeps
	// its PlaneRim (agent-docs/faceted-source-retention-design.md §3.6).
	facetedrecord.DropPlaneRims(groups)
	touched := []*topo.Face{ch.base}
	for _, m := range ch.members {
		touched = append(touched, m.wall)
		if m.bridge != nil {
			touched = append(touched, m.bridge.cap)
		}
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
	eps := r.newVertexEps(plan)
	inner := r.stripInner()
	for v := len(fp.Verts); v < len(r.verts); v++ {
		if inner[v] {
			r.beta[v] = proofbound.AbsSumUpper(r.beta[v], r.slack)
			continue
		}
		r.beta[v] = max(r.beta[v], eps)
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

// stripInner marks the strip vertices that border facets of the strip alone, away from an open end's column: neither
// on the strip's first or last row, which the bands share, nor on an end column's fan. Such a vertex already holds its
// member's proven chord, so every facet with it as a corner states at least that chord.
func (r *chainRewrite) stripInner() map[int]bool {
	inner := map[int]bool{}
	for _, s := range r.strips {
		from, to := 0, len(s.grid)
		if s.start != nil {
			from = s.first() + 1
		}
		if s.end != nil {
			to = s.first() + len(s.stations) - 1
		}
		for i := from; i < to; i++ {
			for _, v := range s.grid[i][1 : len(s.grid[i])-1] {
				inner[v] = true
			}
		}
	}
	return inner
}

// newVertexEps is the bound every other new vertex takes: the largest bound of the pieces it may border. An end column's
// points also take the end curve's chord and the pipe's sliver past the end edge (endEps), and a span vertex on
// a band's last edge the vertex's own bound plus the band's (spanEps).
func (r *chainRewrite) newVertexEps(plan *chainWindows) float64 {
	eps := proofbound.AbsSumUpper(max(r.epsStrip, plan.epsBands), r.slack)
	for _, s := range r.strips {
		eps = max(eps, proofbound.AbsSumUpper(s.endEps(), r.slack))
	}
	return max(eps, plan.spanEps(r.beta, r.slack))
}

// refuseEndQuad is D7 row 16's refusal of a degenerate strip quad.
func refuseEndQuad() error {
	return fmt.Errorf("%w: the sphere chain's blend meets its end plane at a grazing angle", decaderr.ErrUnsupported)
}

// buildSphereChain builds the rewritten mesh: the kept and new facets (splitSeams applied), the held area change
// against the interval trueLo..trueHi (D6.7), the Claim F′ volume eps·areas plus w.planeVol, then buildCharged.
func (w *work) buildSphereChain(ctx context.Context, env topo.Env, groups []facetedrecord.Group,
	trueLo, trueHi, eps, areas float64, faceIndex map[*topo.Face]int) (*topo.Body, error) {
	fp := w.fp
	verts, beta, facets, src := w.finishedMesh()

	oldArea, oldSlop := heldArea(fp.Verts, pick(fp.Tris, w.removed))
	newArea, newSlop := heldArea(w.verts, w.out)
	deltaHeld := newArea - oldArea
	gap := math.Max(math.Abs(deltaHeld-trueLo), math.Abs(deltaHeld-trueHi))
	scale := math.Max(math.Abs(deltaHeld), math.Max(math.Abs(trueLo), math.Abs(trueHi))) + oldArea + newArea + areas
	oldGeom, err := groupGeom(ctx, faceIndex, fp, true)
	if err != nil {
		return nil, err
	}
	areaSlack := proofbound.AbsSumUpper(gap, oldSlop, newSlop, 64*0x1p-52*scale, w.seamArea)
	volume := proofbound.AbsSumUpper(proofbound.ProductUpper(eps, areas), 64*0x1p-52*eps*scale, w.planeVol)
	meshBound := facetproof.FacetBoundMax(facets, beta)
	next := facetedrecord.Payload{
		Verts: verts, VertexBound: beta, Tris: facets, Src: src, Groups: groups,
		HeldChecks:  w.heldChecks(),
		OpenTrims:   fp.OpenTrims,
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
