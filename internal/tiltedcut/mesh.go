package tiltedcut

import (
	"cmp"
	"context"
	"errors"
	"math"
	"math/big"
	"slices"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/triangulation"
	"github.com/lestrrat-3d/r3"
)

// Mesh is the held mesh of the piece. Source names each facet's face of the target, or is nil on the cut face.
type Mesh struct {
	Verts  []r3.Vec
	Bound  []float64
	Tris   [][3]int
	Source []*topo.Face
	// Move bounds how far rounding moved a vertex off the exact cut of the target's own mesh, in millimetres. A cut point can
	// slide along an edge that nearly runs along the line much further than a height is rounded.
	Move float64
	// AreaSlack bounds how much further the area of the piece, or of one of its faces, may lie from the mesh's than the
	// target's area does, in square millimetres.
	AreaSlack float64
}

// sheet reads world points as (u, v, w) with w along the sweep, right-handed. turned runs w against the world axis.
type sheet struct {
	u, v, w int
	turned  bool
}

func (s sheet) split(p r3.Vec) (float64, float64, float64) {
	c := [3]float64{p.X, p.Y, p.Z}
	if s.turned {
		return c[s.u], c[s.v], -c[s.w]
	}
	return c[s.u], c[s.v], c[s.w]
}

func (s sheet) join(u, v, w float64) r3.Vec {
	var c [3]float64
	if s.turned {
		w = -w
	}
	c[s.u], c[s.v], c[s.w] = u, v, w
	return r3.Vec{X: c[0], Y: c[1], Z: c[2]}
}

// outline is one directed edge of the section's outline, with the region on its left, and the wall over it.
type outline struct {
	from, to int
	wall     *topo.Face
}

// mesher builds the piece in the plan of the section.
type mesher struct {
	at        sheet
	z         [2]float64
	a, b      float64 // the plane is w = a·u + b·v + c
	c         float64
	lean      float64 // the length of (a, b)
	round     float64 // bounds the rounding of a height and of a crossing's place
	plan      []triangulation.Point2
	beta      []float64    // how far the true outline may lie from a plan point's edges
	level     [][2]float64 // the plane's height over each level at a plan point
	sharpened []bool       // for each cut point after the outline's: its bound holds its rounding
	cross     []int        // -1 for an outline vertex, else the level whose line the point lies on
	move      float64      // Mesh.Move
	loose     bool         // a vertex took its rounding from round
	exact     *[4]*big.Rat // the plane as exact[0]·u + exact[1]·v + exact[2]·w = exact[3]
	flat      float64      // how far the true edge of a flat wall may lie from the held one
	strip     float64      // bounds the area between the held outline and the true one under the cut face
}

// Build cuts the target's held mesh, with bounds at its vertices, by p and keeps the part outside the tool, or inside it. ok is false where the cut is
// not a clean one: a target that does not stand on a world axis, a vertex on the plane, or an arc that nearly touches it.
func Build(ctx context.Context, target *topo.Body, mesh *topo.Mesh, bounds []float64, p Plane, outside bool) (Mesh, bool, error) {
	m, base, top, edges, ok := prepare(target, mesh, bounds, p, outside)
	if !ok {
		return Mesh{}, false, nil
	}
	pieces, ok := m.clip(edges)
	if !ok {
		return Mesh{}, false, nil
	}
	return m.lift(ctx, pieces, base, top)
}

func prepare(target *topo.Body, mesh *topo.Mesh, bounds []float64, p Plane, outside bool) (*mesher, *topo.Face, *topo.Face, []outline, bool) {
	fail := func() (*mesher, *topo.Face, *topo.Face, []outline, bool) { return nil, nil, nil, nil, false }
	pp, ok := straight(target)
	if !ok || len(bounds) != len(mesh.Vertices) {
		return fail()
	}
	n := pp.Xform.ApplyDir(pp.Frame.N())
	axis := 0
	for i, x := range [3]float64{n.X, n.Y, n.Z} {
		if math.Abs(x) > 0.5 {
			axis = i
		}
	}
	m := &mesher{at: sheet{u: (axis + 1) % 3, v: (axis + 2) % 3, w: axis}}
	// The plane as side·(N·x - d) >= 0, kept below w = a·u + b·v + c.
	c := [3]*big.Rat{p.Normal[0], p.Normal[1], p.Normal[2]}
	fall := new(big.Rat).Set(c[axis])
	if !outside {
		fall.Neg(fall)
	}
	if fall.Sign() == 0 {
		return fail()
	}
	if fall.Sign() > 0 {
		m.at.turned, m.at.u, m.at.v = true, m.at.v, m.at.u
	}
	down := new(big.Rat).Set(c[axis])
	if m.at.turned {
		down.Neg(down)
	}
	coefficient := func(x *big.Rat, sign int64) float64 {
		q := new(big.Rat).Quo(x, down)
		f, _ := q.Mul(q, big.NewRat(sign, 1)).Float64()
		return f
	}
	m.a, m.b, m.c = coefficient(c[m.at.u], -1), coefficient(c[m.at.v], -1), coefficient(p.Offset, 1)
	m.lean = math.Hypot(m.a, m.b)
	across := new(big.Rat).Set(c[axis])
	if m.at.turned {
		across.Neg(across)
	}
	m.exact = &[4]*big.Rat{c[m.at.u], c[m.at.v], across, p.Offset}
	if !(m.lean < maxSlope && m.lean > 1.0/maxSlope) {
		return fail()
	}
	m.z = [2]float64{math.Inf(1), math.Inf(-1)}
	reach := 0.0
	for _, v := range mesh.Vertices {
		u, vv, w := m.at.split(v)
		m.z[0], m.z[1] = min(m.z[0], w), max(m.z[1], w)
		reach = max(reach, math.Abs(u), math.Abs(vv), math.Abs(w))
	}
	m.round = 0x1p-48 * (1 + m.lean) * (reach*(1+m.lean) + math.Abs(m.c))
	if !(m.z[1]-m.z[0] > 1e3*m.round) {
		return fail()
	}
	// Every vertex stands on one of the two levels, and each on the base has its twin above.
	id := make([]int, len(mesh.Vertices))
	twins := make(map[[2]float64]struct{}, len(mesh.Vertices)/2)
	bases := 0
	for i, v := range mesh.Vertices {
		u, vv, w := m.at.split(v)
		id[i] = -1
		switch w {
		case m.z[1]:
			twins[[2]float64{u, vv}] = struct{}{}
		case m.z[0]:
			id[i] = len(m.plan)
			bases++
			// A wall's bound holds for its corners on both levels, so this bound covers the twin above too.
			m.point(u, vv, bounds[i], -1)
		default:
			return fail()
		}
	}
	if len(twins) != bases || 2*bases != len(mesh.Vertices) {
		return fail()
	}
	for _, q := range m.plan {
		if _, ok := twins[[2]float64{q.U, q.V}]; !ok {
			return fail()
		}
	}
	// The base cap's facets bound the section. A facet with only two corners there belongs to the wall over that edge.
	var base, top *topo.Face
	half := map[[2]int]struct{}{}
	edges := make([]outline, 0, bases)
	for t, tri := range mesh.Triangles {
		a, b, c := id[tri[0]], id[tri[1]], id[tri[2]]
		on := 0
		for _, v := range [3]int{a, b, c} {
			if v >= 0 {
				on++
			}
		}
		f := mesh.Source[t]
		switch on {
		case 0:
			if top != nil && top != f {
				return fail()
			}
			top = f
		case 3:
			if base != nil && base != f {
				return fail()
			}
			base = f
			for _, e := range [3][2]int{{a, b}, {b, c}, {c, a}} {
				half[e] = struct{}{}
			}
		case 2:
			for _, e := range [3][2]int{{a, b}, {b, c}, {c, a}} {
				if e[0] >= 0 && e[1] >= 0 {
					edges = append(edges, outline{from: e[0], to: e[1], wall: f})
				}
			}
		}
	}
	if base == nil || top == nil {
		return fail()
	}
	for _, e := range edges {
		if _, ok := half[[2]int{e.to, e.from}]; !ok {
			return fail()
		}
	}
	m.flat = proofbound.AbsSumUpper(mesh.CoordBound, m.round)
	return m, base, top, edges, len(edges) == bases
}

// point adds a plan point and reads the plane over both levels there.
func (m *mesher) point(u, v, beta float64, cross int) int {
	h := m.a*u + m.b*v + m.c
	m.plan = append(m.plan, triangulation.Point2{U: u, V: v})
	m.beta = append(m.beta, beta)
	m.level = append(m.level, [2]float64{h - m.z[0], h - m.z[1]})
	m.cross = append(m.cross, cross)
	return len(m.plan) - 1
}

// sharp reports whether a plan point's bound is so small that the rounding of a cut there matters beside it.
func (m *mesher) sharp(beta float64) bool { return m.exact != nil && beta <= 4*m.round }

// over is how far (u, v, w) lies on the plane's upper side, times the length of its normal.
func (m *mesher) over(q triangulation.Point2, w *big.Rat) *big.Rat {
	sum := new(big.Rat).Mul(m.exact[0], proofarith.FloatRat(q.U))
	sum.Add(sum, new(big.Rat).Mul(m.exact[1], proofarith.FloatRat(q.V)))
	return sum.Sub(sum.Add(sum, new(big.Rat).Mul(m.exact[2], w)), m.exact[3])
}

// nearest is the float nearest to x, and how far x lies from it, rounded up.
func nearest(x *big.Rat) (float64, float64) {
	f, exact := x.Float64()
	if exact {
		return f, 0
	}
	off := new(big.Rat).Sub(x, proofarith.FloatRat(f))
	return f, proofbound.RatFloatUp(off.Abs(off))
}

// cutPoint is the float point nearest to where the plane meets the held edge pq on level i, and how far it lies off.
func (m *mesher) cutPoint(p, q triangulation.Point2, i int) (triangulation.Point2, float64, bool) {
	z := proofarith.FloatRat(m.z[i])
	from, to := m.over(p, z), m.over(q, z)
	if from.Sign()*to.Sign() >= 0 {
		return triangulation.Point2{}, 0, false
	}
	share := new(big.Rat).Quo(from, new(big.Rat).Sub(from, to))
	along := func(a, b float64) (float64, float64) {
		x := new(big.Rat).Sub(proofarith.FloatRat(b), proofarith.FloatRat(a))
		return nearest(x.Add(x.Mul(x, share), proofarith.FloatRat(a)))
	}
	u, du := along(p.U, q.U)
	v, dv := along(p.V, q.V)
	return triangulation.Point2{U: u, V: v}, proofbound.AbsSumUpper(du, dv), true
}

// height is the plane's height at plan point i, and how far rounding moved it, or a negative number where round bounds that.
func (m *mesher) height(i int) (float64, float64) {
	q := m.plan[i]
	if !m.sharp(m.beta[i]) {
		return m.a*q.U + m.b*q.V + m.c, -1
	}
	w := m.over(q, new(big.Rat))
	return nearest(w.Quo(w.Neg(w), m.exact[2]))
}

// zone says where a plan piece lies: 0 where the plane is under the base, 1 between the levels, 2 over the top.
type piece struct {
	outline
	zone int
}

type crossing struct {
	at    int
	along float64
	up    bool // the outline rises over the level here
}

type cutPieces struct {
	outline []piece
	lines   [2][][2]int // the parts of each level's line inside the section, over the level on the left
}

// clip splits the outline at the two lines where the plane meets the levels, and finds the parts of those lines inside.
func (m *mesher) clip(edges []outline) (cutPieces, bool) {
	var out cutPieces
	var crossings [2][]crossing
	held := len(m.plan)
	for _, l := range m.level {
		if math.Abs(l[0]) <= 4*m.round || math.Abs(l[1]) <= 4*m.round {
			return out, false
		}
	}
	zoneOf := func(l [2]float64) int {
		switch {
		case l[1] > 0:
			return 2
		case l[0] > 0:
			return 1
		default:
			return 0
		}
	}
	for _, e := range edges {
		p, q := m.plan[e.from], m.plan[e.to]
		lp, lq := m.level[e.from], m.level[e.to]
		beta := max(m.beta[e.from], m.beta[e.to])
		cuts := make([]int, 0, 2)
		order := [2]int{0, 1}
		if lp[0] > lq[0] {
			order = [2]int{1, 0}
		}
		rise := math.Abs(lq[0] - lp[0])
		for _, i := range order {
			if (lp[i] > 0) == (lq[i] > 0) {
				// An arc over this edge may still reach the line between its ends, unless it runs one way across it.
				if min(math.Abs(lp[i]), math.Abs(lq[i])) <= m.lean*beta && rise <= 8*m.lean*beta {
					return out, false
				}
				continue
			}
			t := lp[i] / (lp[i] - lq[i])
			run := math.Hypot(q.U-p.U, q.V-p.V)
			// Each height is off by at most round, so the edge's parameter t is off by at most round/rise, and the point by
			// that share of the edge and the rounding of its own coordinates. The factor 2 covers the arithmetic here.
			slide := 2 * m.round * (1 + run/rise)
			at := triangulation.Point2{U: p.U + t*(q.U-p.U), V: p.V + t*(q.V-p.V)}
			sharp, charge := false, slide
			if m.sharp(beta) {
				if near, miss, ok := m.cutPoint(p, q, i); ok {
					// The level itself may lie off by beta, which slides the point by beta times run/rise along the edge. The heights
					// held here exceed 4*round, so rise is right to a quarter, which the factor 2 covers.
					at, slide, sharp = near, miss, true
					charge = proofbound.AbsSumUpper(miss, 2*beta*run*m.lean/rise, 2*beta*(1+run/rise))
				}
			}
			off := beta*run*m.lean/rise + charge
			if !(off < 1e-2*(math.Abs(m.z[1]-m.z[0])+run)) {
				return out, false
			}
			x := m.point(at.U, at.V, off*(1+1e-9), i)
			m.move, m.loose = max(m.move, slide), m.loose || !sharp
			m.sharpened = append(m.sharpened, sharp)
			m.level[x][i] = 0
			crossings[i] = append(crossings[i], crossing{at: x, along: (m.a*m.plan[x].V - m.b*m.plan[x].U) / m.lean, up: lq[i] > 0})
			cuts = append(cuts, x)
		}
		if len(cuts) > 0 && !m.clear(e, cuts, edges, held) {
			return out, false
		}
		under := false
		ends := append(append([]int{e.from}, cuts...), e.to)
		for k := range len(ends) - 1 {
			// The two ends of a part lie on one side of each line, where one of them may be on it.
			var l [2]float64
			for i := range l {
				l[i] = m.level[ends[k]][i] + m.level[ends[k+1]][i]
			}
			zone := zoneOf(l)
			under = under || zone == 1
			out.outline = append(out.outline, piece{from: ends[k], to: ends[k+1], wall: e.wall, zone: zone})
		}
		if under {
			// The held edge of a flat wall is off by the rounding of its ends alone, although a round wall may share them.
			if _, ok := e.wall.Surface.(surfacegeom.Plane); ok {
				beta = min(beta, m.flat)
			}
			length := proofbound.AbsSumUpper(math.Hypot(q.U-p.U, q.V-p.V), beta, beta)
			m.strip = proofbound.AbsSumUpper(m.strip, proofbound.ProductUpper(beta, length))
		}
	}
	for i, list := range crossings {
		if len(list)%2 != 0 {
			return out, false
		}
		slices.SortFunc(list, func(x, y crossing) int { return cmp.Compare(x.along, y.along) })
		for k := 0; k < len(list); k += 2 {
			// With the section on the left of its outline, the line enters it where the outline falls or rises, always the
			// same way.
			if list[k].up == list[k+1].up || list[k].up != list[0].up || !(list[k+1].along-list[k].along > 4*m.round) ||
				k > 0 && !(list[k].along-list[k-1].along > 4*m.round) {
				return out, false
			}
			from, to := list[k], list[k+1]
			if from.up {
				from, to = to, from
			}
			// The outline falls under the level at from, and the line leads back to where it rises.
			out.lines[i] = append(out.lines[i], [2]int{from.at, to.at})
		}
	}
	// A plane that passes over or under the whole section cuts nothing.
	return out, slices.ContainsFunc(out.outline, func(p piece) bool { return p.zone == 1 })
}

// clear reports whether the outline still crosses itself nowhere once e runs through cuts, which rounding moved off it by
// at most round. A slide of a cut along e changes no outline. As the cuts move from there onto their held places, the pieces of e first meet another edge at an end of one of
// them. So each cut keeps away from the ends of e, each of the first n plan points from e, and the ends and cuts of e from
// every edge they do not belong to.
func (m *mesher) clear(e outline, cuts []int, edges []outline, n int) bool {
	for _, x := range cuts {
		if m.near(x, e.from, e.from) || m.near(x, e.to, e.to) {
			return false
		}
	}
	for i := range n {
		if i != e.from && i != e.to && m.near(i, e.from, e.to) {
			return false
		}
	}
	points := append([]int{e.from, e.to}, cuts...)
	for _, s := range edges {
		if s == e {
			continue
		}
		for _, x := range points {
			if x != s.from && x != s.to && m.near(x, s.from, s.to) {
				return false
			}
		}
	}
	return true
}

// near reports whether plan point x may lie within a few roundings of the edge from a to b, which may be one point.
func (m *mesher) near(x, a, b int) bool {
	at, p, q := m.plan[x], m.plan[a], m.plan[b]
	du, dv := q.U-p.U, q.V-p.V
	t := 0.0
	if size := du*du + dv*dv; size > 0 {
		t = min(max(((at.U-p.U)*du+(at.V-p.V)*dv)/size, 0), 1)
	}
	return !(math.Hypot(at.U-p.U-t*du, at.V-p.V-t*dv) > 8*m.round)
}

// triangulate covers the plan region its directed edges bound.
func (m *mesher) triangulate(ctx context.Context, edges [][2]int) ([][3]int, bool, error) {
	next := make(map[int]int, len(edges))
	for _, e := range edges {
		if _, ok := next[e[0]]; ok {
			return nil, false, nil
		}
		next[e[0]] = e[1]
	}
	var outers, holes [][]int
	for _, e := range edges {
		if _, ok := next[e[0]]; !ok {
			continue
		}
		var loop []int
		for at := e[0]; ; {
			to, ok := next[at]
			if !ok {
				if at != e[0] {
					return nil, false, nil
				}
				break
			}
			delete(next, at)
			loop = append(loop, at)
			at = to
		}
		if triangulation.SignedLoopArea(m.plan, loop) > 0 {
			outers = append(outers, loop)
		} else {
			holes = append(holes, loop)
		}
	}
	owned := make([][][]int, len(outers))
	for i, o := range outers {
		owned[i] = [][]int{o}
	}
	for _, hole := range holes {
		best, size := -1, math.Inf(1)
		for i, o := range outers {
			if a := triangulation.SignedLoopArea(m.plan, o); a < size && inside(m.plan, o, m.plan[hole[0]]) {
				best, size = i, a
			}
		}
		if best < 0 {
			return nil, false, nil
		}
		owned[best] = append(owned[best], hole)
	}
	var out [][3]int
	for _, loops := range owned {
		tris, err := triangulation.Triangulate(ctx, m.plan, loops)
		if err != nil {
			if errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) {
				return nil, false, err
			}
			return nil, false, nil
		}
		out = append(out, tris...)
	}
	// Flat facets have no plane of their own, and a flat plan facet would fold the cut face.
	for _, t := range out {
		if !(triangulation.Cross2(m.plan[t[0]], m.plan[t[1]], m.plan[t[2]]) > 0) {
			return nil, false, nil
		}
	}
	return out, true, nil
}

func inside(plan []triangulation.Point2, loop []int, p triangulation.Point2) bool {
	in := false
	for i, id := range loop {
		a, b := plan[id], plan[loop[(i+1)%len(loop)]]
		if (a.V > p.V) != (b.V > p.V) && p.U < a.U+(p.V-a.V)/(b.V-a.V)*(b.U-a.U) {
			in = !in
		}
	}
	return in
}

// wallRun is the part of one outline edge under the piece: its plan points in order, a cut of the top between its ends.
type wallRun struct {
	at   []int
	wall *topo.Face
}

// runs joins the pieces of the outline that meet at a cut of the top.
func (m *mesher) runs(list []piece) []wallRun {
	var out []wallRun
	for _, p := range list {
		switch n := len(out) - 1; {
		case p.zone == 0:
		case m.cross[p.from] == 1:
			// Each cut lies on one edge, and that edge's pieces follow each other.
			out[n].at = append(out[n].at, p.to)
		default:
			out = append(out, wallRun{at: []int{p.from, p.to}, wall: p.wall})
		}
	}
	return out
}

// lift raises the plan pieces to the piece's faces.
func (m *mesher) lift(ctx context.Context, pieces cutPieces, base, top *topo.Face) (Mesh, bool, error) {
	var full, band [][2]int
	for _, p := range pieces.outline {
		switch p.zone {
		case 2:
			full = append(full, [2]int{p.from, p.to})
		case 1:
			band = append(band, [2]int{p.from, p.to})
		}
	}
	for _, l := range pieces.lines[1] {
		full = append(full, l)
		band = append(band, [2]int{l[1], l[0]})
	}
	band = append(band, pieces.lines[0]...)
	high, ok, err := m.triangulate(ctx, full)
	if err != nil || !ok {
		return Mesh{}, false, err
	}
	tilted, ok, err := m.triangulate(ctx, band)
	if err != nil || !ok {
		return Mesh{}, false, err
	}
	stretch := math.Sqrt(1+m.lean*m.lean) * (1 + 1e-9)
	// A height is rounded where the plane runs under the top over a vertex of the outline.
	type raised struct{ w, miss float64 }
	heights := make([]raised, len(m.plan)-len(m.sharpened))
	for i := range heights {
		if m.level[i][0] < 0 || m.level[i][1] >= 0 {
			continue
		}
		w, miss := m.height(i)
		heights[i] = raised{w, miss}
		m.move, m.loose = max(m.move, miss), m.loose || miss < 0
	}
	out := Mesh{Move: m.move}
	if m.loose {
		out.Move = max(4*m.round, m.move)
	}
	// The base needs no corner under a cut of the top. Where all points are placed exactly it gets none, so that it keeps the
	// target's corners and a later Union can merge the faces.
	split := m.loose || len(pieces.lines[1]) == 0
	runs := m.runs(pieces.outline)
	var floor [][3]int
	if !split {
		under := slices.Clone(pieces.lines[0])
		for _, run := range runs {
			under = append(under, [2]int{run.at[0], run.at[len(run.at)-1]})
		}
		if floor, ok, err = m.triangulate(ctx, under); err != nil || !ok {
			return Mesh{}, false, err
		}
	}
	low, up := make([]int, len(m.plan)), make([]int, len(m.plan))
	for i, q := range m.plan {
		if m.level[i][0] < 0 {
			continue
		}
		stands := split || m.cross[i] != 1
		if stands {
			low[i] = len(out.Verts)
			out.Verts = append(out.Verts, m.at.join(q.U, q.V, m.z[0]))
		}
		beta := m.beta[i]
		if m.cross[i] >= 0 {
			beta = proofbound.ProductUpper(beta, stretch)
			if !m.sharpened[i-len(heights)] {
				beta = proofbound.AbsSumUpper(beta, out.Move)
			}
		}
		if stands {
			out.Bound = append(out.Bound, beta)
		}
		if m.cross[i] == 0 {
			up[i] = low[i]
			continue
		}
		up[i] = len(out.Verts)
		w := m.z[1]
		if m.cross[i] < 0 && m.level[i][1] < 0 {
			w = heights[i].w
			miss := heights[i].miss
			if miss < 0 {
				miss = out.Move
			}
			beta = proofbound.AbsSumUpper(proofbound.ProductUpper(beta, stretch), miss)
		}
		out.Verts = append(out.Verts, m.at.join(q.U, q.V, w))
		out.Bound = append(out.Bound, beta)
	}
	add := func(a, b, c int, f *topo.Face) {
		out.Tris = append(out.Tris, [3]int{a, b, c})
		out.Source = append(out.Source, f)
	}
	if split {
		floor = slices.Concat(high, tilted)
	}
	for _, t := range floor {
		add(low[t[0]], low[t[2]], low[t[1]], base)
	}
	for _, t := range high {
		add(up[t[0]], up[t[1]], up[t[2]], top)
	}
	for _, t := range tilted {
		add(up[t[0]], up[t[1]], up[t[2]], nil)
	}
	if !split {
		// A flat wall is a convex polygon: a fan from its first corner on the base, up its far end and back along its top.
		for _, run := range runs {
			from, last := run.at[0], run.at[len(run.at)-1]
			rim := []int{low[last]}
			for _, x := range slices.Backward(run.at) {
				if up[x] != low[x] {
					rim = append(rim, up[x])
				}
			}
			for k := 1; k < len(rim); k++ {
				add(low[from], rim[k-1], rim[k], run.wall)
			}
		}
	}
	for _, p := range pieces.outline {
		if p.zone == 0 || !split {
			continue
		}
		if up[p.to] != low[p.to] {
			add(low[p.from], low[p.to], up[p.to], p.wall)
		}
		if up[p.from] != low[p.from] {
			add(low[p.from], up[p.to], up[p.from], p.wall)
		}
	}
	// The target's own slack holds both caps and the full height of the walls' missing length. The cut face takes the place of
	// one cap and stretches what that misses, and a wall under it is up to the slope times higher or lower over an arc than
	// over its chord.
	_, moved, err := proofbound.PerturbedAreaUpperAllowsContext(ctx, out.Verts, out.Tris, out.Move)
	if err != nil {
		return Mesh{}, false, err
	}
	out.AreaSlack = proofbound.AbsSumUpper(append(moved, proofbound.ProductUpper(m.strip, stretch-1+m.lean*(1+1e-9)))...)
	return out, true, ctx.Err()
}
