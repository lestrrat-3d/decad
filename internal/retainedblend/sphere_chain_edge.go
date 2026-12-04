package retainedblend

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/spherepipe"
	"github.com/lestrrat-3d/r3"
)

// The edge parameters of a sphere chain (agent-docs/modify-design.md Part E §4.11, "Edge parameters"): each member's
// own station parameter at a junction's or an end's edge vertex, enclosed in intervals from the tags.

// oldBoundary is what member k's blend removes (D4.1): the base piece and, on a cylinder or plane wall, the wall
// pieces in station order. The curves run over the member's station range: the base piece over its range at row 0,
// each wall piece over its range at the wall's contact row.
type oldBoundary struct {
	base spherepipe.Curve
	wall []wallPiece
}

// wallPiece is one piece of an old boundary on the member's wall: the curve over the station range u0..u1.
type wallPiece struct {
	curve  spherepipe.Curve
	u0, u1 intervaljet.Interval
}

// oldBoundaryOf builds member k's old boundary. For a member whose old boundary is its own edge, the base piece is
// the edge piece Edge(eu0, eu1, su0, su1) at row 0, with eu at its junctions' edge vertices, or at an open end the
// corner V_e (edgeParam, endEdgeParam), and the wall is one piece of the same edge over the member's range at the
// wall's contact row (the two ranges differ only at an open end's column, whose row's root on the end plane moves
// with the row).
//
// A K member's old boundary is its own edge, on the normal path (D4.1): its junctions' edge vertices are the base
// anchors V of its circle seams (anchorEdgeParam), and its wall's band closes to the contact curve by the radial
// projection of the chord, which on the corner sphere and on the canal's cylinder is the seam circle's arc, so neither
// member needs a wall piece along the seam (BandArea's closure).
//
// A bridged corner changes two members (D4.2). The bridged member's base piece is its sphere-sphere edge, the small
// circle from V_a to V_b on the base and the corner sphere (bridgeBoundary), and its wall has no piece: the flat
// corner takes a closed form (areas). A canal member next to a bridge starts, or ends, its edge piece at the base
// anchor V (edgeParam), and its wall pieces run along the seam arc from the junction to V on the corner sphere's
// circle, then along the edge, then along the next corner's seam arc.
func (r *chainRewrite) oldBoundaryOf(k int) (oldBoundary, error) {
	ch := r.ch
	n := len(ch.members)
	m := ch.members[k]
	s := r.strips[k]
	if m.bridge != nil {
		return r.bridgeBoundary(k)
	}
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
		return oldBoundary{}, errWindow(r.faceIndex[m.wall])
	}
	b0, b1 := s.rangeAt(0)
	w0, w1 := s.rangeAt(len(r.rows) - 1)
	ob := oldBoundary{
		base: m.pipe.Edge(eu[0], eu[1], b0, b1),
		wall: []wallPiece{{curve: m.pipe.Edge(eu[0], eu[1], w0, w1), u0: w0, u1: w1}},
	}
	if ch.closed {
		// A bridged neighbour splits the wall piece (D4.2): the seam arc, the edge and the next corner's seam arc.
		if pieces, ok := r.canalWallPieces(k, eu, w0, w1); ok {
			ob.wall = pieces
		}
	}
	return ob, nil
}

// oldBoundaries builds every member's old boundary, false when any member's cannot be built.
func (r *chainRewrite) oldBoundaries() ([]oldBoundary, bool) {
	out := make([]oldBoundary, len(r.ch.members))
	for k := range out {
		ob, err := r.oldBoundaryOf(k)
		if err != nil {
			return nil, false
		}
		out[k] = ob
	}
	return out, true
}

// oldHeld lists the held vertices of member k's old boundary: its edge's held chain, and for a canal member next to
// a bridged corner the held seam arc from the corner's pole to its base anchor.
func (r *chainRewrite) oldHeld(k int) []int {
	ch := r.ch
	held := ch.members[k].held
	if !ch.closed || ch.members[k].bridge != nil {
		return held
	}
	n := len(ch.members)
	for _, jk := range []int{(k + n - 1) % n, k} {
		if seam := ch.seams[jk]; seam.bridge {
			held = append(slices.Clone(held), seam.arc...)
		}
	}
	return held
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
	if seam := r.ch.seams[jk]; seam.bridge || seam.capAnchor {
		// A bridged corner's junction stores its base anchor V (bridgeJunction): the seam line's root nearest the
		// pole is not V. A K member's junction stores V too, which is its edge vertex E_J on the circle seam.
		return r.anchorEdgeParam(k, jk)
	}
	sf, ok := r.seamFootOf(jk)
	if !ok {
		return intervaljet.Interval{}, false
	}
	u, _, ok := r.lineRootParam(k, sf.g, sf.hat, sf.gap, sf.e, sf.held, sf.cyPoint, sf.nv)
	return u, ok
}

// seamFoot is junction jk's line seam as edgeParam reads it: the float root e of the seam line on the base nearest
// the held vertex, the held vertex, the seam line L = g + s·â from the walls' tags (g and the unit â in intervals),
// the plane wall's normal nv, the cylinder wall's axis point and the seam's gap.
type seamFoot struct {
	e, held, cyPoint r3.Vec
	g, hat, nv       ivec
	gap              float64
}

// seamFootOf reads junction jk's seam for edgeParam; its derivation is edgeParam's. ok is false where edgeParam
// returns false before the root enclosure: the float line misses the base, or a tag enclosure fails.
func (r *chainRewrite) seamFootOf(jk int) (seamFoot, bool) {
	ch := r.ch
	n := len(ch.members)
	seam := ch.seams[jk]
	held := r.verts[seam.vertex]
	q := seam.g0.Sub(ch.sphere.Centre)
	b := q.Dot(seam.dir)
	disc := b*b - (q.Dot(q) - ch.sphere.Radius*ch.sphere.Radius)
	if !(disc >= 0) {
		return seamFoot{}, false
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
		return seamFoot{}, false
	}
	g := pa.sub(nv.scale(kq))
	return seamFoot{e: e, held: held, cyPoint: cy.Point, g: g, hat: hat, nv: nv, gap: seam.gap}, true
}

// edgeVertex encloses junction jk's edge vertex E_J, of either member, from the tags: the float root e and an upper
// bound dist of |E_J − e|, √(δ² + s²) of edgeParam's derivation. It is seamFootOf followed by lineRoot. The caller
// excludes a bridged seam, whose edge vertex is the base anchor V and not the line's root.
func (r *chainRewrite) edgeVertex(jk int) (r3.Vec, float64, bool) {
	sf, ok := r.seamFootOf(jk)
	if !ok {
		return r3.Vec{}, 0, false
	}
	_, dist, ok := r.lineRoot(sf.g, sf.hat, sf.gap, sf.e, sf.held)
	if !ok {
		return r3.Vec{}, 0, false
	}
	return sf.e, dist, true
}

// lineRootParam is edgeParam's enclosure for member k from the line g + s·â (g and the unit â enclosed from the
// tags), the gap by which the member's own line may stand off it, the float root e of the line on the base nearest
// the held vertex, the axis point of the line's cylinder and, for a plane member, the plane's normal nv. It also
// returns an upper bound of the distance from e to the exact root, √(δ² + s²).
func (r *chainRewrite) lineRootParam(k int, g, hat ivec, gap float64, e, held, cyPoint r3.Vec,
	nv ivec) (intervaljet.Interval, float64, bool) {
	ch := r.ch
	delta, dist, ok := r.lineRoot(g, hat, gap, e, held)
	if !ok {
		return intervaljet.Interval{}, 0, false
	}
	m := ch.members[k]
	shift := delta
	axisPoint, axis := cyPoint, hat
	if m.spec.Kind == spherepipe.PlaneWall {
		shift = dist
		var ok bool
		if axis, ok = nv.unit(); !ok {
			return intervaljet.Interval{}, 0, false
		}
		axisPoint = ch.sphere.Centre
	}
	out, ok := turnedParam(m.pipe, e, axisPoint, axis, shift)
	if !ok {
		return intervaljet.Interval{}, 0, false
	}
	return out, dist, true
}

// lineRoot is lineRootParam's root enclosure, by edgeParam's derivation. It returns δ, the bound of e's distance
// from the member's own seam line, and dist, the upper end of √(δ² + s²), a bound of the distance from e to the
// exact root E_J. ok is false where edgeParam refuses: the float root cannot be told from the other root, or the
// seam meets the base too nearly tangentially for its rounding.
func (r *chainRewrite) lineRoot(g, hat ivec, gap float64, e, held r3.Vec) (float64, float64, bool) {
	ch := r.ch
	ev, sv := ivecOf(e), ivecOf(ch.sphere.Centre)
	es := ev.sub(sv)
	off, ok2 := ev.sub(g).offAxis(hat)
	pv := ivDot(es, hat)
	if !ok2 || !(pv.Lo > 0 || pv.Hi < 0) {
		return 0, 0, false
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
		return 0, 0, false
	}
	radRoot, _ := rad.Sqrt()
	near := intervaljet.Point(p).Add(radRoot).Lo
	s := intervaljet.Up(bigK / near)
	// Δ on the plane, and the whole distance from e to E_J: √(δ² + s²).
	full, _ := intervaljet.Point(delta).Sq().Add(intervaljet.Point(s).Sq()).Sqrt()
	// E_J is also the root nearest the held vertex: the other lies at least |P| + √(P² − K) − δ from e.
	toHeld, _ := ivDot(ivecOf(held).sub(ev), ivecOf(held).sub(ev)).Sqrt()
	if !(proofbound.AbsSumUpper(toHeld.Hi, toHeld.Hi, full.Hi) < intervaljet.Down(near-delta)) {
		return 0, 0, false
	}
	return delta, full.Hi, true
}

// turnedParam encloses member pipe's station parameter of every point within shift of the float point e, measured
// normal to the member's axis (through axisPoint along the unit axis): Param(e) widened by the angle the displacement
// can turn about the axis. Points shift apart and at least ρ = dist(e, axis) − shift from the axis turn by at most
// 2·asin(shift/(2ρ)) ≤ shift/(ρ·√(1 − (shift/(2ρ))²)), and |du| ≤ |dθ| while |u| ≤ 1. ok is false when ρ ≤ 0 or the
// enclosure reaches |u| = 1.
func turnedParam(pipe spherepipe.Member, e, axisPoint r3.Vec, axis ivec, shift float64) (intervaljet.Interval, bool) {
	ev := ivecOf(e)
	dist, ok3 := ev.sub(ivecOf(axisPoint)).offAxis(axis)
	rho := intervaljet.Down(dist.Lo - shift)
	u := pipe.Param(e)
	if !ok3 || !(rho > 0) || !u.FiniteOrdered() {
		return intervaljet.Interval{}, false
	}
	half, ok4 := intervaljet.Point(shift).Div(intervaljet.Point(rho).Add(intervaljet.Point(rho)))
	// cosHalf² = 1 − (Δ/(2ρ))², the cosine of the largest half-turn.
	cosHalf2 := intervaljet.Point(1).Sub(intervaljet.Point(half.Hi).Sq())
	if !ok4 || !(cosHalf2.Lo > 0) {
		return intervaljet.Interval{}, false
	}
	cosHalf, _ := cosHalf2.Sqrt()
	wd := intervaljet.Up(shift / intervaljet.Point(rho).Mul(cosHalf).Lo)
	out := intervaljet.Interval{Lo: intervaljet.Down(u.Lo - wd), Hi: intervaljet.Up(u.Hi + wd)}
	if !out.FiniteOrdered() || !(out.Lo > -1 && out.Hi < 1) {
		return intervaljet.Interval{}, false
	}
	return out, true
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
