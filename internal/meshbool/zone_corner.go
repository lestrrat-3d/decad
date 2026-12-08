package meshbool

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// This file certifies the planar corner of a crossing of two circle intervals and charges its triangles
// (agent-docs/flush-contact-design.md §4.4.1, "The corner certificate"). Every vertex of a charged planar triangle,
// read with the vertices that lie on its sides, gets a true point: an interior vertex certified in the true face is its
// own, the held crossing stands for the true crossing p, a run vertex near the crossing lies on an arc of its circle
// in held order, and another outline vertex lies within its radius. K1 checks that every such polygon maps onto a
// positively oriented piece, K2 that the lens a face inside its circle adds at p meets no piece across p, and K3 that
// the disc W holds every vertex certified by a circle. Each triangle then takes the largest move of its vertices plus
// the sagitta of its run sides.

type vertexKind int8

const (
	// vertexPinned is an interior vertex certified in the true face: its own true point.
	vertexPinned vertexKind = iota
	// vertexCorner is the held crossing: its true point is p.
	vertexCorner
	// vertexWindow is a run vertex inside W: its true point lies on the arc of its circle within rho of it.
	vertexWindow
	// vertexDisc is any other outline vertex: its true point lies within rho of it.
	vertexDisc
)

// cornerVertex is one vertex of a charged polygon: its key, exact held point and kind; for a window the circle and
// the arc's ends, the one before the other about the centre first; rho the radius its true point lies within (for a
// window, the vertex radius plus the circle's Bound); and disp, the largest move to its true point.
type cornerVertex struct {
	key    string
	at     [3]*big.Rat
	kind   vertexKind
	circle int
	ends   [2]proofbound.IvVec3
	rho    float64
	disp   float64
}

func (v cornerVertex) fixed() bool { return v.kind == vertexPinned || v.kind == vertexCorner }

// cornerRefusal is the refusal of a crossing whose corner the certificate cannot charge.
func cornerRefusal(what string) error {
	return ErrUnclassifiableContact(`a flush crossing's corner ` + what)
}

// chargeCorner charges the planar triangles near the crossing (§4.4.1, "The corner certificate").
func (z *zoneCharge) chargeCorner(fr *cornerFrame, kept []KeptFacet, boxes [][2]r3.Vec, charged []int) error {
	region := boxes[charged[0]]
	for _, i := range charged[1:] {
		region = joinBoxes(region, boxes[i])
	}
	// Every planar triangle that may share a side with a charged one counts its sides. A vertex of one triangle that
	// lies inside the side of another splits that side, so two triangles meet along equal pieces. A piece no other
	// planar triangle shares lies on the result face's outline.
	var near []int
	verts := newZoneVerts()
	for i := range kept {
		if !boxesMeet(boxes[i], region) || !z.plane.holdsX(kept[i].V[:]...) {
			continue
		}
		near = append(near, i)
		for k := range 3 {
			verts.add(keyOfKept(kept[i], k), kept[i].V[k])
		}
	}
	total := map[[2]string]int{}
	for _, i := range near {
		for k := range 3 {
			for _, piece := range sidePieces(kept[i], k, verts) {
				total[piece.key()]++
			}
		}
	}
	outline := map[string]struct{}{}
	for key, n := range total {
		if n > 2 {
			return cornerRefusal(`has a side shared by three triangles`)
		}
		if n == 1 {
			outline[key[0]], outline[key[1]] = struct{}{}, struct{}{}
		}
	}
	classified := map[string]cornerVertex{}
	classify := func(key string, at proof.Xpt) (cornerVertex, error) {
		if v, ok := classified[key]; ok {
			return v, nil
		}
		_, onOutline := outline[key]
		v, err := fr.classify(key, at, onOutline)
		if err != nil {
			return cornerVertex{}, err
		}
		classified[key] = v
		return v, nil
	}
	polys := make([][]cornerVertex, len(charged))
	for n, i := range charged {
		var poly []cornerVertex
		for k := range 3 {
			for _, piece := range sidePieces(kept[i], k, verts) {
				v, err := classify(piece.a, piece.pa)
				if err != nil {
					return err
				}
				poly = append(poly, v)
			}
		}
		polys[n] = poly
		delta, err := fr.certify(kept[i], poly)
		if err != nil {
			return err
		}
		for k := range kept[i].Beta {
			kept[i].Beta[k] = max(kept[i].Beta[k], delta)
		}
		kept[i].Delta = max(kept[i].Delta, delta)
	}
	return fr.lensAtCrossing(polys)
}

// frame reads the crossing's circles in the exact plane, encloses p, and finds W.
func (z *zoneCharge) frame() (*cornerFrame, error) {
	fr := &cornerFrame{z: z, n: z.plane.n, xh: z.XH}
	if !z.Arcs {
		return nil, cornerRefusal(`has a run that does not turn one way about its circle's centre`)
	}
	fr.nIv = pointIv(fr.n)
	fr.nLen = sqrtUp(ratDot(fr.n, fr.n))
	for i := 1; i < 3; i++ {
		if new(big.Rat).Abs(fr.n[i]).Cmp(new(big.Rat).Abs(fr.n[fr.axis])) > 0 {
			fr.axis = i
		}
	}
	for f, c := range z.Circles {
		fr.c[f] = ratVec(c.C)
		fr.cIv[f] = pointIv(fr.c[f])
		fr.r[f], fr.rf[f], fr.bound[f] = floatRat(c.R), c.R, c.Bound
		if ratDot(fr.n, ratSub(fr.c[f], z.plane.o)).Sign() != 0 {
			return nil, cornerRefusal(`has a circle whose centre is off the carrier plane`)
		}
	}
	// p is the meeting point of the two circles nearer the held crossing, with the other far from it (I7).
	cands, ok := fr.meet(0, fr.c[1], fr.r[1])
	if !ok {
		return nil, cornerRefusal(`has circles that do not meet`)
	}
	reach := func(s [2][3]*big.Rat) (*big.Rat, *big.Rat) {
		a, b := ratSub(s[0], fr.xh), ratSub(s[1], fr.xh)
		da, db := ratDot(a, a), ratDot(b, b)
		if da.Cmp(db) > 0 {
			da, db = db, da
		}
		return da, db
	}
	lo0, hi0 := reach(cands[0])
	lo1, hi1 := reach(cands[1])
	switch {
	case hi0.Cmp(lo1) < 0:
		fr.pEnds = cands[0]
		fr.pDist = sqrtUp(hi0)
	case hi1.Cmp(lo0) < 0:
		fr.pEnds = cands[1]
		fr.pDist = sqrtUp(hi1)
	default:
		return nil, cornerRefusal(`cannot tell which meeting point of its circles is the crossing`)
	}
	fr.p = segIv(fr.pEnds[0], fr.pEnds[1])
	move, ok := fr.crossMove()
	if !ok {
		return nil, cornerRefusal(`has circles whose Bounds allow them not to cross`)
	}
	fr.pMove = move
	rw, ok := fr.arcRadius()
	if !ok {
		return nil, cornerRefusal(`has no disc in which each outline is the arc of its circle`)
	}
	fr.rW = rw
	return fr, nil
}

// arcRadius is the radius of W: the largest r, rounded down, for which every outline edge of each face within r plus
// its width of the held crossing lies on that face's run, each run's open ends lie farther than r plus their widths,
// and r + Bound stays below each circle's radius. Inside W each true outline is then the arc of its circle.
func (fr *cornerFrame) arcRadius() (float64, bool) {
	z := fr.z
	r := math.Inf(1)
	for f := range fr.rf {
		r = min(r, down(fr.rf[f]-up(fr.bound[f])))
	}
	onRun := func(f int, a, b r3.Vec) bool {
		for _, e := range z.Run[f] {
			if e.A == a && e.B == b {
				return true
			}
		}
		return false
	}
	for _, e := range z.Edges {
		if onRun(e.Face, e.A, e.B) {
			continue
		}
		d := sqrtDown(segDist2(fr.xh, ratVec(e.A), ratVec(e.B)))
		r = min(r, down(d-up(e.Width)))
	}
	for _, run := range z.Run {
		if len(run) == 0 {
			return 0, false
		}
		first, last := run[0], run[len(run)-1]
		if first.A == last.B {
			continue
		}
		for _, end := range [2]struct {
			p r3.Vec
			w float64
		}{{first.A, max(first.RA, first.RB)}, {last.B, max(last.RA, last.RB)}} {
			d := ratSub(ratVec(end.p), fr.xh)
			r = min(r, down(sqrtDown(ratDot(d, d))-up(end.w)))
		}
	}
	return r, r > 0 && !math.IsInf(r, 0)
}

// within reports whether |x − xh| + rho < r_W, exactly.
func (fr *cornerFrame) within(x [3]*big.Rat, rho float64) bool {
	room := new(big.Rat).Sub(floatRat(fr.rW), floatRat(rho))
	if room.Sign() <= 0 {
		return false
	}
	d := ratSub(x, fr.xh)
	return ratDot(d, d).Cmp(new(big.Rat).Mul(room, room)) < 0
}

// classify gives the vertex at its true-point kind (§4.4.1, "True point of each polygon vertex").
func (fr *cornerFrame) classify(key string, at proof.Xpt, onOutline bool) (cornerVertex, error) {
	x := xptRat(at)
	v := cornerVertex{key: key, at: x}
	switch {
	case fr.z.atCrossing(at):
		v.kind, v.disp = vertexCorner, fr.pDist
		return v, nil
	case !onOutline:
		if !fr.inFace(x) {
			return cornerVertex{}, cornerRefusal(`has an interior vertex not certified in the true face`)
		}
		v.kind = vertexPinned
		return v, nil
	}
	if f, w, ok := fr.runOf(x); ok {
		rho := proofbound.AbsSumUpper(w, fr.bound[f])
		if fr.within(x, rho) && ratLess(new(big.Rat).Mul(floatRat(rho), big.NewRat(2, 1)), fr.rf[f]) {
			ends, err := fr.window(f, x, rho)
			if err != nil {
				return cornerVertex{}, err
			}
			v.kind, v.circle, v.ends, v.rho, v.disp = vertexWindow, f, ends, rho, rho
			return v, nil
		}
	}
	w, ok := fr.widthAt(x)
	if !ok {
		return cornerVertex{}, cornerRefusal(`has an outline vertex off the held outlines`)
	}
	v.kind, v.rho, v.disp = vertexDisc, w, w
	return v, nil
}

// runOf returns the face whose run holds x on one of its held edges, exactly, and the largest width of those edges.
// A point on both runs, or on neither, answers false.
func (fr *cornerFrame) runOf(x [3]*big.Rat) (int, float64, bool) {
	face, w := -1, 0.0
	for f, run := range fr.z.Run {
		for _, e := range run {
			if !onSegment(x, [2]r3.Vec{e.A, e.B}) {
				continue
			}
			if face >= 0 && face != f {
				return 0, 0, false
			}
			face, w = f, max(w, e.RA, e.RB)
		}
	}
	return face, w, face >= 0
}

// widthAt returns the largest width of the held outline edges that hold x, exactly.
func (fr *cornerFrame) widthAt(x [3]*big.Rat) (float64, bool) {
	w, ok := 0.0, false
	for _, e := range fr.z.Edges {
		if onSegment(x, [2]r3.Vec{e.A, e.B}) {
			w, ok = max(w, e.Width), true
		}
	}
	return w, ok
}

// window is the arc of circle f within rho of the run vertex x, clipped at p on the side of the held crossing that x
// is not on: by the end correspondence and the arrangement, a run vertex after the held crossing about the centre has
// its true point after p. A clip that the boxes cannot decide keeps the larger arc.
func (fr *cornerFrame) window(f int, x [3]*big.Rat, rho float64) ([2]proofbound.IvVec3, error) {
	meets, ok := fr.meet(f, x, floatRat(rho))
	if !ok {
		return [2]proofbound.IvVec3{}, cornerRefusal(`has a run vertex farther than its radius from its circle`)
	}
	ends := [2]proofbound.IvVec3{segIv(meets[0][0], meets[0][1]), segIv(meets[1][0], meets[1][1])}
	side := fr.turn(fr.c[f], fr.xh, x)
	if side == 0 {
		return [2]proofbound.IvVec3{}, cornerRefusal(`has a run vertex in line with the crossing and the centre`)
	}
	c := fr.cIv[f]
	pAfter0 := fr.turnIv(c, ends[0], fr.p)
	pBefore1 := fr.turnIv(c, fr.p, ends[1])
	if side > 0 {
		if pBefore1.Hi.Sign() < 0 {
			return [2]proofbound.IvVec3{}, cornerRefusal(`has a run vertex whose arc lies before the crossing`)
		}
		if pAfter0.Lo.Sign() > 0 && pBefore1.Lo.Sign() > 0 {
			ends[0] = fr.p
		}
		return ends, nil
	}
	if pAfter0.Hi.Sign() < 0 {
		return [2]proofbound.IvVec3{}, cornerRefusal(`has a run vertex whose arc lies after the crossing`)
	}
	if pAfter0.Lo.Sign() > 0 && pBefore1.Lo.Sign() > 0 {
		ends[1] = fr.p
	}
	return ends, nil
}

// inFace reports whether the interior vertex x lies in the true face: inside W on its face's side of a circle beyond
// the circle's Bound, or inside one face's held outline by parity and farther than every width of that outline's
// edges from them, so that the face's true outline does not pass x (F3).
func (fr *cornerFrame) inFace(x [3]*big.Rat) bool {
	if fr.within(x, 0) {
		for f := range fr.c {
			d := ratSub(x, fr.c[f])
			d2 := ratDot(d, d)
			if fr.z.Inside[f] {
				in := new(big.Rat).Sub(fr.r[f], floatRat(fr.bound[f]))
				if in.Sign() > 0 && d2.Cmp(new(big.Rat).Mul(in, in)) < 0 {
					return true
				}
				continue
			}
			out := new(big.Rat).Add(fr.r[f], floatRat(fr.bound[f]))
			if d2.Cmp(new(big.Rat).Mul(out, out)) > 0 {
				return true
			}
		}
	}
	for f := range 2 {
		if fr.insideOutline(f, x) {
			return true
		}
	}
	return false
}

// insideOutline reports whether x lies inside face f's held outline (an odd number of its edges cross the ray from x
// along the first kept coordinate of the projection) and farther than each edge's width from it.
func (fr *cornerFrame) insideOutline(f int, x [3]*big.Rat) bool {
	u, w := (fr.axis+1)%3, (fr.axis+2)%3
	crossings := 0
	seen := false
	for _, e := range fr.z.Edges {
		if e.Face != f {
			continue
		}
		seen = true
		a, b := ratVec(e.A), ratVec(e.B)
		width := floatRat(e.Width)
		if segDist2(x, a, b).Cmp(new(big.Rat).Mul(width, width)) <= 0 {
			return false
		}
		if (a[w].Cmp(x[w]) > 0) == (b[w].Cmp(x[w]) > 0) {
			continue
		}
		// The edge crosses the line through x; count it when the crossing lies past x along u.
		t := new(big.Rat).Quo(new(big.Rat).Sub(x[w], a[w]), new(big.Rat).Sub(b[w], a[w]))
		at := new(big.Rat).Add(a[u], new(big.Rat).Mul(t, new(big.Rat).Sub(b[u], a[u])))
		if at.Cmp(x[u]) > 0 {
			crossings++
		}
	}
	return seen && crossings%2 == 1
}

// boxOf is a fixed vertex's true point: itself, or p's box.
func (fr *cornerFrame) boxOf(v cornerVertex) proofbound.IvVec3 {
	if v.kind == vertexCorner {
		return fr.p
	}
	return pointIv(v.at)
}

// arcOf is the arc of the circle a vertex's true point lies on, for the vertices circleOf pairs: a window's arc, or
// the held crossing as the one-point arc at p.
func (fr *cornerFrame) arcOf(v cornerVertex) [2]proofbound.IvVec3 {
	if v.kind == vertexCorner {
		return [2]proofbound.IvVec3{fr.p, fr.p}
	}
	return v.ends
}

// circleOf is the circle two polygon vertices' true points share an arc of: a window's, or -1 when neither is one.
func circleOf(a, b cornerVertex) (int, bool) {
	switch {
	case a.kind == vertexWindow && (b.kind == vertexCorner || b.kind == vertexWindow && b.circle == a.circle):
		return a.circle, true
	case b.kind == vertexWindow && a.kind == vertexCorner:
		return b.circle, true
	}
	return -1, false
}

// edgeHolds is K1 for one polygon edge: orient(q, a*, b*) > 0 for every true point a* of a and b* of b.
func (fr *cornerFrame) edgeHolds(q [3]*big.Rat, a, b cornerVertex) bool {
	qv := pointIv(q)
	if f, ok := circleOf(a, b); ok {
		aw, bw := fr.arcOf(a), fr.arcOf(b)
		held := func(v cornerVertex) [3]*big.Rat {
			if v.kind == vertexCorner {
				return fr.xh
			}
			return v.at
		}
		order := fr.turn(fr.c[f], held(a), held(b))
		return order != 0 && fr.secantHolds(q, f, aw, bw, order > 0)
	}
	switch {
	case a.fixed() && b.fixed():
		return fr.fixedHolds(qv, fr.boxOf(a), fr.boxOf(b))
	case a.kind == vertexWindow && b.fixed():
		return fr.arcHolds(qv, a.circle, a.ends, a.rho, fr.boxOf(b), false)
	case b.kind == vertexWindow && a.fixed():
		return fr.arcHolds(qv, b.circle, b.ends, b.rho, fr.boxOf(a), true)
	}
	disc := func(v cornerVertex) (proofbound.IvVec3, float64) {
		if v.fixed() {
			return fr.boxOf(v), 0
		}
		return pointIv(v.at), v.rho
	}
	da, ra := disc(a)
	db, rb := disc(b)
	return fr.discHolds(qv, da, ra, db, rb)
}

// certify runs K1 on one charged triangle read as its polygon and returns its charge δ_t: the largest move of a
// vertex to its true point, plus the sagitta of its sides along one circle, plus twice the circles' Bounds (the true
// face lies within them of the face the circles bound), plus pMove, how far the true circles' meeting point lies from
// p.
func (fr *cornerFrame) certify(t KeptFacet, poly []cornerVertex) (float64, error) {
	held := fr.turn(xptRat(t.V[0]), xptRat(t.V[1]), xptRat(t.V[2]))
	pinned := true
	for _, v := range poly {
		pinned = pinned && v.kind == vertexPinned
	}
	lambda := proofbound.AbsSumUpper(fr.bound[0], fr.bound[0], fr.bound[1], fr.bound[1], fr.pMove)
	switch {
	case held < 0:
		return 0, cornerRefusal(`has a triangle that turns against its face`)
	case held == 0 && !pinned:
		return 0, cornerRefusal(`has a degenerate triangle with a moving vertex`)
	case pinned:
		// Every vertex keeps its held point, so the piece is the triangle itself.
		return lambda, nil
	}
	if err := fr.kernelHolds(poly); err != nil {
		return 0, err
	}
	disp, sag := 0.0, 0.0
	for k, a := range poly {
		b := poly[(k+1)%len(poly)]
		disp = max(disp, a.disp)
		f, ok := circleOf(a, b)
		if !ok {
			continue
		}
		chord := proofbound.AbsSumUpper(lenUp(pointIv(ratSub(fr.heldOf(a), fr.heldOf(b)))), a.disp, b.disp)
		s, ok := arcSag(chord, fr.rf[f])
		if !ok {
			return 0, cornerRefusal(`has a run side as long as its circle's diameter`)
		}
		sag = max(sag, s)
	}
	return proofbound.AbsSumUpper(disp, sag, lambda), nil
}

// crossMove bounds how far the meeting point of two circles within the Bounds b_0, b_1 of the nominal ones lies from
// the nominal p. Every such pair must still cross: r_i > b_i and |r_0 − r_1| + b_0 + b_1 < D < r_0 + r_1 − b_0 − b_1.
func (fr *cornerFrame) crossMove() (float64, bool) {
	w := ratSub(fr.c[1], fr.c[0])
	d2 := ratDot(w, w)
	r0, r1 := fr.r[0], fr.r[1]
	b0, b1 := floatRat(fr.bound[0]), floatRat(fr.bound[1])
	bsum := new(big.Rat).Add(b0, b1)
	diff := new(big.Rat).Abs(new(big.Rat).Sub(r0, r1))
	diff.Add(diff, bsum)
	sum := new(big.Rat).Sub(new(big.Rat).Add(r0, r1), bsum)
	if r0.Cmp(b0) <= 0 || r1.Cmp(b1) <= 0 || new(big.Rat).Mul(diff, diff).Cmp(d2) >= 0 || sum.Sign() <= 0 ||
		new(big.Rat).Mul(sum, sum).Cmp(d2) <= 0 {
		return 0, false
	}
	d, ok := rsqrt(rpt(d2))
	if !ok {
		return 0, false
	}
	r02 := new(big.Rat).Mul(r0, r0)
	num := new(big.Rat).Sub(r02, new(big.Rat).Mul(r1, r1))
	a, ok := rquo(rpt(num.Add(num, d2)), rmul(rint(2), d))
	if !ok {
		return 0, false
	}
	h, ok := rsqrt(rsub(rpt(r02), rmul(a, a)))
	if !ok {
		return 0, false
	}
	return crossMove([2]rival{rpt(r0), rpt(r1)}, a, h, d, fr.bound)
}

func (fr *cornerFrame) heldOf(v cornerVertex) [3]*big.Rat {
	if v.kind == vertexCorner {
		return fr.xh
	}
	return v.at
}

// kernelHolds picks the point q of K1 and tests the polygon's edges from it. A triangle with a pinned vertex uses that
// vertex as q and tests only the opposite edge; one with the held crossing as a vertex does the same from both ends of
// p's segment, since every orientation is linear in q. Otherwise q is a point of the kernel of the polygon at its held
// points, p and the arcs' ends.
func (fr *cornerFrame) kernelHolds(poly []cornerVertex) error {
	n := len(poly)
	apex := -1
	if n == 3 {
		for k, v := range poly {
			if v.kind == vertexPinned || (v.kind == vertexCorner && apex < 0) {
				apex = k
			}
		}
	}
	if apex >= 0 {
		a, b := poly[(apex+1)%3], poly[(apex+2)%3]
		qs := [][3]*big.Rat{poly[apex].at}
		if poly[apex].kind == vertexCorner {
			qs = fr.pEnds[:]
		}
		for _, q := range qs {
			if !fr.edgeHolds(q, a, b) {
				return cornerRefusal(`has a triangle that may fold`)
			}
		}
		return nil
	}
	q, ok := fr.kernelPoint(poly)
	if !ok {
		return cornerRefusal(`has a polygon with no kernel point`)
	}
	for k := range poly {
		if !fr.edgeHolds(q, poly[k], poly[(k+1)%n]) {
			return cornerRefusal(`has a polygon that may fold`)
		}
	}
	return nil
}

// kernelPoint is a point of the plane, exact, inside every half-plane left of an edge between the candidate
// positions of consecutive polygon vertices (held points, p, the arcs' ends), found in floats on the projection that
// drops fr.axis and lifted onto the plane. K1 tests it exactly, so its accuracy only decides whether K1 can pass.
func (fr *cornerFrame) kernelPoint(poly []cornerVertex) ([3]*big.Rat, bool) {
	u, w := (fr.axis+1)%3, (fr.axis+2)%3
	flip := fr.n[fr.axis].Sign() < 0
	flat := func(x proofbound.IvVec3) [2]float64 {
		mid := func(i int) float64 {
			m := new(big.Rat).Add(x[i].Lo, x[i].Hi)
			f, _ := m.Quo(m, big.NewRat(2, 1)).Float64()
			return f
		}
		return [2]float64{mid(u), mid(w)}
	}
	cands := make([][][2]float64, len(poly))
	var centre [2]float64
	for k, v := range poly {
		switch v.kind {
		case vertexCorner:
			cands[k] = [][2]float64{flat(fr.p)}
		case vertexWindow:
			cands[k] = [][2]float64{flat(v.ends[0]), flat(v.ends[1])}
		default:
			cands[k] = [][2]float64{flat(pointIv(v.at))}
		}
		c := cands[k][0]
		centre = [2]float64{centre[0] + c[0]/float64(len(poly)), centre[1] + c[1]/float64(len(poly))}
	}
	const span = 1e3
	ker := [][2]float64{{centre[0] - span, centre[1] - span}, {centre[0] + span, centre[1] - span},
		{centre[0] + span, centre[1] + span}, {centre[0] - span, centre[1] + span}}
	for k := range poly {
		for _, a := range cands[k] {
			for _, b := range cands[(k+1)%len(poly)] {
				from, to := a, b
				if flip {
					from, to = b, a
				}
				ker = clipLeft(ker, from, to)
				if len(ker) == 0 {
					return [3]*big.Rat{}, false
				}
			}
		}
	}
	var q2 [2]float64
	for _, p := range ker {
		q2 = [2]float64{q2[0] + p[0]/float64(len(ker)), q2[1] + p[1]/float64(len(ker))}
	}
	var q [3]*big.Rat
	q[u], q[w] = floatRat(q2[0]), floatRat(q2[1])
	// n·(q − o) = 0 fixes the dropped coordinate.
	o := fr.z.plane.o
	rest := new(big.Rat).Add(new(big.Rat).Mul(fr.n[u], new(big.Rat).Sub(q[u], o[u])),
		new(big.Rat).Mul(fr.n[w], new(big.Rat).Sub(q[w], o[w])))
	q[fr.axis] = new(big.Rat).Sub(o[fr.axis], rest.Quo(rest, fr.n[fr.axis]))
	return q, true
}

// clipLeft keeps the part of the convex polygon left of the directed line from a to b.
func clipLeft(poly [][2]float64, a, b [2]float64) [][2]float64 {
	side := func(p [2]float64) float64 { return (b[0]-a[0])*(p[1]-a[1]) - (b[1]-a[1])*(p[0]-a[0]) }
	var out [][2]float64
	for i, p := range poly {
		q := poly[(i+1)%len(poly)]
		sp, sq := side(p), side(q)
		if sp > 0 {
			out = append(out, p)
		}
		if (sp > 0) != (sq > 0) && sp != sq {
			t := sp / (sp - sq)
			out = append(out, [2]float64{p[0] + t*(q[0]-p[0]), p[1] + t*(q[1]-p[1])})
		}
	}
	if len(out) < 3 {
		return nil
	}
	return out
}

// lensAtCrossing is K2: for each face inside its circle, the lens between the chord its result edge at the crossing
// stands for and the arc adds area beyond the chord. The other face's first run vertex c after the crossing must then
// lie beyond the tangent of that circle at p for every true point c* in its arc, (c* − p)·(p − C) > 0, so the other
// side's chord at p leaves the disc and meets no lens. Every polygon edge from the crossing to a run vertex of the
// other circle is tested.
func (fr *cornerFrame) lensAtCrossing(polys [][]cornerVertex) error {
	for f, inside := range fr.z.Inside {
		if !inside {
			continue
		}
		g := 1 - f
		var cs []cornerVertex
		for _, poly := range polys {
			for k, a := range poly {
				b := poly[(k+1)%len(poly)]
				if a.kind == vertexCorner && b.kind == vertexWindow && b.circle == g {
					cs = append(cs, b)
				} else if b.kind == vertexCorner && a.kind == vertexWindow && a.circle == g {
					cs = append(cs, a)
				}
			}
		}
		if len(cs) == 0 {
			return cornerRefusal(`has no run side of the second circle at the crossing`)
		}
		pc := proofbound.IvVec3Sub(fr.p, fr.cIv[f])
		for _, c := range cs {
			var low *big.Rat
			for _, e := range c.ends {
				o := proofbound.IvVec3Dot(proofbound.IvVec3Sub(e, fr.p), pc).Lo
				if low == nil || o.Cmp(low) < 0 {
					low = o
				}
			}
			if !ratMore(low, proofbound.ProductUpper(lenUp(pc), fr.arcCap(g, c.rho))) {
				return cornerRefusal(`has a chord at the crossing that turns back into the other circle`)
			}
		}
	}
	return nil
}
