package meshbool

import (
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/surfacenormal"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file lets the tangency gate leave a face pair to the mesh pass when every true contact of the two faces lies on
// the rim of an admitted flush pair (agent-docs/flush-contact-design.md §4.10).

// flushRimDefers reports whether the gate may defer face pair (ga of bmA, gb of bmB), whose near contacts are nc, in
// either order of the two faces.
func flushRimDefers(bmA, bmB *BoolMesh, ga, gb faceFacets, nc NearContacts) (bool, error) {
	ff := bmA.Flush
	if ff == nil || bmB.Flush != ff || bmA == bmB || len(ga.facets) == 0 || len(gb.facets) == 0 {
		return false, nil
	}
	ok, err := ff.rimDefers(bmA, ga, nc.CloseA, bmB, gb, nc.CloseB)
	if err != nil || ok {
		return ok, err
	}
	return ff.rimDefers(bmB, gb, nc.CloseB, bmA, ga, nc.CloseA)
}

func (ff *FlushFaces) opOf(bm *BoolMesh) *flushOperand {
	for _, op := range ff.ops {
		if op.bm == bm {
			return op
		}
	}
	return nil
}

// rimPlane is the plane P of a flush pair's face S read exactly, and the side sense of P a face C beside S lies on.
type rimPlane struct {
	n, p0 [3]*big.Rat
	nn    *big.Rat
	sense int
}

func (rp *rimPlane) at(v r3.Vec) *big.Rat { return ratDot(rp.n, ratSub(ratVec(v), rp.p0)) }

// clearOf reports whether held point v, which may move by beta, lies strictly on side sign of P.
func (rp *rimPlane) clearOf(v r3.Vec, beta float64, sign int) bool {
	d := rp.at(v)
	if d.Sign() != sign || math.IsInf(beta, 1) {
		return false
	}
	b := new(big.Rat).SetFloat64(beta)
	return new(big.Rat).Mul(d, d).Cmp(new(big.Rat).Mul(new(big.Rat).Mul(b, b), rp.nn)) > 0
}

// rimDefers decides face F of bmX against face C of bmY. C is a planar carrier face beside a face S of its own
// operand; every true point of C lies on one side of S's plane P and meets P only on C's rim edges, shared with S
// (§4.10). F is then either a carrier face in P flush with S, or a cylinder that meets P along its seam with such a
// face and whose true contact with C is the seam's certified crossing of the rim (§4.11), or a planar face whose close
// facets each lie beyond such a plane P (§4.12). C may end on several flush faces, so each neighbour S is tried. Only faces
// proven to lie where they are held count (provenFace).
func (ff *FlushFaces) rimDefers(bmX *BoolMesh, F faceFacets, closeF []int, bmY *BoolMesh, C faceFacets, closeC []int) (bool, error) {
	ox, oy := ff.opOf(bmX), ff.opOf(bmY)
	if ox == nil || oy == nil || C.source == nil {
		return false, nil
	}
	fc := oy.head(bmY.Src[C.facets[0]])
	if fc == nil || !fc.planar {
		return false, nil
	}
	if carrier, err := oy.carrierOf(ff.budget, fc); err != nil || !carrier {
		return false, err
	}
	edges, err := oy.heldOutline(ff.budget, fc)
	if err != nil {
		return false, err
	}
	tried := map[int]struct{}{}
	beyond := map[int]struct{}{}
	f0 := ox.head(bmX.Src[F.facets[0]])
	// The cylinder of §4.11 is read from its own exact record.
	if f0 == nil {
		return false, nil
	}
	if f0.planar {
		if ok, err := ox.provenFace(ff.budget, f0); err != nil || !ok {
			return false, err
		}
	}
	if ok, err := oy.provenFace(ff.budget, fc); err != nil || !ok {
		return false, err
	}
	for _, cand := range edges {
		if _, done := tried[cand.g]; done {
			continue
		}
		tried[cand.g] = struct{}{}
		fs := oy.head(cand.g)
		if fs == nil || !fs.planar {
			continue
		}
		if carrier, err := oy.carrierOf(ff.budget, fs); err != nil || !carrier {
			if err != nil {
				return false, err
			}
			continue
		}
		rp, rims, ok, err := ff.sideOfRim(oy, fc, edges, cand.g, newFacetPlane(bmY, fs.first))
		if err != nil {
			return false, err
		}
		if !ok {
			continue
		}
		if ok, err := oy.provenFace(ff.budget, fs); err != nil {
			return false, err
		} else if !ok {
			continue
		}
		if done, err := ff.contactOnRim(ox, F, closeF, oy, fs, C, closeC, rp, rims); err != nil || done {
			return done, err
		}
		if !f0.planar {
			continue
		}
		if err := ff.addBeyondRim(ox, f0, closeF, oy, fs, rp, beyond); err != nil {
			return false, err
		}
	}
	return len(beyond) > 0 && len(beyond) == len(closeF), nil
}

// addBeyondRim adds to beyond the facets of closeF whose true pieces lie on the far side of P from C and meet P only on
// a seam F shares with a face W flush with S (§4.12). F (f0), C (fc) and S (fs) are proven to lie in their held planes,
// so the true piece of a facet whose outline edges are straight is the triangle on its corners' true points.
func (ff *FlushFaces) addBeyondRim(ox *flushOperand, f0 *flushFace, closeF []int, oy *flushOperand,
	fs *flushFace, rp *rimPlane, beyond map[int]struct{}) error {
	bm := ox.bm
	straight, reach, err := ox.outlineReach(ff.budget, f0)
	if err != nil {
		return err
	}
	edges, err := ox.heldOutline(ff.budget, f0)
	if err != nil {
		return err
	}
	// seam holds the ends of F's edges in P, true where every such edge there borders a face flush with S.
	seam, flush := map[int]bool{}, map[int]bool{}
	for _, e := range edges {
		if rp.at(bm.Verts[e.a]).Sign() != 0 || rp.at(bm.Verts[e.b]).Sign() != 0 {
			continue
		}
		flat, known := flush[e.g]
		if w := ox.head(e.g); !known {
			ok, err := ox.provenFace(ff.budget, w)
			if err != nil {
				return err
			}
			if ok {
				v, err := ff.pair(bm, w.first, oy.bm, fs.first)
				if err != nil {
					return err
				}
				flat = v.Clear && !v.Separated
			}
		}
		flush[e.g] = flat
		for _, v := range [2]int{e.a, e.b} {
			held, met := seam[v]
			seam[v] = flat && (held || !met)
		}
	}
	for _, t := range closeF {
		if err := ff.budget.Step(); err != nil {
			return err
		}
		if ox.facetBeyond(f0, t, rp, seam, straight, reach) {
			beyond[t] = struct{}{}
		}
	}
	return nil
}

// provenFace reports whether f lies in its true plane (inTruePlane), and so does every neighbour that alone makes an
// outline edge of f a line: readOutline reads that off the neighbour's held plane.
func (op *flushOperand) provenFace(budget *proofbound.WorkBudget, f *flushFace) (bool, error) {
	if ok, err := op.inTruePlane(budget, f); err != nil || !ok {
		return false, err
	}
	edges, err := op.heldOutline(budget, f)
	if err != nil {
		return false, err
	}
	if err := op.readOutline(budget, f); err != nil {
		return false, err
	}
	seen := map[int]struct{}{}
	for i, e := range edges {
		if _, done := seen[e.g]; done || !f.outline.Edges[i].Line || op.bm.VertexBound[e.a] == 0 && op.bm.VertexBound[e.b] == 0 {
			continue
		}
		seen[e.g] = struct{}{}
		if ok, err := op.inTruePlane(budget, op.head(e.g)); err != nil || !ok {
			return false, err
		}
	}
	return true, nil
}

// inTruePlane reports whether f is a carrier face whose true piece is proven to lie in its held plane. A
// carrier face alone may lie in a plane that rounding moved off the true one, as a wall does whose place is the rounded sum
// of its frame's origin and a sketch coordinate (analyticPlaneFacet). A cap's corners were read against the exact plane its
// record denotes (onCapRecord). A wall states its plane, or shows it by a zero slab. A face an earlier Boolean kept must
// state it.
func (op *flushOperand) inTruePlane(budget *proofbound.WorkBudget, f *flushFace) (bool, error) {
	if f == nil || !f.planar || f.source.DenotationMayDiffer {
		return false, nil
	}
	if carrier, err := op.carrierOf(budget, f); err != nil || !carrier {
		return false, err
	}
	truth := f.source.TruePlane
	if truth != nil {
		return truth.Exact() && truth.Names(f.source.Surface), nil
	}
	return f.source.CapRecord != nil || !f.source.RetainedTag &&
		!slices.ContainsFunc(f.facets, func(t int) bool { return op.bm.Slab(t) != 0 }), nil
}

// outlineReach reads face f's outline and returns its straight edges by their two corners, and how far each outline
// corner lies at most from its true point (§4.3).
func (op *flushOperand) outlineReach(budget *proofbound.WorkBudget, f *flushFace) (map[[2]int]outlineEdge, map[int]float64, error) {
	if err := op.readOutline(budget, f); err != nil {
		return nil, nil, err
	}
	edges, err := op.heldOutline(budget, f)
	if err != nil {
		return nil, nil, err
	}
	straight, reach := map[[2]int]outlineEdge{}, map[int]float64{}
	for i, e := range edges {
		read := f.outline.Edges[i]
		reach[e.a] = max(read.RA, op.bm.VertexBound[e.a])
		reach[e.b] = max(read.RB, op.bm.VertexBound[e.b])
		if read.Straight {
			straight[[2]int{e.a, e.b}] = e
		}
	}
	return straight, reach, nil
}

// facetBeyond reports whether facet t of planar face f has each corner's true point on the far side of rp, or on rp at an
// end of seam, at least one of them beyond it, and no outline edge that could leave the triangle. reach is the outline
// corners' radius; a corner inside f takes its vertex bound.
func (op *flushOperand) facetBeyond(f *flushFace, t int, rp *rimPlane, seam map[int]bool,
	straight map[[2]int]outlineEdge, reach map[int]float64) bool {
	bm, far := op.bm, false
	for k, v := range bm.Tris[t] {
		switch rp.at(bm.Verts[v]).Sign() {
		case rp.sense:
			return false
		case 0:
			if !seam[v] {
				return false
			}
		default:
			r, outline := reach[v]
			if !outline {
				r = bm.VertexBound[v]
			}
			if !rp.clearOf(bm.Verts[v], r, -rp.sense) {
				return false
			}
			far = true
		}
		twin, ok := bm.TwinFacet(t, k)
		if !ok {
			return false
		}
		if bm.Src[twin] != f.src {
			if _, ok := straight[[2]int{v, bm.Tris[t][(k+1)%3]}]; !ok {
				return false
			}
		}
	}
	return far
}

// sideOfRim checks §4.10 for C (fc, its held outline edges) against neighbour s with plane pl, and returns P with the
// side C lies on and C's rim edges: the outline edges lying in P, which must all be shared with s.
func (ff *FlushFaces) sideOfRim(oy *flushOperand, fc *flushFace, edges []outlineEdge, s int, pl facetPlane) (*rimPlane, []outlineEdge, bool, error) {
	bm := oy.bm
	rp := &rimPlane{n: planeNormal(pl), p0: ratVec(pl.a)}
	rp.nn = ratDot(rp.n, rp.n)
	for _, t := range fc.facets {
		for _, v := range bm.Tris[t] {
			if err := ff.budget.Step(); err != nil {
				return nil, nil, false, err
			}
			switch sg := rp.at(bm.Verts[v]).Sign(); {
			case sg == 0:
			case rp.sense == 0:
				rp.sense = sg
			case sg != rp.sense:
				return nil, nil, false, nil
			}
		}
	}
	var rims []outlineEdge
	ends := map[int]struct{}{}
	for _, e := range edges {
		if rp.at(bm.Verts[e.a]).Sign() != 0 || rp.at(bm.Verts[e.b]).Sign() != 0 {
			continue
		}
		if e.g != s {
			return nil, nil, false, nil
		}
		rims = append(rims, e)
		ends[e.a], ends[e.b] = struct{}{}, struct{}{}
	}
	if rp.sense == 0 || len(rims) == 0 {
		return nil, nil, false, nil
	}
	_, reach, err := oy.outlineReach(ff.budget, fc)
	if err != nil {
		return nil, nil, false, err
	}
	plC := newFacetPlane(bm, fc.first)
	nC, _ := bm.Norms[fc.first].Vec().Normalize()
	// kind is 1 for a straight edge, 2 for a circle clear of P, 3 for a tangent circle not yet seen touching P.
	kind := map[int]int{}
	for _, e := range edges {
		if e.g == s {
			continue
		}
		k, seen := kind[e.g]
		if !seen {
			straight, _, err := oy.neighbourOf(ff.budget, fc, plC, nC, e.g)
			if err != nil {
				return nil, nil, false, err
			}
			k = 1
			if !straight {
				k = rimCircle(oy, fc, e.g, rp, planeNormal(plC))
			}
			kind[e.g] = k
		}
		straightness := k
		if k == 0 {
			// The source line speaks for this segment alone, so kind keeps no answer for the neighbour.
			cleared, err := rp.sourceLineClear(ff.budget, oy, fc.source, e)
			if err != nil || !cleared {
				return nil, nil, false, err
			}
			straightness = 1
		}
		for _, v := range [2]int{e.a, e.b} {
			if rp.at(bm.Verts[v]).Sign() == 0 {
				// The true end lies in P and on a rim edge: a straight edge meets P only there, and a tangent
				// circle touches P only at the one point where its ruling meets C's plane, which is this end.
				if _, rim := ends[v]; !rim {
					return nil, nil, false, nil
				}
				if k == 3 {
					kind[e.g] = 2
				}
			} else if straightness == 1 && !rp.clearOf(bm.Verts[v], reach[v], rp.sense) {
				return nil, nil, false, nil
			}
		}
	}
	for _, k := range kind {
		if k == 3 {
			return nil, nil, false, nil
		}
	}
	return rp, rims, true, nil
}

// sourceLineClear binds one held outline segment to the unique shared source
// line. Its finite endpoints clear the rim plane, so the whole line does.
func (rp *rimPlane) sourceLineClear(budget *proofbound.WorkBudget, op *flushOperand, face *topo.Face, held outlineEdge) (bool, error) {
	neighbour := op.head(held.g)
	if face == nil || neighbour == nil || neighbour.source == nil || face == neighbour.source ||
		face.Source != nil || neighbour.source.Source != nil || face.RetainedTag || neighbour.source.RetainedTag {
		return false, nil
	}
	var line *topo.Edge
	for _, loop := range face.Loops {
		if err := budget.Step(); err != nil {
			return false, err
		}
		for _, use := range loop.CoEdges {
			if err := budget.Step(); err != nil {
				return false, err
			}
			edge := use.Edge
			if edge == nil || len(edge.Faces) != 2 || !slices.Contains(edge.Faces, neighbour.source) ||
				!slices.Contains(edge.Faces, face) {
				continue
			}
			if line != nil {
				return false, nil
			}
			line = edge
		}
	}
	if line == nil || line.RetainedCurve || line.Start == nil || line.End == nil {
		return false, nil
	}
	if _, ok := line.Curve.(surfacegeom.Line3); !ok {
		return false, nil
	}
	a, b := op.bm.Verts[held.a], op.bm.Verts[held.b]
	start, end := line.Start, line.End
	if start.Bound.Kind() != units.Length || end.Bound.Kind() != units.Length ||
		start.Bound.Base() != 0 || end.Bound.Base() != 0 || a == b ||
		(a != start.Position || b != end.Position) && (a != end.Position || b != start.Position) {
		return false, nil
	}
	if err := budget.SpendWork(2); err != nil {
		return false, err
	}
	return rp.clearOf(a, op.bm.VertexBound[held.a], rp.sense) &&
		rp.clearOf(b, op.bm.VertexBound[held.b], rp.sense), nil
}

// rimCircle reads every edge C shares with neighbour face g as an arc a builder proved exact (CurveBounded with a
// zero CurveBound) on a circle whose axis runs along P and crosses C's plane (normal nC), lying wholly on C's side of
// P. It returns 2 when every such circle stays off P, 3 when one touches P (at one point), and 0 otherwise.
func rimCircle(oy *flushOperand, fc *flushFace, g int, rp *rimPlane, nC [3]*big.Rat) int {
	gf := oy.head(g)
	if gf == nil || gf.source == nil || fc.source == nil {
		return 0
	}
	out := 0
	for _, l := range fc.source.Loops {
		for _, ce := range l.CoEdges {
			e := ce.Edge
			if e == nil || !slices.Contains(e.Faces, gf.source) {
				continue
			}
			var center, axis r3.Vec
			var radius units.Value
			switch c := e.Curve.(type) {
			case surfacegeom.Arc3:
				center, axis, radius = c.Center, c.Axis, c.Radius
			case surfacegeom.Circle3:
				center, axis, radius = c.Center, c.Axis, c.Radius
			default:
				return 0
			}
			r, err := radius.In(units.Millimeter)
			if err != nil || !e.CurveBounded || e.CurveBound != 0 || !(r > 0) || math.IsInf(r, 0) {
				return 0
			}
			ax := ratVec(axis)
			if ratDot(rp.n, ax).Sign() != 0 || ratDot(nC, ax).Sign() == 0 {
				return 0
			}
			d := new(big.Rat).Mul(rp.at(center), big.NewRat(int64(rp.sense), 1))
			rr := new(big.Rat).SetFloat64(r)
			cmp := new(big.Rat).Mul(d, d).Cmp(new(big.Rat).Mul(new(big.Rat).Mul(rr, rr), rp.nn))
			switch {
			case d.Sign() < 0 || cmp < 0:
				return 0
			case cmp == 0:
				out = 3
			case out == 0:
				out = 2
			}
		}
	}
	return out
}

// contactOnRim checks the face F of the other operand against C, beside flush face fs whose plane is rp, with C's rim
// edges rims (§4.11).
func (ff *FlushFaces) contactOnRim(ox *flushOperand, F faceFacets, closeF []int, oy *flushOperand, fs *flushFace,
	C faceFacets, closeC []int, rp *rimPlane, rims []outlineEdge) (bool, error) {
	bmX := ox.bm
	f0 := ox.head(bmX.Src[F.facets[0]])
	if f0 == nil {
		return false, nil
	}
	inPlane := true
	for _, t := range F.facets {
		if err := ff.budget.Step(); err != nil {
			return false, err
		}
		for _, v := range bmX.Tris[t] {
			inPlane = inPlane && rp.at(bmX.Verts[v]).Sign() == 0
		}
	}
	if inPlane {
		v, err := ff.pair(bmX, f0.first, oy.bm, fs.first)
		return err == nil && v.Clear && !v.Separated, err
	}
	edgesF, err := ox.heldOutline(ff.budget, f0)
	if err != nil {
		return false, err
	}
	// W is the face across the close facets' edges in P; F's edges in P beside other faces must clear the ball below.
	w := -1
	for _, t := range closeF {
		for k := range 3 {
			twin, ok := bmX.TwinFacet(t, k)
			a, b := bmX.Tris[t][k], bmX.Tris[t][(k+1)%3]
			if !ok || bmX.Src[twin] == f0.src || rp.at(bmX.Verts[a]).Sign() != 0 || rp.at(bmX.Verts[b]).Sign() != 0 {
				continue
			}
			if w >= 0 && bmX.Src[twin] != w {
				return false, nil
			}
			w = bmX.Src[twin]
		}
	}
	var seams []outlineEdge
	for _, e := range edgesF {
		if e.g == w && rp.at(bmX.Verts[e.a]).Sign() == 0 && rp.at(bmX.Verts[e.b]).Sign() == 0 {
			seams = append(seams, e)
		}
	}
	fw := ox.head(w)
	if fw == nil {
		return false, nil
	}
	if ok, err := ox.provenFace(ff.budget, fw); err != nil || !ok {
		return false, err
	}
	v, err := ff.pair(bmX, fw.first, oy.bm, fs.first)
	if err != nil || !v.Clear || v.Separated {
		return false, err
	}
	return ff.boreOnRim(ox, F, closeF, edgesF, seams, oy, C, closeC, rp, rims, v.Cross)
}

// boreOnRim checks §4.11's cylinder case: F is an exact circular cylinder whose axis runs along P and which crosses
// P, its close facets lie on the far side of P from C or on F's seam with the flush face, the seams cross C's rim at
// one held point q, and within a ball about q that holds every possible true contact F's only boundary is its seam,
// and a held point of a close facet puts F on the far side.
func (ff *FlushFaces) boreOnRim(ox *flushOperand, F faceFacets, closeF []int, edgesF, seams []outlineEdge,
	oy *flushOperand, C faceFacets, closeC []int, rp *rimPlane, rims []outlineEdge, cross float64) (bool, error) {
	bmX, bmY := ox.bm, oy.bm
	o, axis, r2, ok := exactCylinder(F.source.Denoted)
	if !ok || ratDot(rp.n, axis).Sign() != 0 {
		return false, nil
	}
	c := ratDot(rp.n, ratSub(o, rp.p0))
	c2 := new(big.Rat).Mul(c, c)
	if c2.Cmp(new(big.Rat).Mul(r2, rp.nn)) >= 0 {
		return false, nil
	}
	seamEnd := map[int]struct{}{}
	for _, e := range seams {
		seamEnd[e.a], seamEnd[e.b] = struct{}{}, struct{}{}
	}
	for _, t := range closeF {
		if err := ff.budget.Step(); err != nil {
			return false, err
		}
		for _, v := range bmX.Tris[t] {
			sg := rp.at(bmX.Verts[v]).Sign()
			if _, onSeam := seamEnd[v]; sg == rp.sense || sg == 0 && !onSeam {
				return false, nil
			}
		}
	}
	q, ok := ff.singleCrossing(bmX, seams, bmY, rims, rp)
	if !ok {
		return false, nil
	}
	// The ball stays inside the cylinder's radius and clear of its second ruling in P, 2·√(R² − d²) from the first.
	rad, _ := r2.Float64()
	chord, _ := new(big.Rat).Sub(r2, new(big.Rat).Quo(c2, rp.nn)).Float64()
	rB := math.Min(math.Sqrt(rad), 2*math.Sqrt(chord)) * (1 - 1e-6)
	for _, e := range edgesF {
		if _, seam := seamEnd[e.a]; seam {
			if _, seam = seamEnd[e.b]; seam && e.g == seams[0].g {
				continue
			}
		}
		rB = math.Min(rB, boxGap(q, segBox(bmX.Verts[e.a], bmX.Verts[e.b]))-F.delta)
	}
	rho := (rB - cross) * (1 - 1e-6)
	box, ok := boxMeet(padBox(facetsBox(bmX, closeF), F.delta), padBox(facetsBox(bmY, closeC), C.delta))
	if !(rho > 0) || !ok || farCorner(q, box)+cross >= rho {
		return false, nil
	}
	return ff.sideWitness(bmX, closeF, seamEnd, q, rp, rho-cross), nil
}

// sideWitness reports whether a close facet holds a point h on the far side of P from C, farther than the facet's
// bound, with h within reach of q less that bound: h = m + s·(v − m) for m the point of a seam edge nearest q and v
// the facet's corner off P.
func (ff *FlushFaces) sideWitness(bm *BoolMesh, closeF []int, seamEnd map[int]struct{}, q r3.Vec, rp *rimPlane, reach float64) bool {
	nLen := math.Sqrt(ratFloat(rp.nn)) * (1 + 1e-12)
	for _, t := range closeF {
		tri := bm.Tris[t]
		for k := range 3 {
			a, b, v := tri[k], tri[(k+1)%3], tri[(k+2)%3]
			_, sa := seamEnd[a]
			_, sb := seamEnd[b]
			if !sa || !sb || rp.at(bm.Verts[v]).Sign() != -rp.sense {
				continue
			}
			pa, pb, pv := bm.Verts[a], bm.Verts[b], bm.Verts[v]
			ab := pb.Sub(pa)
			tau := math.Max(0, math.Min(1, q.Sub(pa).Dot(ab)/ab.Dot(ab)))
			m := pa.Add(ab.Scale(tau))
			dv := math.Abs(ratFloat(rp.at(pv))) / nLen * (1 - 1e-9)
			delta := bm.FacetBound[t]
			s := (2*delta + 1e-9) / dv
			if !(s <= 1) {
				continue
			}
			if m.Sub(q).Len()+s*pv.Sub(m).Len()+delta < reach*(1-1e-6) {
				return true
			}
		}
	}
	return false
}

// singleCrossing returns the one held point where a seam edge of bmX meets a rim edge of bmY in P, refusing when they
// meet more than once, overlap along a line, or never meet.
func (ff *FlushFaces) singleCrossing(bmX *BoolMesh, seams []outlineEdge, bmY *BoolMesh, rims []outlineEdge, rp *rimPlane) (r3.Vec, bool) {
	n := [3]float64{ratFloat(rp.n[0]), ratFloat(rp.n[1]), ratFloat(rp.n[2])}
	axis := dropAxis(r3.Vec{X: n[0], Y: n[1], Z: n[2]})
	var hit [3]*big.Rat
	found := false
	for _, s := range seams {
		a, b := ratVec(bmX.Verts[s.a]), ratVec(bmX.Verts[s.b])
		for _, r := range rims {
			if err := ff.budget.Step(); err != nil {
				return r3.Vec{}, false
			}
			c, d := ratVec(bmY.Verts[r.a]), ratVec(bmY.Verts[r.b])
			u, v, w := ratSub(b, a), ratSub(d, c), ratSub(c, a)
			den := cross2(u, v, axis)
			if den.Sign() == 0 {
				if cross2(u, w, axis).Sign() == 0 {
					return r3.Vec{}, false // collinear: an overlap is no crossing
				}
				continue
			}
			t := new(big.Rat).Quo(cross2(w, v, axis), den)
			k := new(big.Rat).Quo(cross2(w, u, axis), den)
			if t.Sign() < 0 || t.Cmp(big.NewRat(1, 1)) > 0 || k.Sign() < 0 || k.Cmp(big.NewRat(1, 1)) > 0 {
				continue
			}
			var p [3]*big.Rat
			for i := range 3 {
				p[i] = new(big.Rat).Add(a[i], new(big.Rat).Mul(t, u[i]))
			}
			if found && (p[0].Cmp(hit[0]) != 0 || p[1].Cmp(hit[1]) != 0 || p[2].Cmp(hit[2]) != 0) {
				return r3.Vec{}, false
			}
			hit, found = p, true
		}
	}
	if !found {
		return r3.Vec{}, false
	}
	return r3.Vec{X: ratFloat(hit[0]), Y: ratFloat(hit[1]), Z: ratFloat(hit[2])}, true
}

// exactCylinder reads a Denoted revolve wall as an exact circular cylinder: point leaves, one constant meridian
// radius ρ, and an axis frame whose E0, E1 and W are mutually orthogonal with |E0| = |E1|. It returns a point on the
// axis, the axis W and R² = ρ²·|E0|².
func exactCylinder(r *surfacenormal.Revolved) ([3]*big.Rat, [3]*big.Rat, *big.Rat, bool) {
	var o, w [3]*big.Rat
	if r == nil || !r.Valid || r.Circular || r.Cap || len(r.Ends) == 0 || len(r.Runs) == 0 {
		return o, w, nil, false
	}
	rho := r.Ends[0][0][1]
	if !pointLeaf(rho) || rho.Lo.Sign() <= 0 {
		return o, w, nil, false
	}
	for _, run := range r.Runs {
		if !pointLeaf(run[1]) || run[1].Lo.Sign() != 0 {
			return o, w, nil, false
		}
	}
	for _, seg := range r.Ends {
		for _, end := range seg {
			if !pointLeaf(end[1]) || end[1].Lo.Cmp(rho.Lo) != 0 {
				return o, w, nil, false
			}
		}
	}
	e0, ok0 := pointVec(r.Basis[0])
	e1, ok1 := pointVec(r.Basis[1])
	w, okW := pointVec(r.Basis[2])
	o, okO := pointVec(r.Origin)
	if !okO {
		o, okO = zeroPoint(r.Origin)
	}
	if !ok0 || !ok1 || !okW || !okO || ratDot(e0, e1).Sign() != 0 || ratDot(e0, w).Sign() != 0 ||
		ratDot(e1, w).Sign() != 0 || ratDot(e0, e0).Cmp(ratDot(e1, e1)) != 0 {
		return o, w, nil, false
	}
	r2 := new(big.Rat).Mul(new(big.Rat).Mul(rho.Lo, rho.Lo), ratDot(e0, e0))
	return o, w, r2, true
}

// zeroPoint reads iv as the origin when every coordinate is the point zero.
func zeroPoint(iv proofbound.IvVec3) ([3]*big.Rat, bool) {
	var out [3]*big.Rat
	for i := range 3 {
		if !pointLeaf(iv[i]) || iv[i].Lo.Sign() != 0 {
			return out, false
		}
		out[i] = new(big.Rat)
	}
	return out, true
}

func cross2(u, v [3]*big.Rat, axis int) *big.Rat {
	i, j := (axis+1)%3, (axis+2)%3
	return new(big.Rat).Sub(new(big.Rat).Mul(u[i], v[j]), new(big.Rat).Mul(u[j], v[i]))
}

func ratFloat(x *big.Rat) float64 {
	f, _ := x.Float64()
	return f
}

func facetsBox(bm *BoolMesh, facets []int) [2]r3.Vec {
	p := bm.Verts[bm.Tris[facets[0]][0]]
	box := [2]r3.Vec{p, p}
	for _, t := range facets {
		for _, v := range bm.Tris[t] {
			box = boxJoin(box, bm.Verts[v], bm.Verts[v])
		}
	}
	return box
}

// segBox is the box of segment ab.
func segBox(a, b r3.Vec) [2]r3.Vec { return boxJoin([2]r3.Vec{a, a}, b, b) }

func boxJoin(box [2]r3.Vec, lo, hi r3.Vec) [2]r3.Vec {
	return [2]r3.Vec{
		{X: math.Min(box[0].X, lo.X), Y: math.Min(box[0].Y, lo.Y), Z: math.Min(box[0].Z, lo.Z)},
		{X: math.Max(box[1].X, hi.X), Y: math.Max(box[1].Y, hi.Y), Z: math.Max(box[1].Z, hi.Z)},
	}
}

func padBox(b [2]r3.Vec, pad float64) [2]r3.Vec {
	p := pad * (1 + 1e-9)
	d := r3.Vec{X: p, Y: p, Z: p}
	return [2]r3.Vec{b[0].Sub(d), b[1].Add(d)}
}

func boxMeet(a, b [2]r3.Vec) ([2]r3.Vec, bool) {
	lo := r3.Vec{X: math.Max(a[0].X, b[0].X), Y: math.Max(a[0].Y, b[0].Y), Z: math.Max(a[0].Z, b[0].Z)}
	hi := r3.Vec{X: math.Min(a[1].X, b[1].X), Y: math.Min(a[1].Y, b[1].Y), Z: math.Min(a[1].Z, b[1].Z)}
	return [2]r3.Vec{lo, hi}, lo.X <= hi.X && lo.Y <= hi.Y && lo.Z <= hi.Z
}

// boxGap is a lower bound on the distance from q to box b.
func boxGap(q r3.Vec, b [2]r3.Vec) float64 {
	gap := func(x, lo, hi float64) float64 { return math.Max(0, math.Max(lo-x, x-hi)) }
	d := r3.Vec{X: gap(q.X, b[0].X, b[1].X), Y: gap(q.Y, b[0].Y, b[1].Y), Z: gap(q.Z, b[0].Z, b[1].Z)}
	return d.Len() * (1 - 1e-9)
}

// farCorner is an upper bound on the distance from q to the farthest point of box b.
func farCorner(q r3.Vec, b [2]r3.Vec) float64 {
	far := func(x, lo, hi float64) float64 { return math.Max(math.Abs(x-lo), math.Abs(x-hi)) }
	d := r3.Vec{X: far(q.X, b[0].X, b[1].X), Y: far(q.Y, b[0].Y, b[1].Y), Z: far(q.Z, b[0].Z, b[1].Z)}
	return d.Len() * (1 + 1e-9)
}
