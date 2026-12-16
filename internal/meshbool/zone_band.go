package meshbool

import (
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// This file certifies the band facets a crossing's zone charges and charges them (agent-docs/flush-contact-design.md
// §4.4.1, "The band certificate"). Each band facet lies on a band of one carrier face whose record states its cone
// (Claim C). In the cone's chart every corner gets the set of chart points its true point may have: the held crossing
// the true crossing p, an outline vertex an arc of K, a rim vertex between the two bands an arc of the true rim γ, an
// interior vertex its own projection onto the cone. A triangle passes when, from one corner whose sides are straight
// or arcs of K through it, every true point of the opposite side keeps the triangle's orientation. It then takes the
// distance from the facet to the cone, the chart's distortion, the largest move of a corner and the lens of its curved
// sides.

// bandRefusal is the refusal of a crossing whose band facets the certificate cannot charge.
func bandRefusal(what string) error {
	return ErrUnclassifiableContact(`a flush crossing's band ` + what)
}

// bandSide is what the band certificate reads of one carrier face's operand: the record of each operand facet, the
// carrier face's source id and the operand mesh.
type bandSide struct {
	source  []*topo.Face
	carrier int
	bm      *BoolMesh
}

// bandVertex is one corner of a band facet: its kind ('p' the held crossing, 'k' an outline vertex on K, 'g' a rim
// vertex, 'n' an interior vertex), its exact point, its parameter window (θ on K, depth on γ) and its order along γ.
type bandVertex struct {
	key    string
	at     [3]*big.Rat
	kind   byte
	lo, hi *big.Rat
	rim    int
}

// bandCert holds one crossing's band geometry.
type bandCert struct {
	z      *zoneCharge
	fr     *cornerFrame
	cones  [2]*cone
	rims   [2]rimCurve
	thetaP [2]rival
	sides  map[[2]string]int
	rimAt  map[string]int
	beta   map[string]float64
	hmin   float64
	deep   *big.Rat
	drift  float64
	pieces []bandPiece
	// kAtP and sideAtP hold, per face, the far ends of the charged sides at the held crossing: along K, and otherwise
	// with what they run along.
	kAtP    [2][]bandVertex
	sideAtP [2][]sideAtP
	bound   float64
	// recBound holds the Bounds the rim is read with: the largest of every admitted record, on both sides.
	recBound [2]float64
	sign     [2]int
}

// record is the cone record of facet i of face f's operand, or nil when it states none of the zone's circle f.
func (z *zoneCharge) record(f, i int) *topo.PlaneRim {
	src := z.bands[f].source
	if i < 0 || i >= len(src) || src[i] == nil || src[i].PlaneRim == nil {
		return nil
	}
	rec := src[i].PlaneRim
	c := z.Circles[f]
	if rec.C != c.C || rec.R != c.R || rec.N != c.N || int(rec.Side) != -int(c.Out) || rec.K == 0 ||
		math.IsInf(rec.K, 0) || math.IsNaN(rec.K) || !(rec.H > 0) || math.IsInf(rec.H, 0) || !(rec.Bound >= 0) ||
		math.IsInf(rec.Bound, 0) {
		return nil
	}
	if ratDot(ratSub(ratVec(rec.O), z.plane.o), z.plane.n).Sign() != 0 {
		return nil
	}
	return rec
}

// chargeBand certifies and charges the band facets of one zone.
func (z *zoneCharge) chargeBand(fr *cornerFrame, kept []KeptFacet, boxes [][2]r3.Vec, planar, band []int) error {
	bc := &bandCert{z: z, fr: fr, deep: new(big.Rat), sides: map[[2]string]int{}, rimAt: map[string]int{}, beta: map[string]float64{},
		hmin: math.Inf(1)}
	var recs [2]*topo.PlaneRim
	for _, i := range band {
		f := faceOf(kept[i])
		rec := z.record(f, kept[i].Facet)
		if rec == nil {
			return bandRefusal(`charges a facet off the carrier plane with no cone record of its circle`)
		}
		if recs[f] != nil && recs[f].K != rec.K {
			return bandRefusal(`charges facets of one band whose cone records have different slopes`)
		}
		recs[f] = rec
		bc.hmin = min(bc.hmin, rec.H)
		bc.bound = max(bc.bound, rec.Bound)
	}
	if err := bc.build(recs); err != nil {
		return err
	}
	region := boxes[band[0]]
	for _, i := range band[1:] {
		region = joinBoxes(region, boxes[i])
	}
	var near, inRegion []int
	verts := newZoneVerts()
	for i := range kept {
		if !boxesMeet(boxes[i], region) {
			continue
		}
		inRegion = append(inRegion, i)
		for k := range 3 {
			verts.add(keyOfKept(kept[i], k), kept[i].V[k])
		}
		if !z.plane.holdsX(kept[i].V[:]...) {
			near = append(near, i)
		}
	}
	touching := seamTouching(kept, inRegion, verts)
	for _, i := range near {
		for k := range 3 {
			key := keyOfKept(kept[i], k)
			bc.beta[key] = max(bc.beta[key], kept[i].Beta[k])
			for _, piece := range sidePieces(kept[i], k, verts) {
				bc.sides[piece.key()] |= 1 << faceOf(kept[i])
			}
		}
	}
	if err := bc.walkRim(verts); err != nil {
		return err
	}
	charges := make([]float64, len(band))
	for n, i := range band {
		delta, err := bc.certify(kept[i], verts)
		if err != nil {
			return err
		}
		charges[n] = delta
	}
	if err := bc.lensAtP(); err != nil {
		return err
	}
	charged := map[int]bool{}
	for _, i := range append(slices.Clone(planar), band...) {
		charged[i] = true
	}
	for n, i := range band {
		charges[n] = seamCharge(kept, i, charges[n], touching, charged)
	}
	for n, i := range band {
		delta := charges[n]
		piece := bandPiece{reach: delta, box: boxes[i]}
		for k := range 3 {
			piece.at[k] = xptRat(kept[i].V[k])
			piece.reach = max(piece.reach, kept[i].Beta[k], bc.beta[keyOfKept(kept[i], k)])
			if z.atCrossing(kept[i].V[k]) {
				piece.reach = max(piece.reach, fr.pDist)
			}
		}
		bc.pieces = append(bc.pieces, piece)
	}
	if err := bc.local(); err != nil {
		return err
	}
	for n, i := range band {
		for k := range kept[i].Beta {
			kept[i].Beta[k] = max(kept[i].Beta[k], charges[n])
		}
		kept[i].Delta = max(kept[i].Delta, charges[n])
	}
	return nil
}

func faceOf(f KeptFacet) int {
	if f.Second {
		return 1
	}
	return 0
}

// build sets up the two cones, their frames and the rim. Both bands must lie on one side of the plane, and the rim
// must stay transversal from p down to the depth Claim C reaches.
func (bc *bandCert) build(recs [2]*topo.PlaneRim) error {
	z := bc.z
	c0, c1 := ratVec(z.Circles[0].C), ratVec(z.Circles[1].C)
	w := ratSub(c1, c0)
	for f := range recs {
		if recs[f] == nil {
			// A face whose band no charged facet reaches still bounds the rim: read its record from the zone's run.
			recs[f] = bc.runRecord(f)
		}
		if recs[f] == nil {
			return bandRefusal(`has a face with no cone record`)
		}
	}
	e1 := [2][3]*big.Rat{w, ratScale(w, big.NewRat(-1, 1))}
	for f, rec := range recs {
		cn, ok := newCone(z.plane.o, ratVec(rec.C), rec, e1[f])
		if !ok {
			return bandRefusal(`has a cone the chart cannot read`)
		}
		bc.cones[f] = cn
	}
	n0, n1 := bc.cones[0].n, bc.cones[1].n
	if !isZero(ratCross(n0, n1)) || ratDot(n0, n1).Sign() <= 0 {
		return bandRefusal(`has bands on opposite sides of the plane`)
	}
	d2 := ratDot(w, w)
	d, ok := rsqrt(rpt(d2))
	if !ok {
		return bandRefusal(`has circles the chart cannot read`)
	}
	sgn := int64(ratDot(ratSub(bc.fr.xh, c0), ratCross(n0, w)).Sign())
	if sgn == 0 {
		return bandRefusal(`has its crossing in line with the centres`)
	}
	for f := range bc.rims {
		bc.rims[f] = rimCurve{f: f, cn: bc.cones, d: d, d2: rpt(d2), sgn: sgn, memo: map[[2]string]rimPolar{}}
		_, _, theta, ok := bc.cones[f].polar(bc.fr.p)
		if !ok {
			return bandRefusal(`has a crossing the chart cannot read`)
		}
		bc.thetaP[f] = theta
	}
	bc.hmin = min(bc.hmin, recs[0].H, recs[1].H)
	bc.bound = max(bc.bound, recs[0].Bound, recs[1].Bound)
	// Every pair of radii within the Bounds b_0, b_1 of the cones' must cross: r_i > b_i and
	// |r_0 − r_1| + b_0 + b_1 < D < r_0 + r_1 − b_0 − b_1 at both ends of [0, H], and so over it, the left side being
	// convex and the right linear in t. Both read the largest Bound of every record the certificate admits, charged or
	// near (local), never one record's: a tighter record read last would hide a looser one.
	b := [2]*big.Rat{floatRat(bc.bound), floatRat(bc.bound)}
	bsum := new(big.Rat).Add(b[0], b[1])
	for _, t := range [2]*big.Rat{new(big.Rat), floatRat(bc.hmin)} {
		var r [2]*big.Rat
		for f, cn := range bc.cones {
			r[f] = new(big.Rat).Add(cn.r, new(big.Rat).Mul(cn.k, t))
		}
		diff := new(big.Rat).Abs(new(big.Rat).Sub(r[0], r[1]))
		diff.Add(diff, bsum)
		sum := new(big.Rat).Sub(new(big.Rat).Add(r[0], r[1]), bsum)
		if r[0].Cmp(b[0]) <= 0 || r[1].Cmp(b[1]) <= 0 || new(big.Rat).Mul(diff, diff).Cmp(d2) >= 0 ||
			sum.Sign() <= 0 || new(big.Rat).Mul(sum, sum).Cmp(d2) <= 0 {
			return bandRefusal(`has a rim that is not transversal down to the cone depth`)
		}
	}
	bc.recBound = [2]float64{bc.bound, bc.bound}
	return bc.rimDrift()
}

// rimPieces is how many pieces rimDrift and rimWindow split a depth range into.
const rimPieces = 256

// rimDrift sets how far the true rim may lie from γ. Each true band lies within its record's Bound b_i radially of its
// cone, so at every depth the true rim is a meeting point of two circles whose radii lie within b_0 and b_1 of γ's,
// which build has shown still cross. crossMove bounds that meeting point's move from γ on each of rimPieces pieces of
// [0, H].
func (bc *bandCert) rimDrift() error {
	if bc.recBound[0] == 0 && bc.recBound[1] == 0 {
		return nil
	}
	h := floatRat(bc.hmin)
	step := new(big.Rat).Quo(h, big.NewRat(rimPieces, 1))
	at := new(big.Rat)
	drift := 0.0
	for i := range rimPieces {
		next := new(big.Rat).Add(at, step)
		if i == rimPieces-1 {
			next = h
		}
		r, a, _, hh, ok := bc.rims[0].meet(proofbound.Interval(at, next))
		if !ok {
			return bandRefusal(`has a rim whose circles may not cross`)
		}
		move, ok := crossMove(r, a, hh, bc.rims[0].d, bc.recBound)
		if !ok {
			return bandRefusal(`has a rim whose circles may not cross`)
		}
		drift = max(drift, move)
		at = next
	}
	if !(drift < driftLimit) {
		return bandRefusal(`has records too loose to place the rim`)
	}
	bc.drift = drift
	return nil
}

// driftLimit caps rimDrift's reading of how far the true rim may lie from γ, in millimetres.
const driftLimit = 1e-6

// sameSlope reports whether rec states the slope of band f's chart: a record of another slope describes another
// surface, however close at the plane.
func (bc *bandCert) sameSlope(f int, rec *topo.PlaneRim) bool {
	return floatRat(rec.K).Cmp(bc.cones[f].k) == 0
}

func isZero(v [3]*big.Rat) bool { return v[0].Sign() == 0 && v[1].Sign() == 0 && v[2].Sign() == 0 }

// runRecord is the record of the face across face f's run edge at the crossing, read from the operand facets that
// hold that edge: any band facet of the operand whose record states circle f.
func (bc *bandCert) runRecord(f int) *topo.PlaneRim {
	for i := range bc.z.bands[f].source {
		if rec := bc.z.record(f, i); rec != nil {
			return rec
		}
	}
	return nil
}

// walkRim orders the rim vertices: the sides two band facets of different faces share run from the held crossing
// through each rim vertex in turn, deeper each step.
func (bc *bandCert) walkRim(verts *zoneVerts) error {
	adj := map[string][]string{}
	for key, faces := range bc.sides {
		if faces == 3 {
			adj[key[0]] = append(adj[key[0]], key[1])
			adj[key[1]] = append(adj[key[1]], key[0])
		}
	}
	var xh string
	for _, v := range verts.list {
		if bc.z.atCrossing(v.at) {
			xh = v.key
		}
	}
	if xh == "" {
		return nil
	}
	prev, cur := "", xh
	depth := new(big.Rat)
	n := bc.cones[0].n
	for idx := 1; ; idx++ {
		var next []string
		for _, k := range adj[cur] {
			if k != prev {
				next = append(next, k)
			}
		}
		if len(next) == 0 {
			return nil
		}
		if len(next) > 1 {
			return bandRefusal(`has a rim that branches`)
		}
		d := ratDot(ratSub(xptRat(verts.at[next[0]]), bc.z.plane.o), n)
		if d.Cmp(depth) <= 0 {
			return bandRefusal(`has a rim that does not go deeper from the crossing`)
		}
		prev, cur, depth = cur, next[0], d
		bc.rimAt[cur] = idx
	}
}

// vertex classifies one corner of a band facet of face f.
func (bc *bandCert) vertex(f int, key string, at proof.Xpt) (bandVertex, error) {
	x := xptRat(at)
	v := bandVertex{key: key, at: x}
	cn := bc.cones[f]
	switch {
	case bc.z.atCrossing(at):
		v.kind = 'p'
		return v, nil
	case ratDot(ratSub(x, bc.z.plane.o), cn.n).Sign() == 0:
		cv, err := bc.fr.classify(key, at, true)
		if err != nil {
			return v, err
		}
		if cv.kind != vertexWindow || cv.circle != f {
			return v, bandRefusal(`has an outline vertex off its own circle's arc near the crossing`)
		}
		var theta rival
		for i, e := range cv.ends {
			_, _, th, ok := cn.polar(e)
			if !ok {
				return v, bandRefusal(`has an outline vertex the chart cannot read`)
			}
			if i == 0 {
				theta = th
			} else {
				theta = rhull(theta, th)
			}
		}
		v.kind, v.lo, v.hi = 'k', theta.Lo, theta.Hi
		return v, nil
	}
	if idx, ok := bc.rimAt[key]; ok {
		lo, hi, err := bc.rimWindow(f, x, proofbound.AbsSumUpper(bc.beta[key], bc.drift))
		if err != nil {
			return v, err
		}
		v.kind, v.rim, v.lo, v.hi = 'g', idx, lo, hi
		return v, nil
	}
	if err := bc.pinned(f, x); err != nil {
		return v, err
	}
	v.kind = 'n'
	return v, nil
}

// rimWindow is the depth window of a rim vertex x of band f whose true point lies within beta of it: the depths τ in
// [t − beta, t + beta] where γ(τ) may lie within beta of x, read on rimPieces pieces through
// |γ(τ) − x|² = (τ − t)² + (r(τ) − ρ)² + 4·r(τ)·ρ·sin²((θ(τ) − θ)/2) in band f's cylinder coordinates. The pieces are
// found by halving: a span that lies farther than beta as a whole drops every piece inside it unread.
func (bc *bandCert) rimWindow(f int, x [3]*big.Rat, beta float64) (*big.Rat, *big.Rat, error) {
	rho, t, theta, ok := bc.cones[f].polar(pointIv(x))
	if !ok {
		return nil, nil, bandRefusal(`has a rim vertex the chart cannot read`)
	}
	b := floatRat(beta)
	lo := new(big.Rat).Sub(t.Lo, b)
	if lo.Sign() < 0 {
		lo = new(big.Rat)
	}
	hi := new(big.Rat).Add(t.Hi, b)
	b2 := rmul(rpt(b), rpt(b))
	half := big.NewRat(1, 2)
	// near reports whether γ may come within beta of x at some depth in [a, c], and whether the chart read it.
	near := func(a, c *big.Rat) (bool, bool) {
		tau := proofbound.Interval(a, c)
		r, th, _, ok := bc.rims[f].polar(tau)
		if !ok {
			return false, false
		}
		sn, _, ok := rsincos(proofbound.IntervalScale(rsub(th, theta), half))
		if !ok {
			return false, false
		}
		dt, dr := rsub(tau, t), rsub(r, rho)
		d2 := radd(radd(rmul(dt, dt), rmul(dr, dr)), rmul(rint(4), rmul(rmul(r, rho), rmul(sn, sn))))
		return d2.Lo.Cmp(b2.Hi) <= 0, true
	}
	var wlo, whi *big.Rat
	// split visits the pieces of [a, c], a span of n pieces, in order.
	var split func(a, c *big.Rat, n int) error
	split = func(a, c *big.Rat, n int) error {
		hit, read := near(a, c)
		switch {
		case read && !hit:
			return nil
		case !read && n == 1:
			return bandRefusal(`has a rim vertex the chart cannot read`)
		}
		if n == 1 {
			if wlo == nil {
				wlo = a
			}
			whi = c
			return nil
		}
		mid := new(big.Rat).Add(a, c)
		mid.Mul(mid, half)
		if err := split(a, mid, n/2); err != nil {
			return err
		}
		return split(mid, c, n/2)
	}
	if err := split(lo, hi, rimPieces); err != nil {
		return nil, nil, err
	}
	if wlo == nil {
		return nil, nil, bandRefusal(`has a rim vertex farther than its bound from the true rim`)
	}
	if !ratLess(whi, bc.hmin) {
		return nil, nil, bandRefusal(`has a rim vertex deeper than its cones' depth`)
	}
	return wlo, whi, nil
}

// pinned checks that an interior band vertex's projection onto its cone lies in the kept part of the cone: deeper
// than the plane, within Claim C's depth, and outside the other operand by its held facets, never by its cone, which
// holds only on the other face's band.
func (bc *bandCert) pinned(f int, x [3]*big.Rat) error {
	cn := bc.cones[f]
	xb := pointIv(x)
	rho, t, ok := cn.radial(xb)
	if !ok || rho.Lo.Sign() <= 0 {
		return bandRefusal(`has an interior vertex the chart cannot read`)
	}
	u := rmul(radd(rmul(rpt(cn.k), rsub(rho, rpt(cn.r))), t), rmul(cn.cs, cn.cs))
	if u.Lo.Sign() <= 0 || !ratLess(u.Hi, bc.hmin) {
		return bandRefusal(`has an interior vertex whose cone point leaves the band's depth`)
	}
	// The vertex is kept, so it lies outside the other operand's held solid. Its cone point lies |x − π(x)| from it,
	// the cone distance m. When every held facet of the other operand lies farther than m plus its bound g from x, no
	// true point of the other operand lies within m of x, so π(x) keeps x's side of it.
	m := rabsUp(cn.coneDist(rho, t))
	bm := bc.z.bands[1-f].bm
	if bm == nil {
		return bandRefusal(`has an interior vertex with no other operand to read`)
	}
	if !heldApart(bm, x, m) {
		return bandRefusal(`has an interior vertex whose cone point may lie inside the other operand`)
	}
	return nil
}

// heldApart reports whether every held facet of bm lies farther than m plus its bound from the exact point x. The
// point's box holds it between its coordinates rounded down and up, and each facet's box grows outward by a float past
// its rounded reach, so a facet the boxes skip lies farther than its reach exactly.
func heldApart(bm *BoolMesh, x [3]*big.Rat, m float64) bool {
	at := [3][3]*big.Rat{x, x, x}
	xbox := [2]r3.Vec{
		{X: proofbound.RatFloatDown(x[0]), Y: proofbound.RatFloatDown(x[1]), Z: proofbound.RatFloatDown(x[2])},
		{X: proofbound.RatFloatUp(x[0]), Y: proofbound.RatFloatUp(x[1]), Z: proofbound.RatFloatUp(x[2])},
	}
	for i, tri := range bm.Tris {
		r := proofbound.AbsSumUpper(m, bm.FacetBound[i])
		if !boxesMeet(expandBoxForSlack(bm.Boxes[i], r), xbox) {
			continue
		}
		facet := [3][3]*big.Rat{ratVec(bm.Verts[tri[0]]), ratVec(bm.Verts[tri[1]]), ratVec(bm.Verts[tri[2]])}
		if !trisApart(at, facet, r) {
			return false
		}
	}
	return true
}

// set is the chart curve and parameter window of a vertex's true points in band f's chart, or its box and a point
// parameter when fixed.
func (bc *bandCert) set(f int, v bandVertex, onRim bool) (chartCurve, rival, chartPt, bool) {
	cn := bc.cones[f]
	switch v.kind {
	case 'p':
		if onRim {
			return bc.rims[f], rint(0), chartPt{}, true
		}
		return kCurve{cn}, bc.thetaP[f], chartPt{}, true
	case 'k':
		return kCurve{cn}, proofbound.Interval(v.lo, v.hi), chartPt{}, true
	case 'g':
		return bc.rims[f], proofbound.Interval(v.lo, v.hi), chartPt{}, true
	}
	box, ok := cn.chart(pointIv(v.at))
	return nil, rint(0), box, ok
}

// pos encloses a set's chart points over the parameter interval p.
func pos(c chartCurve, p rival, box chartPt) (chartPt, bool) {
	if c == nil {
		return box, true
	}
	at, _, ok := c.at(p)
	return at, ok
}

// proveBudget caps the subdivisions one K1 test may take.
const proveBudget = 4096

// prove reports whether val is positive over the product of the parameter intervals, bisecting the widest until it is
// or the budget runs out.
func prove(dims []rival, val func([]rival) (rival, bool), budget *int) bool {
	*budget--
	if *budget < 0 {
		return false
	}
	if v, ok := val(dims); ok && v.Lo.Sign() > 0 {
		return true
	}
	best, width := -1, new(big.Rat)
	for i, d := range dims {
		if w := new(big.Rat).Sub(d.Hi, d.Lo); w.Cmp(width) > 0 {
			best, width = i, w
		}
	}
	if best < 0 || width.Cmp(big.NewRat(1, 1e12)) < 0 {
		return false
	}
	mid := new(big.Rat).Quo(new(big.Rat).Add(dims[best].Lo, dims[best].Hi), big.NewRat(2, 1))
	mid = floatRat(proofbound.RatFloatDown(mid))
	if mid.Cmp(dims[best].Lo) <= 0 || mid.Cmp(dims[best].Hi) >= 0 {
		return false
	}
	for _, half := range [2]rival{proofbound.Interval(dims[best].Lo, mid), proofbound.Interval(mid, dims[best].Hi)} {
		next := append([]rival(nil), dims...)
		next[best] = half
		if !prove(next, val, budget) {
			return false
		}
	}
	return true
}

func scaleSign(v rival, s int) rival {
	if s < 0 {
		return proofbound.IntervalNeg(v)
	}
	return v
}

// certify runs K1 on one charged band facet and returns its charge.
func (bc *bandCert) certify(t KeptFacet, verts *zoneVerts) (float64, error) {
	f := faceOf(t)
	cn := bc.cones[f]
	var vs [3]bandVertex
	var held [3]chartPt
	for k := range 3 {
		if len(sidePieces(t, k, verts)) != 1 {
			return 0, bandRefusal(`has a facet with a vertex inside its side`)
		}
		v, err := bc.vertex(f, keyOfKept(t, k), t.V[k])
		if err != nil {
			return 0, err
		}
		vs[k] = v
		box, ok := cn.chart(pointIv(v.at))
		if !ok {
			return 0, bandRefusal(`has a facet the chart cannot read`)
		}
		held[k] = box
	}
	o := orient2(held[0], held[1], held[2])
	sign := 0
	switch {
	case o.Lo.Sign() > 0:
		sign = 1
	case o.Hi.Sign() < 0:
		sign = -1
	default:
		return 0, bandRefusal(`has a facet whose chart orientation is not decided`)
	}
	if bc.sign[f] == 0 {
		bc.sign[f] = sign
	} else if bc.sign[f] != sign {
		return 0, bandRefusal(`has facets of one band with opposite chart orientations`)
	}
	// curve reports which curve the side from vertex a to b runs along: 'k' on K, 'g' on γ, 0 straight.
	curve := func(a, b bandVertex) byte {
		inPlane := func(v bandVertex) bool { return v.kind == 'p' || v.kind == 'k' }
		switch {
		case inPlane(a) && inPlane(b):
			return 'k'
		case (a.kind == 'p' || a.kind == 'g') && (b.kind == 'p' || b.kind == 'g') &&
			bc.sides[sidePiece{a: a.key, b: b.key}.key()] == 3:
			return 'g'
		}
		return 0
	}
	for k := range 3 {
		v, w := vs[k], vs[(k+1)%3]
		if w.kind == 'p' {
			v, w = w, v
		}
		if v.kind != 'p' {
			continue
		}
		if along := curve(v, w); along == 'k' {
			bc.kAtP[f] = append(bc.kAtP[f], w)
		} else {
			bc.sideAtP[f] = append(bc.sideAtP[f], sideAtP{to: w, along: along})
		}
	}
	passed := false
	for apex := 0; apex < 3 && !passed; apex++ {
		a, b, q := vs[(apex+1)%3], vs[(apex+2)%3], vs[apex]
		if curve(q, a) == 'g' || curve(b, q) == 'g' {
			continue
		}
		passed = bc.sideHolds(f, sign, q, a, b, curve(a, b))
	}
	if !passed {
		return 0, bandRefusal(`has a facet that may fold in its cone's chart`)
	}
	return bc.charge(f, t, vs, held, curve)
}

// sideHolds is K1 for the side from a to b seen from the apex q: orient(q*, a*, b*) keeps the facet's sign for every
// true point of the three. A straight side reads the three boxes. A side along a curve Φ reads orient(q, A, B) =
// ∫ (A − q) × Φ'(τ) dτ over τ from A's parameter to B's, so (A − q) × Φ' must keep the sign of B's parameter less A's.
func (bc *bandCert) sideHolds(f, sign int, q, a, b bandVertex, along byte) bool {
	qc, qp, qb, ok1 := bc.set(f, q, false)
	budget := proveBudget
	if along == 0 {
		ac, ap, ab, ok2 := bc.set(f, a, false)
		bcv, bp, bb, ok3 := bc.set(f, b, false)
		if !ok1 || !ok2 || !ok3 {
			return false
		}
		return prove([]rival{qp, ap, bp}, func(d []rival) (rival, bool) {
			qq, ok1 := pos(qc, d[0], qb)
			aa, ok2 := pos(ac, d[1], ab)
			bb, ok3 := pos(bcv, d[2], bb)
			if !ok1 || !ok2 || !ok3 {
				return rival{}, false
			}
			return scaleSign(orient2(qq, aa, bb), sign), true
		}, &budget)
	}
	onRim := along == 'g'
	c, ap, _, ok2 := bc.set(f, a, onRim)
	_, bp, _, ok3 := bc.set(f, b, onRim)
	if !ok1 || !ok2 || !ok3 {
		return false
	}
	dir := bc.order(f, a, b, onRim)
	if dir == 0 {
		return false
	}
	if along == 'k' {
		// K's chart is the circle of radius ℓ0 = R/s about the apex image. With φ = s·θ, Δ = φ_b − φ_a and u the
		// unit vector at the mean angle, orient(q, a*, b*) = 2ℓ0·sin(Δ/2)·(ℓ0·cos(Δ/2) − q·u): its sign is Δ's, held
		// order, times the second factor's (the planar secant rule).
		cn := bc.cones[f]
		l0, ok := rquo(rpt(cn.r), cn.s)
		if !ok {
			return false
		}
		half := big.NewRat(1, 2)
		return prove([]rival{qp, ap, bp}, func(d []rival) (rival, bool) {
			qq, ok1 := pos(qc, d[0], qb)
			_, cHalf, ok2 := rsincos(rmul(cn.s, proofbound.IntervalScale(rsub(d[2], d[1]), half)))
			un, uc, ok3 := rsincos(rmul(cn.s, proofbound.IntervalScale(radd(d[1], d[2]), half)))
			if !ok1 || !ok2 || !ok3 {
				return rival{}, false
			}
			v := rsub(rmul(l0, cHalf), radd(rmul(qq[0], uc), rmul(qq[1], un)))
			return scaleSign(v, sign*dir), true
		}, &budget)
	}
	span := rhull(ap, bp)
	return prove([]rival{qp, ap, span}, func(d []rival) (rival, bool) {
		qq, ok1 := pos(qc, d[0], qb)
		aa, _, ok2 := c.at(d[1])
		_, der, ok3 := c.at(d[2])
		if !ok1 || !ok2 || !ok3 {
			return rival{}, false
		}
		return scaleSign(chartCross(aa.sub(qq), der), sign*dir), true
	}, &budget)
}

// order is +1 when b's true point comes after a's along the curve, -1 when before: along γ by the rim walk, along K
// by the held points' turn about the centre (the planar certificate's held order).
func (bc *bandCert) order(f int, a, b bandVertex, onRim bool) int {
	if onRim {
		ia, ib := 0, 0
		if a.kind == 'g' {
			ia = a.rim
		}
		if b.kind == 'g' {
			ib = b.rim
		}
		switch {
		case ib > ia:
			return 1
		case ib < ia:
			return -1
		}
		return 0
	}
	cn := bc.cones[f]
	held := func(v bandVertex) [3]*big.Rat {
		if v.kind == 'p' {
			return bc.fr.xh
		}
		return v.at
	}
	return ratDot(cn.n, ratCross(ratSub(held(a), cn.c), ratSub(held(b), cn.c))).Sign()
}

// charge is the facet's δ = d_f + e_f + D + L + λ (agent-docs/flush-contact-design.md §4.4.1, "The band charge").
// Every corner, moved by its bound, must lie within Claim C's depth.
func (bc *bandCert) charge(f int, t KeptFacet, vs [3]bandVertex, held [3]chartPt,
	curve func(a, b bandVertex) byte) (float64, error) {
	cn := bc.cones[f]
	move, lens := 0.0, 0.0
	for k, v := range vs {
		if v.kind == 'n' {
			continue
		}
		c, p, box, ok := bc.set(f, v, v.kind == 'g')
		if !ok {
			return 0, bandRefusal(`has a corner the chart cannot read`)
		}
		m, ok := farthest(held[k], c, p, box)
		if !ok {
			return 0, bandRefusal(`has a corner the chart cannot read`)
		}
		move = max(move, m)
		w := vs[(k+1)%3]
		if along := curve(v, w); along != 0 {
			c, ap, _, _ := bc.set(f, v, along == 'g')
			_, bp, _, _ := bc.set(f, w, along == 'g')
			l, ok := lensOf(c, rhull(ap, bp))
			if !ok {
				return 0, bandRefusal(`has a curved side the chart cannot read`)
			}
			lens = max(lens, l)
		}
	}
	d, e, ok := cn.distortion(t)
	if !ok {
		return 0, bandRefusal(`has a facet the chart cannot read`)
	}
	lambda := proofbound.AbsSumUpper(bc.z.Circles[0].Bound, bc.z.Circles[0].Bound, bc.z.Circles[1].Bound,
		bc.z.Circles[1].Bound, bc.bound, bc.bound)
	delta := proofbound.AbsSumUpper(d, e, move, lens, lambda, bc.drift)
	for k, v := range vs {
		b := proofbound.AbsSumUpper(max(t.Beta[k], bc.beta[v.key]), delta)
		_, depth, ok := cn.radial(pointIv(v.at))
		deep := new(big.Rat).Add(depth.Hi, floatRat(b))
		if !ok || !ratLess(deep, bc.hmin) {
			return 0, bandRefusal(`has a facet corner deeper than its cones' depth`)
		}
		if deep.Cmp(bc.deep) > 0 {
			bc.deep = deep
		}
		if v.kind == 'g' && v.hi.Cmp(bc.deep) > 0 {
			bc.deep = v.hi
		}
	}
	return delta, nil
}

// farthest bounds the largest chart distance from the box from to a set's points, bisecting a window to 64 pieces.
func farthest(from chartPt, c chartCurve, p rival, box chartPt) (float64, bool) {
	if c == nil {
		return lenUp2(from.sub(box)), true
	}
	const pieces = 64
	far := 0.0
	step := new(big.Rat).Quo(new(big.Rat).Sub(p.Hi, p.Lo), big.NewRat(pieces, 1))
	lo := p.Lo
	for i := range pieces {
		hi := new(big.Rat).Add(lo, step)
		if i == pieces-1 {
			hi = p.Hi
		}
		at, _, ok := c.at(proofbound.Interval(lo, hi))
		if !ok {
			return 0, false
		}
		far = max(far, lenUp2(from.sub(at)))
		lo = hi
	}
	return far, true
}

// lensOf bounds how far the curve over the parameter span lies from any of its chords. Along a sub-arc of length L
// whose tangents keep within an angle a of its chord, which is one of their directions, the height above the chord is
// at most min(s, L − s)·sin a ≤ (L/2)·a. The length sums each piece's largest speed times its width, and a is the
// spread of the tangent directions, both read on 64 pieces against the tangent at the span's middle.
func lensOf(c chartCurve, span rival) (float64, bool) {
	const pieces = 64
	mid := new(big.Rat).Quo(new(big.Rat).Add(span.Lo, span.Hi), big.NewRat(2, 1))
	_, ref, ok := c.at(rpt(mid))
	if !ok {
		return 0, false
	}
	var angles rival
	length := 0.0
	step := new(big.Rat).Quo(new(big.Rat).Sub(span.Hi, span.Lo), big.NewRat(pieces, 1))
	lo := span.Lo
	for i := range pieces {
		hi := new(big.Rat).Add(lo, step)
		if i == pieces-1 {
			hi = span.Hi
		}
		_, der, ok := c.at(proofbound.Interval(lo, hi))
		if !ok {
			return 0, false
		}
		a, ok := ratan2(chartCross(ref, der), radd(rmul(ref[0], der[0]), rmul(ref[1], der[1])))
		if !ok {
			return 0, false
		}
		if i == 0 {
			angles = a
		} else {
			angles = rhull(angles, a)
		}
		length = proofbound.AbsSumUpper(length,
			proofbound.ProductUpper(lenUp2(der), proofbound.RatFloatUp(new(big.Rat).Sub(hi, lo))))
		lo = hi
	}
	spread := rup(rsub(rpt(angles.Hi), rpt(angles.Lo)))
	return proofbound.ProductUpper(proofbound.ProductUpper(length, spread), 0.5), true
}

// distortion is the facet's distance d_f from the cone and the chart's distortion e_f over it
// (agent-docs/flush-contact-design.md §4.4.1, "The band charge").
func (cn *cone) distortion(t KeptFacet) (float64, float64, bool) {
	var rho, theta [3]rival
	dist, diam := 0.0, 0.0
	for k := range 3 {
		x := xptRat(t.V[k])
		r, tt, th, ok := cn.polar(pointIv(x))
		if !ok {
			return 0, 0, false
		}
		rho[k], theta[k] = r, th
		dist = max(dist, rabsUp(cn.coneDist(r, tt)))
		for j := range k {
			dv := ratSub(x, xptRat(t.V[j]))
			diam = max(diam, sqrtUp(ratDot(dv, dv)))
		}
	}
	th := rhull(rhull(theta[0], theta[1]), theta[2])
	rmin := rsub(rhull(rhull(rho[0], rho[1]), rho[2]), rpt(floatRat(diam)))
	rmax := radd(rhull(rhull(rho[0], rho[1]), rho[2]), rpt(floatRat(diam)))
	lo, hi := rpt(rmin.Lo), rpt(rmax.Hi)
	if lo.Lo.Sign() <= 0 {
		return 0, 0, false
	}
	dD := rpt(floatRat(diam))
	w := rmul(radd(hi, dD), rsub(rpt(th.Hi), rpt(th.Lo)))
	sag, ok := rquo(rmul(cn.cs, rmul(w, w)), rmul(rint(8), lo))
	if !ok {
		return 0, 0, false
	}
	d := radd(rpt(floatRat(dist)), sag)
	sinPsi, ok := cn.tilt(t, th)
	if !ok {
		return 0, 0, false
	}
	num := radd(radd(rmul(cn.s, rmul(rmul(w, w), d)), rmul(rint(2), rmul(cn.s, rmul(w, rmul(dD, d))))),
		rmul(rint(2), rmul(cn.cs, rmul(hi, rmul(w, rmul(dD, sinPsi))))))
	e, ok := rquo(num, rmul(rint(2), rmul(lo, lo)))
	if !ok {
		return 0, 0, false
	}
	return rup(d), rup(e), true
}

// tilt bounds the sine of the largest angle between the facet's plane and the cone's tangent planes over the frame
// angles th: |n_f × n_c(θ)| / |n_f|, n_c(θ) = cos α·(cos θ·ê1 + sin θ·ê2) − sgn(k)·sin α·n̂.
func (cn *cone) tilt(t KeptFacet, th rival) (rival, bool) {
	a, b, c := xptRat(t.V[0]), xptRat(t.V[1]), xptRat(t.V[2])
	nf := ratCross(ratSub(b, a), ratSub(c, a))
	nfl, ok := rsqrt(rpt(ratDot(nf, nf)))
	if !ok || nfl.Lo.Sign() <= 0 {
		return rival{}, false
	}
	e1l, ok := rsqrt(rpt(ratDot(cn.e1, cn.e1)))
	if !ok {
		return rival{}, false
	}
	sn, cs, ok := rsincos(th)
	if !ok {
		return rival{}, false
	}
	c1, ok1 := rquo(rmul(cn.cs, cs), e1l)
	c2, ok2 := rquo(rmul(rmul(cn.cs, sn), cn.nInv), e1l)
	c3 := rmul(cn.s, cn.nInv)
	if cn.k.Sign() > 0 {
		c3 = proofbound.IntervalNeg(c3)
	}
	if !ok1 || !ok2 {
		return rival{}, false
	}
	nc := proofbound.IvVec3Add(proofbound.IvVec3Add(proofbound.IvVec3Mul(pointIv(cn.e1), c1),
		proofbound.IvVec3Mul(pointIv(cn.e2), c2)), proofbound.IvVec3Mul(pointIv(cn.n), c3))
	x := proofbound.IvVec3Cross(pointIv(nf), nc)
	l, ok := rsqrt(rround(proofbound.IvVec3NormSq(x)))
	if !ok {
		return rival{}, false
	}
	s, ok := rquo(l, nfl)
	if !ok {
		return rival{}, false
	}
	if s.Hi.Cmp(big.NewRat(1, 1)) > 0 {
		s = rint(1)
	}
	return s, true
}

// seamTouching maps each vertex key to the facets among ids that touch it. A facet touches every vertex its sides pass
// through, not only its corners: a side split at a corner of another facet meets that facet there.
func seamTouching(kept []KeptFacet, ids []int, verts *zoneVerts) map[string][]int {
	touching := map[string][]int{}
	for _, i := range ids {
		for k := range 3 {
			for _, piece := range sidePieces(kept[i], k, verts) {
				touching[piece.a] = append(touching[piece.a], i)
			}
		}
	}
	return touching
}

// seamCharge is the charge of band facet i once its piece meets the pieces of the facets no certificate of the zone
// charged. Those keep their own pieces, and each corner and side of theirs maps within their bound δ_nb, the largest
// corner bound of a facet touching one of i's corners. Facet i's piece then takes their seam as its boundary there:
// it gains the region between its own seam and theirs, and gives up the part beyond. Both seams lie within δ and δ_nb
// of the shared corners and sides, so that region is at most δ + δ_nb wide, and every point of facet i stays within
// 2δ + δ_nb of what is left of its piece.
func seamCharge(kept []KeptFacet, i int, delta float64, touching map[string][]int, charged map[int]bool) float64 {
	nb, open := 0.0, false
	for k := range 3 {
		for _, j := range touching[keyOfKept(kept[i], k)] {
			if charged[j] {
				continue
			}
			open = true
			for _, b := range kept[j].Beta {
				nb = max(nb, b)
			}
		}
	}
	if !open {
		return delta
	}
	return proofbound.AbsSumUpper(delta, delta, nb)
}

// sideAtP is a charged side from the held crossing that does not run along K: its far end and what it runs along.
type sideAtP struct {
	to    bandVertex
	along byte
}

// lensAtP is K2 on the bands (agent-docs/flush-contact-design.md §4.4.1, "The band certificate"). A band whose depth
// runs toward the apex in its chart (K < 0) lies inside the circle K there, so the lens between a side's chord a*p
// along K and the arc of K lies on the band, away from the apex. Every other charged side at p must leave p on the
// apex's side of every such chord, or two pieces may overlap in that lens. A straight side to b reads
// orient(a*, p, b*) directly. A side along γ reads orient(a*, p, γ(τ)) = ∫ (p − a*) × γ'(σ) dσ over σ from 0 to τ, so
// (p − a*) × γ' must keep the apex's sign over b's whole window.
func (bc *bandCert) lensAtP() error {
	for f, cn := range bc.cones {
		if cn.k.Sign() > 0 || len(bc.kAtP[f]) == 0 {
			continue
		}
		pc, pp, _, _ := bc.set(f, bandVertex{kind: 'p'}, false)
		for _, a := range bc.kAtP[f] {
			ac, ap, _, _ := bc.set(f, a, false)
			// The apex's side of the chord from a to p, read at the held points.
			at, _, ok1 := ac.at(rpt(a.lo))
			pt, _, ok2 := pc.at(rpt(pp.Lo))
			if !ok1 || !ok2 {
				return bandRefusal(`has a lens at the crossing the chart cannot read`)
			}
			o := chartCross(pt.sub(at), chartPt{rint(0), rint(0)}.sub(at))
			side := 1
			switch {
			case o.Hi.Sign() < 0:
				side = -1
			case o.Lo.Sign() <= 0:
				return bandRefusal(`has a chord at the crossing through its apex`)
			}
			for _, s := range bc.sideAtP[f] {
				budget := proveBudget
				var held bool
				if s.along == 'g' {
					_, bp, _, _ := bc.set(f, s.to, true)
					span := proofbound.Interval(new(big.Rat), bp.Hi)
					held = prove([]rival{ap, pp, span}, func(d []rival) (rival, bool) {
						aa, _, ok1 := ac.at(d[0])
						p, _, ok2 := pc.at(d[1])
						_, der, ok3 := bc.rims[f].at(d[2])
						if !ok1 || !ok2 || !ok3 {
							return rival{}, false
						}
						return scaleSign(chartCross(p.sub(aa), der), side), true
					}, &budget)
				} else {
					bcv, bp, bb, ok := bc.set(f, s.to, false)
					if !ok {
						return bandRefusal(`has a lens at the crossing the chart cannot read`)
					}
					held = prove([]rival{ap, pp, bp}, func(d []rival) (rival, bool) {
						aa, _, ok1 := ac.at(d[0])
						p, _, ok2 := pc.at(d[1])
						b, ok3 := pos(bcv, d[2], bb)
						if !ok1 || !ok2 || !ok3 {
							return rival{}, false
						}
						return scaleSign(orient2(aa, p, b), side), true
					}, &budget)
				}
				if !held {
					return bandRefusal(`has a side at the crossing that may enter the lens of K`)
				}
			}
		}
	}
	return nil
}

// bandPiece is a charged facet's exact corners, its box, and how far from it the certificate reads the true geometry:
// its charge, the bounds of its corners, which hold their windows on K and γ, and |x_h − p| at the held crossing.
type bandPiece struct {
	at    [3][3]*big.Rat
	box   [2]r3.Vec
	reach float64
}

// nearPiece reports whether facet t of bm, grown by g, may come within a charged facet's reach of it: false only when
// a separating axis proves the two triangles farther apart.
func (bc *bandCert) nearPiece(bm *BoolMesh, t int, g float64) bool {
	var tri [3][3]*big.Rat
	for k, v := range bm.Tris[t] {
		tri[k] = ratVec(bm.Verts[v])
	}
	for _, piece := range bc.pieces {
		if !trisApart(tri, piece.at, proofbound.AbsSumUpper(piece.reach, g)) {
			return true
		}
	}
	return false
}

// trisApart reports whether an axis proves the triangles a and b more than m apart. The axes are the directions in which
// two closest features can lie apart: the normals of both, the cross products of their sides, the differences of their
// corners, and the line from each corner across each side of the other. Float intervals answer where they prove the
// answer; exactTrisApart answers the rest.
func trisApart(a, b [3][3]*big.Rat, m float64) bool {
	if apart, decided := ivTrisApart(a, b, m); decided {
		return apart
	}
	return exactTrisApart(a, b, m)
}

// exactTrisApart is trisApart read in exact rationals.
func exactTrisApart(a, b [3][3]*big.Rat, m float64) bool {
	side := func(t [3][3]*big.Rat, i int) [3]*big.Rat { return ratSub(t[(i+1)%3], t[i]) }
	axes := [][3]*big.Rat{ratCross(side(a, 0), side(a, 1)), ratCross(side(b, 0), side(b, 1))}
	// perp is the part of v − o across the side e, scaled by |e|².
	perp := func(v, o, e [3]*big.Rat) [3]*big.Rat {
		d := ratSub(v, o)
		return ratSub(ratScale(d, ratDot(e, e)), ratScale(e, ratDot(d, e)))
	}
	for i := range 3 {
		for j := range 3 {
			axes = append(axes, ratCross(side(a, i), side(b, j)), ratSub(b[j], a[i]),
				perp(b[j], a[i], side(a, i)), perp(a[i], b[j], side(b, j)))
		}
	}
	mm := floatRat(m)
	mm.Mul(mm, mm)
	span := func(t [3][3]*big.Rat, ax [3]*big.Rat) (lo, hi *big.Rat) {
		for _, v := range t {
			p := ratDot(v, ax)
			if lo == nil || p.Cmp(lo) < 0 {
				lo = p
			}
			if hi == nil || p.Cmp(hi) > 0 {
				hi = p
			}
		}
		return lo, hi
	}
	for _, ax := range axes {
		if isZero(ax) {
			continue
		}
		alo, ahi := span(a, ax)
		blo, bhi := span(b, ax)
		gap := new(big.Rat).Sub(blo, ahi)
		if other := new(big.Rat).Sub(alo, bhi); other.Cmp(gap) > 0 {
			gap = other
		}
		// gap/|ax| > m, both sides positive.
		if gap.Sign() > 0 && new(big.Rat).Mul(gap, gap).Cmp(new(big.Rat).Mul(mm, ratDot(ax, ax))) > 0 {
			return true
		}
	}
	return false
}

// ivTrisApart reads trisApart's axes on outward-rounded float intervals. Its first result is apart, its second
// whether that is proven.
//
// Each interval axis is built by the same operations as the exact one, from intervals holding the exact corners, so it
// holds the exact axis, and gap and need hold that axis's exact gap and m²·|axis|². An axis separates exactly when its
// gap is positive and its square exceeds m²·|axis|². Apart is proven when one gap's lower bound does both. Not apart
// is proven only when every one of the axes has its gap's upper bound at most zero, or that bound's square at most
// need's lower bound: then no axis separates, a zero axis included, and the exact loop would find none.
//
// m² is checked once, before any axis. need, m²·|axis|², and the gap squares are read, and checked, only on an axis
// whose upper gap is positive: any other axis separates nothing whatever m is. Saturation ends the read unproven at
// once: a corner, m², axis component, projection, gap, need or gap square with a nonfinite end leaves every axis, later
// ones included, to the exact loop. A nonfinite m is declined the same way, and exactTrisApart then panics on the nil
// rational it makes of m.
func ivTrisApart(a, b [3][3]*big.Rat, m float64) (bool, bool) {
	if proofbound.IsNonFinite(m) {
		return false, false
	}
	var fa, fb [3]FivVec
	for i := range 3 {
		fa[i] = FivVec{fivRat(a[i][0]), fivRat(a[i][1]), fivRat(a[i][2])}
		fb[i] = FivVec{fivRat(b[i][0]), fivRat(b[i][1]), fivRat(b[i][2])}
		if !ivFinite(fa[i].X, fa[i].Y, fa[i].Z, fb[i].X, fb[i].Y, fb[i].Z) {
			return false, false
		}
	}
	side := func(t *[3]FivVec, i int) FivVec { return FivSub(t[(i+1)%3], t[i]) }
	// perp is the part of v − o across the side e, scaled by |e|².
	perp := func(v, o, e FivVec) FivVec {
		d := FivSub(v, o)
		ee, de := FivDot(e, e), FivDot(d, e)
		return FivSub(FivVec{d.X.Mul(ee), d.Y.Mul(ee), d.Z.Mul(ee)}, FivVec{e.X.Mul(de), e.Y.Mul(de), e.Z.Mul(de)})
	}
	mm := FivPoint(m).Mul(FivPoint(m))
	if !ivFinite(mm) {
		return false, false
	}
	decided, saturated := true, false
	// stops reports whether the read ends at ax: ax is proven to separate, or it saturated. It clears decided when
	// neither answer is proven for ax.
	stops := func(ax FivVec) bool {
		alo, ahi, aok := ivSpan(&fa, ax)
		blo, bhi, bok := ivSpan(&fb, ax)
		g, h := blo.Sub(ahi), alo.Sub(bhi)
		if !aok || !bok || !ivFinite(ax.X, ax.Y, ax.Z, g, h) {
			saturated = true
			return true
		}
		gapLo, gapHi := max(g.Lo, h.Lo), max(g.Hi, h.Hi)
		if gapHi <= 0 {
			return false
		}
		need := mm.Mul(FivDot(ax, ax))
		least, most := FivPoint(gapLo).Mul(FivPoint(gapLo)), FivPoint(gapHi).Mul(FivPoint(gapHi))
		if !ivFinite(need, least, most) {
			saturated = true
			return true
		}
		if gapLo > 0 && least.Lo > need.Hi {
			return true
		}
		if !(most.Hi <= need.Lo) {
			decided = false
		}
		return false
	}
	if stops(FivCross(side(&fa, 0), side(&fa, 1))) || stops(FivCross(side(&fb, 0), side(&fb, 1))) {
		return !saturated, !saturated
	}
	for i := range 3 {
		for j := range 3 {
			if stops(FivCross(side(&fa, i), side(&fb, j))) || stops(FivSub(fb[j], fa[i])) ||
				stops(perp(fb[j], fa[i], side(&fa, i))) || stops(perp(fa[i], fb[j], side(&fb, j))) {
				return !saturated, !saturated
			}
		}
	}
	return false, decided
}

// ivSpan encloses the least and the greatest dot product of t's corners with ax, and reports whether every one of the
// dot products is finite.
func ivSpan(t *[3]FivVec, ax FivVec) (FloatInterval, FloatInterval, bool) {
	lo := FivDot(t[0], ax)
	hi := lo
	finite := ivFinite(lo)
	for _, v := range t[1:] {
		p := FivDot(v, ax)
		finite = finite && ivFinite(p)
		lo = FloatInterval{Lo: min(lo.Lo, p.Lo), Hi: min(lo.Hi, p.Hi)}
		hi = FloatInterval{Lo: max(hi.Lo, p.Lo), Hi: max(hi.Hi, p.Hi)}
	}
	return lo, hi, finite
}

// ivFinite reports whether both ends of every interval are finite.
func ivFinite(ivs ...FloatInterval) bool {
	for _, iv := range ivs {
		if proofbound.IsNonFinite(iv.Lo) || proofbound.IsNonFinite(iv.Hi) {
			return false
		}
	}
	return true
}

// fivRat encloses r.
func fivRat(r *big.Rat) FloatInterval {
	f, exact := r.Float64()
	if exact {
		return FivPoint(f)
	}
	return FivRounded(f)
}

// facetDepth is the depth below the plane on band f's side of facet t of bm's deepest corner, plus g.
func (bc *bandCert) facetDepth(f int, bm *BoolMesh, t int, g float64) *big.Rat {
	cn := bc.cones[f]
	deep := new(big.Rat)
	for _, v := range bm.Tris[t] {
		d := ratDot(ratSub(ratVec(bm.Verts[v]), cn.o), cn.n)
		d.Quo(d, ratFloorNorm(cn))
		if d.Cmp(deep) > 0 {
			deep = d
		}
	}
	return deep.Add(deep, floatRat(g))
}

// ratFloorNorm is a rational at most |n|, so a depth divided by it is never short.
func ratFloorNorm(cn *cone) *big.Rat {
	return floatRat(proofbound.RatSqrtDown(cn.nn))
}

// local checks the true geometry the certificate reads (agent-docs/flush-contact-design.md §4.4.1, "The band
// certificate"): each charged facet's piece and the windows of its corners, all within the facet's reach of it. Every
// true point there lies on the piece of a held facet within its bound g, so every held facet of each operand that may
// come within a charged facet's reach plus its own g must be a facet of that operand's carrier face or of its band, on
// the cone of its circle down to the depth the certificate reads or below its own deepest point. There each true
// operand is the wedge between the plane and its cone, and the true rim is γ.
func (bc *bandCert) local() error {
	region := bc.pieces[0].box
	far := 0.0
	for _, piece := range bc.pieces {
		region = joinBoxes(region, piece.box)
		far = max(far, piece.reach)
	}
	for f, side := range bc.z.bands {
		bm := side.bm
		if bm == nil {
			return bandRefusal(`has no operand to read`)
		}
		for t := range bm.Tris {
			box := bm.Boxes[t]
			grown := expandBoxForSlack(box, proofbound.AbsSumUpper(bm.FacetBound[t], far))
			if !boxesMeet(grown, region) || bm.Src[t] == side.carrier || !bc.nearPiece(bm, t, bm.FacetBound[t]) {
				continue
			}
			rec := bc.z.record(f, t)
			if rec == nil {
				return bandRefusal(`has a facet near a charged facet on neither the carrier face nor its band`)
			}
			if !bc.sameSlope(f, rec) {
				return bandRefusal(`has a facet near a charged facet whose cone record has another slope`)
			}
			if rec.Bound > bc.bound {
				return bandRefusal(`has a facet near a charged facet whose record is looser than theirs`)
			}
			if !ratLess(bc.deep, rec.H) && !ratLess(bc.facetDepth(f, bm, t, bm.FacetBound[t]), rec.H) {
				return bandRefusal(`has a facet near a charged facet deeper than its cone record`)
			}
		}
	}
	return nil
}
