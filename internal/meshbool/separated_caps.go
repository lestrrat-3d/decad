package meshbool

import (
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/flushface"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// This file decides separated cap pairs (agent-docs/coplanar-contact-design.md §19): two operands whose true solids
// lie in opposite closed half-spaces of one exact plane, each meeting that plane only in one planar face, with the two
// faces' true regions sharing a disc of positive radius.

// CapSide is a producer's claim about one planar face of an operand (agent-docs/coplanar-contact-design.md §19.2):
// the operand's true solid lies in the closed half-space {x : N·(x − O) ≤ 0}, the true face Face lies in its boundary
// plane N·(x − O) = 0, and the true solid meets that plane only in the closure of Face. O and N are exact.
//
// Region, when set, restricts the claim to a box (agent-docs/coplanar-contact-design.md §20.2): the true solid's part
// inside the box lies in the half-space, and the held checks read only the facets whose boxes meet it. A side whose
// claim is about the whole solid leaves it nil.
//
// KeptOutline marks a face whose outline vertices each stand for their true points within their own bounds, as an
// analytic operand's do (facetedrecord.CapSideRecord.KeptOutline): the outline reading gives each the radius β
// (agent-docs/flush-contact-design.md §4.3).
type CapSide struct {
	Face *topo.Face
	// Peers are the other walls in which this solid meets the same plane.
	// They must clear the opposite operand before this face can join it.
	Peers []*topo.Face
	// Excluded marks boxes where a later Union may have changed the original side.
	Excluded    []flushface.ContactRegion
	Outline     *flushface.Outline
	SweptWall   bool
	O, N        [3]*big.Rat
	Region      *[2]r3.Vec
	KeptOutline bool
	// Sunk is set on a local side of a Union whose true plane lies up to this far past the side's plane, in the other operand,
	// where the part of the other operand between the two planes lies in this one (§20.4).
	Sunk float64
}

// ToolWithinFace reports whether the second operand of bmA's attempt projects strictly inside face, a face of bmA,
// read in the plane that drops the largest axis of face's normal (agent-docs/coplanar-contact-design.md §20.1). The
// box of the operand's held vertices, widened to hold its true solid, lies in a disc, and that disc lies deeper
// inside the face than the face's outline reach (§19.4, Claim P2). It charges budget once per face read, outline
// step, operand vertex and operand facet.
func ToolWithinFace(budget *proofbound.WorkBudget, bmA, bmB *BoolMesh, face *topo.Face) (bool, error) {
	ff := bmA.Flush
	if ff == nil || bmB.Flush != ff || ff.ops[0].bm != bmA || ff.ops[1].bm != bmB {
		return false, nil
	}
	op := ff.ops[0]
	if op.srcByFace == nil {
		// srcOf builds its map over every facet on first use.
		for range op.bm.Src {
			if err := budget.Step(); err != nil {
				return false, err
			}
		}
	}
	src, ok := op.srcOf(face)
	if !ok {
		return false, nil
	}
	f := op.head(src)
	if f == nil || !f.planar {
		return false, nil
	}
	if carrier, err := op.carrierOf(budget, f); err != nil || !carrier {
		return false, err
	}
	if err := op.readOutline(budget, f); err != nil {
		return false, err
	}
	box, _, ok := heldRegionWithPad(ff.ops[1], budget.Step)
	if !ok {
		return false, budget.Err()
	}
	centre := box[0].Add(box[1].Sub(box[0]).Scale(0.5))
	// The disc is centred on the rounded centre, so each half span is measured from it to both ends, rounded up.
	half := func(c, lo, hi float64) float64 { return max(proofbound.UpRound(c-lo), proofbound.UpRound(hi-c)) }
	span := [3]float64{half(centre.X, box[0].X, box[1].X), half(centre.Y, box[0].Y, box[1].Y),
		half(centre.Z, box[0].Z, box[1].Z)}
	span[f.outline.Axis] = 0
	radius := proofbound.UpRound(math.Sqrt(proofbound.AbsSumUpper(proofbound.ProductUpper(span[0], span[0]),
		proofbound.ProductUpper(span[1], span[1]), proofbound.ProductUpper(span[2], span[2]))))
	return flushface.Deep(budget, f.outline, centre, proofbound.AbsSumUpper(radius, f.outline.Reach()))
}

// SlabCapSides reads caps, the faces carrying a CapRecord of an operand whose true solid lies between the planes of
// its two caps and meets each plane only in its own cap: a straight prism or a plain two-section loft, which the
// caller decides from the payload. It returns one CapSide per cap, its normal pointing away from the other cap, or nil
// unless there are exactly two caps whose record planes (capRecordPlane) are exact, parallel and distinct.
func SlabCapSides(caps []*topo.Face) []CapSide {
	if len(caps) != 2 {
		return nil
	}
	p0, p1 := capRecordPlane(caps[0]), capRecordPlane(caps[1])
	if p0 == nil || p1 == nil || !ratIsZero(ratCross(p0.n, p1.n)) {
		return nil
	}
	away := func(p, other *exactPlane) ([3]*big.Rat, bool) {
		s := ratDot(p.n, ratSub(other.o, p.o)).Sign()
		if s == 0 {
			return p.n, false
		}
		if s > 0 {
			return ratNeg(p.n), true
		}
		return p.n, true
	}
	n0, ok0 := away(p0, p1)
	n1, ok1 := away(p1, p0)
	if !ok0 || !ok1 {
		return nil
	}
	return []CapSide{{Face: caps[0], O: p0.o, N: n0}, {Face: caps[1], O: p1.o, N: n1}}
}

// RevolveCapSides reads faces, every face of a revolve, from their revolve records (topo.Face.Denoted). charge is a
// proven bound on how far, along the axis, any recorded meridian end of a trimmed revolve may sit from the end its
// construction denotes; it is zero when the recorded meridian is the one the revolve denotes. Every face but a partial
// sweep's end cap must record straight meridian segments with finite enclosed ends and one exact axis frame. A point at
// meridian coordinates (z, ρ) sits at O + B₀·ρ·cos φ + B₁·ρ·sin φ + B₂·z, so n = B₀ × B₁ gives
// n·(x − O − z₀·B₂) = (n·B₂)(z − z₀).
//
// A face C gives a CapSide at level L when it is the only face whose ends are all exact points at L, and every end of
// every other face either is one of C's ends or lies, with its enclosure widened by charge, strictly on one side of L.
// C's ends lie in the plane of L on the true solid too: its recorded segment runs along L, and a trim moves an end
// along its own segment. The true meridian then has every end on that one side of L or on C, and straight segments
// reach their extremes at their ends, so the true solid lies in that closed half-space and meets the plane only in C.
// With arcs, a circular face counts by its whole circle's lowest and highest level, which no cap level may reach, so
// it is never the face C. Without it such a face fails the reading. It returns nil when a face fails the reading.
func RevolveCapSides(faces []*topo.Face, charge float64, arcs bool) []CapSide {
	type end struct {
		z, rho proofbound.RatInterval
		exact  bool
	}
	type wall struct {
		face *topo.Face
		ends []end
	}
	if !(charge >= 0) || math.IsInf(charge, 0) {
		return nil
	}
	widen := new(big.Rat)
	widen.SetFloat64(charge)
	var walls []wall
	var frame [4][3]*big.Rat
	framed := false
	for _, f := range faces {
		r := f.Denoted
		if r == nil || !r.Valid {
			return nil
		}
		if r.Cap {
			// A partial sweep's end cap lies in a plane through the axis and adds no meridian point.
			continue
		}
		if r.Circular && !arcs {
			return nil
		}
		var fr [4][3]*big.Rat
		for k, iv := range [4]proofbound.IvVec3{r.Origin, r.Basis[0], r.Basis[1], r.Basis[2]} {
			v, ok := ivPoint3(iv)
			if !ok {
				return nil
			}
			fr[k] = v
		}
		if !framed {
			frame, framed = fr, true
		} else if !ratFrameEqual(frame, fr) {
			return nil
		}
		w := wall{face: f}
		if r.Circular {
			z, radius := r.Centre[0], r.Radius
			if z.Lo == nil || z.Hi == nil || radius.Hi == nil {
				return nil
			}
			lo, hi := new(big.Rat).Sub(z.Lo, radius.Hi), new(big.Rat).Add(z.Hi, radius.Hi)
			w.ends = []end{{z: proofbound.Interval(lo, lo)}, {z: proofbound.Interval(hi, hi)}}
		}
		for _, seg := range r.Ends {
			for _, e := range seg {
				if e[0].Lo == nil || e[0].Hi == nil || e[1].Lo == nil || e[1].Hi == nil {
					return nil
				}
				w.ends = append(w.ends, end{z: e[0], rho: e[1], exact: ivPoint(e[0]) != nil && ivPoint(e[1]) != nil})
			}
		}
		if len(w.ends) == 0 {
			return nil
		}
		walls = append(walls, w)
	}
	if !framed {
		return nil
	}
	n := ratCross(frame[1], frame[2])
	sense := ratDot(n, frame[3]).Sign()
	if sense == 0 {
		return nil
	}
	// side reports +1 or -1 when e's widened enclosure lies strictly above or below level, else 0.
	side := func(e end, level *big.Rat) int {
		if new(big.Rat).Sub(e.z.Lo, widen).Cmp(level) > 0 {
			return 1
		}
		if new(big.Rat).Add(e.z.Hi, widen).Cmp(level) < 0 {
			return -1
		}
		return 0
	}
	wholeAt := func(w wall, level *big.Rat) bool {
		for _, e := range w.ends {
			if !e.exact || e.z.Lo.Cmp(level) != 0 {
				return false
			}
		}
		return true
	}
	var out []CapSide
	for k, c := range walls {
		level := c.ends[0].z.Lo
		if !wholeAt(c, level) {
			continue
		}
		unique := true
		for j, w := range walls {
			unique = unique && (j == k || !wholeAt(w, level))
		}
		if !unique {
			continue
		}
		onCap := func(e end) bool {
			if !e.exact || e.z.Lo.Cmp(level) != 0 {
				return false
			}
			for _, ce := range c.ends {
				if ce.rho.Lo.Cmp(e.rho.Lo) == 0 {
					return true
				}
			}
			return false
		}
		dir := 0
		alone := true
		for j, w := range walls {
			if j == k {
				continue
			}
			for _, e := range w.ends {
				if onCap(e) {
					continue
				}
				s := side(e, level)
				if s == 0 || dir != 0 && s != dir {
					alone = false
					break
				}
				dir = s
			}
			if !alone {
				break
			}
		}
		if !alone || dir == 0 {
			continue
		}
		var o [3]*big.Rat
		for i := range o {
			o[i] = new(big.Rat).Add(frame[0][i], new(big.Rat).Mul(level, frame[3][i]))
		}
		// The solid lies on the dir side of the level, so the outward normal points the other way along the axis.
		normal := n
		if dir*sense > 0 {
			normal = ratNeg(n)
		}
		out = append(out, CapSide{Face: c.face, O: o, N: normal})
	}
	return out
}

// AttachCapSides gives the flush memo both operands bmA and bmB share (AttachFlushFaces) each operand's cap sides, in
// operand order. It does nothing when the operands share no memo.
func AttachCapSides(bmA, bmB *BoolMesh, a, b []CapSide) {
	ff := bmA.Flush
	if ff == nil || bmB.Flush != ff || ff.ops[0].bm != bmA {
		return
	}
	ff.sides = [2][]CapSide{a, b}
	clear(ff.memo)
	ff.sepMemo, ff.inside = nil, nil
	for k, sides := range ff.sides {
		for _, side := range sides {
			if !side.KeptOutline || side.Face == nil {
				continue
			}
			op := ff.ops[k]
			if op.keptOutline == nil {
				op.keptOutline = map[*topo.Face]struct{}{}
			}
			op.keptOutline[side.Face] = struct{}{}
		}
	}
}

// SeparatedOperands reports whether the two operands bmA and bmB carry cap sides that form a separated cap pair
// (agent-docs/coplanar-contact-design.md §19.3): their true solids then meet only where their caps' true regions
// overlap, and those overlap over a disc of positive radius, so the proximity gate has nothing a chord could hide.
//
// When no pair of the operands' own sides is separated, it tries one operand's side against a local side of the other
// (§20.2, localSide), which holds inside the box of the first operand's true solid, and keeps that local side only
// when the pair it forms is separated.
func SeparatedOperands(bmA, bmB *BoolMesh) (bool, error) {
	ff := bmA.Flush
	if ff == nil || bmB.Flush != ff || len(ff.sides[0]) == 0 && len(ff.sides[1]) == 0 {
		return false, nil
	}
	ok, err := ff.separatedOwnSides()
	if err != nil || ok {
		return ok, err
	}
	return ff.separatedLocalSides()
}

// SeparationReach returns the reach of the separated cap pair SeparatedOperands found last (§19.5), and whether one of
// its sides is a local side it read from the faces near the other operand (§20.2). It must follow a call that found one.
func SeparationReach(bm *BoolMesh) (float64, bool) {
	return bm.Flush.planeReach, bm.Flush.planeLocal
}

// separatedOwnSides looks for a separated cap pair among the sides the operands' payloads state.
func (ff *FlushFaces) separatedOwnSides() (bool, error) {
	for _, ca := range ff.sides[0] {
		sx, ok := ff.ops[0].srcOf(ca.Face)
		if !ok {
			continue
		}
		for _, cb := range ff.sides[1] {
			sy, ok := ff.ops[1].srcOf(cb.Face)
			if !ok {
				continue
			}
			sep, err := ff.separatedPair(sx, sy)
			if err != nil {
				return false, err
			}
			if sep.ok {
				ff.plane, ff.planeReach, ff.planeLocal = &ca, sep.reach, false
				ff.wallPair = ca.SweptWall && cb.SweptWall
				return true, nil
			}
		}
	}
	return false, nil
}

// dropSide removes operand k's last side, at index ia, with its held reading.
func (ff *FlushFaces) dropSide(k, ia int) {
	ff.sides[k] = ff.sides[k][:ia]
	delete(ff.inside, [2]int{k, ia})
}

// separatedLocalSides pairs each payload side of one operand with a local side of the other (§20.2). A local side
// that forms a separated pair joins that operand's sides, so the coplanar pass reads the pair through separatedPair.
func (ff *FlushFaces) separatedLocalSides() (bool, error) {
	for k := range 2 {
		own := ff.sides[1-k]
		for ib := range own {
			cb := own[ib]
			if cb.Region != nil || len(cb.Excluded) != 0 {
				continue
			}
			if _, ok := ff.ops[1-k].srcOf(cb.Face); !ok {
				continue
			}
			ca, ok, err := ff.localSide(k, cb)
			if err != nil {
				return false, err
			}
			if !ok {
				continue
			}
			ia := len(ff.sides[k])
			ff.sides[k] = append(ff.sides[k], ca)
			sides := [2]int{ia, ib}
			if k == 1 {
				sides = [2]int{ib, ia}
			}
			faces := [2]*topo.Face{ff.sides[0][sides[0]].Face, ff.sides[1][sides[1]].Face}
			sx, okx := ff.ops[0].srcOf(faces[0])
			sy, oky := ff.ops[1].srcOf(faces[1])
			if !okx || !oky {
				ff.dropSide(k, ia)
				continue
			}
			sep, err := ff.separatedSides(sides[0], sides[1], ff.ops[0].head(sx), ff.ops[1].head(sy))
			if err != nil {
				return false, err
			}
			if !sep.ok {
				ff.dropSide(k, ia)
				continue
			}
			// Verdicts read before this side joined may have missed it.
			ff.sepMemo = nil
			plane := ff.sides[0][sides[0]]
			ff.plane, ff.planeReach, ff.planeLocal = &plane, sep.reach, true
			ff.wallPair = false
			return true, nil
		}
	}
	return false, nil
}

// separatedEdge reports whether edge k of facet f of m lies in the plane SeparatedOperands found the operands on
// opposite sides of, exactly. It is false before SeparatedOperands has found one.
func separatedEdge(m *BoolMesh, f, k int) bool {
	ff := m.Flush
	if ff == nil || ff.plane == nil {
		return false
	}
	t := m.Tris[f]
	return sideOf(*ff.plane, m.Verts[t[k]]) == 0 && sideOf(*ff.plane, m.Verts[t[(k+1)%3]]) == 0
}

// separatedPoint reports whether exact point p lies in the plane SeparatedOperands found the operands on opposite sides
// of, and returns the bound §19.5 gives a result vertex there: the found pair's reach. It is false before
// SeparatedOperands has found a plane.
func separatedPoint(m *BoolMesh, p proof.Xpt) (float64, bool) {
	ff := m.Flush
	if ff == nil || ff.plane == nil || p.W == nil || p.W.Sign() == 0 {
		return 0, false
	}
	side := ff.plane
	w := new(big.Rat).SetInt(p.W)
	s := new(big.Rat)
	for k, c := range [3]*big.Int{p.X, p.Y, p.Z} {
		x := new(big.Rat).SetInt(c)
		x.Quo(x, w)
		s.Add(s, new(big.Rat).Mul(side.N[k], x.Sub(x, side.O[k])))
	}
	return ff.planeReach, s.Sign() == 0
}

// separation is a separated cap pair verdict: ok, reach, the sum of the two faces' outline reaches, which bounds how
// far a point the coplanar pass keeps on either face lies from the true boundary of the result (§19.5), and band, the
// strip about both outlines where such a point may lie off that boundary.
type separation struct {
	ok    bool
	reach float64
	band  *separatedBand
}

// separatedBand is the strip about the held outlines of a separated cap pair (§19.5). A point a face of the pair keeps
// lies off the result's true boundary only within a face's outline reach of that face's or the other face's held
// outline, so a kept piece farther than the larger reach from every outline edge needs no bound for it. boxes holds
// every outline edge's box, half the larger reach, and reach the bound a kept piece near the strip takes at each corner.
type separatedBand struct {
	boxes [][2]r3.Vec
	half  float64
	reach float64
}

func newSeparatedBand(ox, oy flushface.Outline, rx, ry, reach float64) *separatedBand {
	b := &separatedBand{reach: reach}
	b.half = proofbound.AbsSumUpper(max(rx, ry), proofbound.ProductUpper(max(rx, ry), 1e-9))
	for _, o := range [2]flushface.Outline{ox, oy} {
		for _, e := range o.Edges {
			b.boxes = append(b.boxes, [2]r3.Vec{
				{X: min(e.A.X, e.B.X), Y: min(e.A.Y, e.B.Y), Z: min(e.A.Z, e.B.Z)},
				{X: max(e.A.X, e.B.X), Y: max(e.A.Y, e.B.Y), Z: max(e.A.Z, e.B.Z)},
			})
		}
	}
	return b
}

// raise lifts beta, the bounds of the corners of a piece tri the side pass keeps, to the band's reach where the piece
// comes near the band: at each corner near it, or at every corner when the piece is near and no corner is. The piece's
// facet bound is its largest corner bound, so either way every point of the piece is charged the reach, while a corner
// far from both outlines keeps its own bound for the other facets that share it.
func (b *separatedBand) raise(tri [3]proof.Xpt, beta *[3]float64) {
	if !b.near(tri) {
		return
	}
	lifted := false
	for k, p := range tri {
		if b.near([3]proof.Xpt{p, p, p}) {
			beta[k] = max(beta[k], b.reach)
			lifted = true
		}
	}
	if lifted {
		return
	}
	for k := range beta {
		beta[k] = max(beta[k], b.reach)
	}
}

// near reports whether the triangle tri may come within the band's half-width of an outline edge. Its box spans the
// rounded corners widened by two floats each way, which holds the exact corners, and a box pair counts as apart only
// when the float gap stepped toward minus infinity exceeds the half-width, so rounding can only report more pieces
// near: the safe direction, since a near piece only takes a larger bound.
func (b *separatedBand) near(tri [3]proof.Xpt) bool {
	lo, hi := tri[0].Vec(), tri[0].Vec()
	for _, p := range tri[1:] {
		v := p.Vec()
		lo = r3.Vec{X: min(lo.X, v.X), Y: min(lo.Y, v.Y), Z: min(lo.Z, v.Z)}
		hi = r3.Vec{X: max(hi.X, v.X), Y: max(hi.Y, v.Y), Z: max(hi.Z, v.Z)}
	}
	if !proofbound.FiniteVec(lo) || !proofbound.FiniteVec(hi) {
		return true
	}
	down := func(x float64) float64 { return math.Nextafter(math.Nextafter(x, math.Inf(-1)), math.Inf(-1)) }
	up := func(x float64) float64 { return math.Nextafter(math.Nextafter(x, math.Inf(1)), math.Inf(1)) }
	lo = r3.Vec{X: down(lo.X), Y: down(lo.Y), Z: down(lo.Z)}
	hi = r3.Vec{X: up(hi.X), Y: up(hi.Y), Z: up(hi.Z)}
	apart := func(l, h float64) bool { return math.Nextafter(l-h, math.Inf(-1)) > b.half }
	for _, e := range b.boxes {
		if !(apart(e[0].X, hi.X) || apart(lo.X, e[1].X) || apart(e[0].Y, hi.Y) || apart(lo.Y, e[1].Y) ||
			apart(e[0].Z, hi.Z) || apart(lo.Z, e[1].Z)) {
			return true
		}
	}
	return false
}

// separatedPair decides whether face sx of the first operand and face sy of the second are a separated cap pair,
// memoised per face pair.
func (ff *FlushFaces) separatedPair(sx, sy int) (separation, error) {
	key := [2]int{sx, sy}
	if v, ok := ff.sepMemo[key]; ok {
		return v, nil
	}
	v, err := ff.decideSeparated(sx, sy)
	if err != nil {
		return separation{}, err
	}
	if ff.sepMemo == nil {
		ff.sepMemo = map[[2]int]separation{}
	}
	ff.sepMemo[key] = v
	return v, nil
}

func (ff *FlushFaces) decideSeparated(sx, sy int) (separation, error) {
	o0, o1 := ff.ops[0], ff.ops[1]
	fx, fy := o0.head(sx), o1.head(sy)
	if fx == nil || fy == nil || fx.source == nil || fy.source == nil {
		return separation{}, nil
	}
	for ia, ca := range ff.sides[0] {
		if ca.Face != fx.source {
			continue
		}
		for ib, cb := range ff.sides[1] {
			if cb.Face != fy.source {
				continue
			}
			v, err := ff.separatedSides(ia, ib, fx, fy)
			if err != nil || v.ok {
				return v, err
			}
		}
	}
	return separation{}, nil
}

// separatedSides checks cap side ia of the first operand, on face fx, against cap side ib of the second, on face fy
// (§19.3): one exact plane with opposite outward normals, each face's held corners in it and facing out of its own
// operand, each operand's held mesh in its own closed half-space, and a point of the plane that lies inside both held
// faces deeper than each face's outline reach.
func (ff *FlushFaces) separatedSides(ia, ib int, fx, fy *flushFace) (separation, error) {
	ca, cb := ff.sides[0][ia], ff.sides[1][ib]
	if err := ff.budget.Step(); err != nil {
		return separation{}, err
	}
	if !ratIsZero(ratCross(ca.N, cb.N)) || ratDot(ca.N, cb.N).Sign() >= 0 || ratDot(ca.N, ratSub(cb.O, ca.O)).Sign() != 0 {
		return separation{}, nil
	}
	for _, f := range [2]struct {
		op   *flushOperand
		face *flushFace
		side CapSide
	}{{ff.ops[0], fx, ca}, {ff.ops[1], fy, cb}} {
		ok, err := f.op.faceOnSide(ff.budget, f.face, f.side)
		if err != nil || !ok {
			return separation{}, err
		}
	}
	for k, side := range [2]CapSide{ca, cb} {
		ok, err := ff.peersClear(k, side)
		if err != nil || !ok {
			return separation{}, err
		}
	}
	for k, idx := range [2]int{ia, ib} {
		ok, err := ff.heldInside(k, idx)
		if err != nil || !ok {
			return separation{}, err
		}
	}
	for _, f := range [2]struct {
		op   *flushOperand
		face *flushFace
	}{{ff.ops[0], fx}, {ff.ops[1], fy}} {
		if err := f.op.readOutline(ff.budget, f.face); err != nil {
			return separation{}, err
		}
	}
	ox, oy := fx.outline, fy.outline
	bandX, bandY := ox, oy
	for k, side := range [2]CapSide{ca, cb} {
		if side.Outline == nil {
			continue
		}
		held := [2]flushface.Outline{fx.outline, fy.outline}[k]
		witness, local, ok, err := ff.localOutline(k, side, held)
		if err != nil || !ok {
			return separation{}, err
		}
		if k == 0 {
			ox, bandX = witness, local
		} else {
			oy, bandY = witness, local
		}
	}
	if ox.Axis != oy.Axis {
		return separation{}, nil
	}
	rx, ry := ox.Reach(), oy.Reach()
	if sunk := max(ca.Sunk, cb.Sunk); sunk != 0 {
		rx, ry = proofbound.AbsSumUpper(rx, sunk), proofbound.AbsSumUpper(ry, sunk)
	}
	reach := proofbound.AbsSumUpper(rx, ry)
	if proofbound.IsNonFinite(reach) {
		return separation{}, nil
	}
	for _, p := range ff.overlapCandidates(fx, fy) {
		inside := true
		for k, outline := range [2]flushface.Outline{ox, oy} {
			ok, err := flushface.Deep(ff.budget, outline, p, [2]float64{rx, ry}[k])
			if err == nil && ok && [2]CapSide{ca, cb}[k].Outline != nil {
				ok, err = flushface.Deep(ff.budget, [2]*flushFace{fx, fy}[k].outline, p, 0)
			}
			if err != nil {
				return separation{}, err
			}
			if !ok {
				inside = false
				break
			}
		}
		if inside {
			return separation{ok: true, reach: reach, band: newSeparatedBand(bandX, bandY, rx, ry, reach)}, nil
		}
	}
	return separation{}, nil
}

// peersClear proves that the selected wall is the only wall on its side
// whose true or held face can meet the opposite operand.
func (ff *FlushFaces) peersClear(k int, side CapSide) (bool, error) {
	if len(side.Peers) == 0 {
		return true, nil
	}
	region, ok := heldRegion(ff.ops[1-k])
	if !ok {
		return false, nil
	}
	op := ff.ops[k]
	var local *flushface.ContactRegion
	if len(side.Excluded) != 0 {
		local, ok = contactRegion(ff.ops[1-k])
		if !ok {
			return false, nil
		}
	}
	for _, peer := range side.Peers {
		src, ok := op.srcOf(peer)
		if !ok {
			return false, nil
		}
		bound, ok := op.m.FaceBound[peer]
		if !ok || proofbound.IsNonFinite(bound) {
			return false, nil
		}
		for _, t := range op.facetsOf[src] {
			if err := ff.budget.Step(); err != nil {
				return false, err
			}
			box := expandBoxForSlack(op.bm.Boxes[t], max(bound, op.bm.FacetBound[t]))
			if local == nil && BoxesWithin(box, region, 0) || local != nil && local.Within(flushface.EncloseContactBox(box), 0) {
				return false, nil
			}
		}
	}
	return true, nil
}

// maxCentroidCandidates caps how many facet centroids of each face overlapCandidates tries.
const maxCentroidCandidates = 64

// overlapCandidates lists the points separatedSides tries as a common deep point of faces fx and fy: the mean of each
// face's outline corners, their midpoint, and the centroids of up to maxCentroidCandidates facets of each face. Any
// float point serves, since Deep certifies the point of the plane that projects onto it.
func (ff *FlushFaces) overlapCandidates(fx, fy *flushFace) []r3.Vec {
	mean := func(o flushface.Outline) (r3.Vec, bool) {
		var s r3.Vec
		for _, e := range o.Edges {
			s = s.Add(e.A)
		}
		if len(o.Edges) == 0 {
			return r3.Vec{}, false
		}
		return s.Scale(1 / float64(len(o.Edges))), true
	}
	var out []r3.Vec
	mx, okx := mean(fx.outline)
	my, oky := mean(fy.outline)
	if okx {
		out = append(out, mx)
	}
	if oky {
		out = append(out, my)
	}
	if okx && oky {
		out = append(out, mx.Add(my).Scale(0.5))
	}
	for _, f := range [2]struct {
		op   *flushOperand
		face *flushFace
	}{{ff.ops[0], fx}, {ff.ops[1], fy}} {
		for k, t := range f.face.facets {
			if k == maxCentroidCandidates {
				break
			}
			c := TriCorners(f.op.bm, t)
			out = append(out, c[0].Add(c[1]).Add(c[2]).Scale(1.0/3))
		}
	}
	return out
}

// faceOnSide reports whether every held corner of face f lies exactly in side's plane and f's first facet faces along
// side's outward normal, so the held face is the side's cap seen from outside its operand. It charges one step per
// distinct corner.
func (op *flushOperand) faceOnSide(budget *proofbound.WorkBudget, f *flushFace, side CapSide) (bool, error) {
	return op.faceOnReader(budget, f, newSideReader(side))
}

// faceOnReader is faceOnSide for a caller that reads many faces against one side.
func (op *flushOperand) faceOnReader(budget *proofbound.WorkBudget, f *flushFace, side sideReader) (bool, error) {
	seen := make(map[int]struct{}, len(f.facets)+2)
	for _, t := range f.facets {
		for _, v := range op.bm.Tris[t] {
			if _, done := seen[v]; done {
				continue
			}
			seen[v] = struct{}{}
			if err := budget.Step(); err != nil {
				return false, err
			}
			if side.of(op.bm.Verts[v]) != 0 {
				return false, nil
			}
		}
	}
	c := TriCorners(op.bm, f.first)
	a := ratVec(c[0])
	normal := ratCross(ratSub(ratVec(c[1]), a), ratSub(ratVec(c[2]), a))
	return ratDot(normal, side.exact.N).Sign() > 0, nil
}

// heldInside reports whether operand k's held mesh lies in the closed half-space of its cap side idx and meets the
// side's plane only in the closure of the side's face: every held vertex lies on the inner side or on the plane, no
// facet of another face lies in the plane, and a facet of another face that touches the plane does so along an edge or
// at a vertex of the face's own facets. It is memoised per side.
func (ff *FlushFaces) heldInside(k, idx int) (bool, error) {
	key := [2]int{k, idx}
	if v, ok := ff.inside[key]; ok {
		return v, nil
	}
	ok, err := ff.readHeldInside(k, idx)
	if err != nil {
		return false, err
	}
	if ff.inside == nil {
		ff.inside = map[[2]int]bool{}
	}
	ff.inside[key] = ok
	return ok, nil
}

func (ff *FlushFaces) readHeldInside(k, idx int) (bool, error) {
	side := ff.sides[k][idx]
	var local *flushface.ContactRegion
	if len(side.Excluded) != 0 {
		var ok bool
		local, ok = contactRegion(ff.ops[1-k])
		if !ok {
			return false, nil
		}
		for _, box := range side.Excluded {
			if local.Within(box, 0) {
				return false, nil
			}
		}
	}
	return ff.ops[k].readHeldInsideSide(ff.budget, side, local)
}

func (op *flushOperand) readHeldInsideSide(budget *proofbound.WorkBudget, side CapSide,
	local *flushface.ContactRegion,
) (bool, error) {
	bm := op.bm
	src, ok := op.srcOf(side.Face)
	if !ok {
		return false, nil
	}
	// A local side (§20.2) is read only on the facets whose boxes meet its region, and on their vertices.
	inRegion := func(t int) bool {
		if local != nil {
			tri := TriCorners(bm, t)
			return local.Within(flushface.EncloseContact(tri[:], 0), 0)
		}
		return side.Region == nil || BoxesWithin(bm.Boxes[t], *side.Region, 0)
	}
	read := make([]bool, len(bm.Verts))
	for t, tri := range bm.Tris {
		if inRegion(t) {
			read[tri[0]], read[tri[1]], read[tri[2]] = true, true, true
		}
	}
	on := make([]bool, len(bm.Verts))
	for v, p := range bm.Verts {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if !read[v] {
			continue
		}
		if !proofbound.FiniteVec(p) {
			return false, nil
		}
		switch sideOf(side, p) {
		case 1:
			return false, nil
		case 0:
			on[v] = true
		}
	}
	verts := map[int]struct{}{}
	edges := map[[2]int]struct{}{}
	for _, wall := range append([]*topo.Face{side.Face}, side.Peers...) {
		s, ok := op.srcOf(wall)
		if !ok {
			return false, nil
		}
		if wall != side.Face {
			exact, err := op.faceOnSide(budget, op.head(s), side)
			if err != nil || !exact {
				return false, err
			}
		}
		for _, t := range op.facetsOf[s] {
			tri := bm.Tris[t]
			for e := range 3 {
				a, b := tri[e], tri[(e+1)%3]
				verts[a] = struct{}{}
				edges[[2]int{min(a, b), max(a, b)}] = struct{}{}
			}
		}
	}
	for t, tri := range bm.Tris {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if bm.Src[t] == src || !inRegion(t) {
			continue
		}
		var in []int
		for _, v := range tri {
			if on[v] {
				in = append(in, v)
			}
		}
		switch len(in) {
		case 3:
			peer := t < len(op.m.Source) && slices.Contains(side.Peers, op.m.Source[t])
			if !peer {
				return false, nil
			}
		case 2:
			if _, ok := edges[[2]int{min(in[0], in[1]), max(in[0], in[1])}]; !ok {
				return false, nil
			}
		case 1:
			if _, ok := verts[in[0]]; !ok {
				return false, nil
			}
		}
	}
	return true, nil
}

// srcOf returns the source id of face f in the operand, or false when no facet comes from it.
func (op *flushOperand) srcOf(f *topo.Face) (int, bool) {
	if f == nil {
		return 0, false
	}
	if op.srcByFace == nil {
		op.srcByFace = map[*topo.Face]int{}
		for t, s := range op.bm.Src {
			if t < len(op.m.Source) && op.m.Source[t] != nil {
				op.srcByFace[op.m.Source[t]] = s
			}
		}
	}
	s, ok := op.srcByFace[f]
	return s, ok
}

// sideOf is the exact sign of N·(v − O): negative inside side's half-space, zero on its plane.
func sideOf(side CapSide, v r3.Vec) int {
	// Only the sign is wanted, so the sum is held as num/den with den positive and never reduced.
	var num, den, term, part big.Int
	den.SetInt64(1)
	for k, p := range ratVec(v) {
		n, o := side.N[k], side.O[k]
		term.Mul(p.Num(), o.Denom())
		term.Sub(&term, part.Mul(o.Num(), p.Denom()))
		term.Mul(&term, n.Num())
		part.Mul(n.Denom(), p.Denom())
		part.Mul(&part, o.Denom())
		num.Mul(&num, &part)
		num.Add(&num, term.Mul(&term, &den))
		den.Mul(&den, &part)
	}
	return num.Sign()
}

// sideReader answers sideOf for many points of one side. It holds N and O rounded to floats, which decide every point
// clearly off the plane.
type sideReader struct {
	exact CapSide
	n, o  [3]float64
}

func newSideReader(side CapSide) sideReader {
	r := sideReader{exact: side}
	for k := range 3 {
		r.n[k], _ = side.N[k].Float64()
		r.o[k], _ = side.O[k].Float64()
	}
	return r
}

// of is sideOf(r.exact, v). With u = 2⁻⁵³, each rounded n and o is within a factor 1 ± u of the exact one, or within
// 2⁻¹⁰⁷⁵ of it below the normal range. So each float term n·(v − o) is within 4u·|n|·(|v| + |o|) of the exact term to
// first order, and the three-term sum adds at most 2u of the terms' sizes: under 8u·size, where size sums
// |n|·(|v| + |o|). The test asks for 32u, which also covers the rounding of size itself. Where size is at least
// 2⁻⁵⁰⁰ and every n, o and v is at most 2⁵⁰⁰, an underflow moves a term by less than 2⁻⁵⁷⁰, which the rest of the 32u
// covers. Anything else, NaN and infinities among it, is read exactly.
func (r *sideReader) of(v r3.Vec) int {
	sum, size, largest := 0.0, 0.0, 0.0
	for k, x := range [3]float64{v.X, v.Y, v.Z} {
		n, o := r.n[k], r.o[k]
		sum += n * (x - o)
		size += math.Abs(n) * (math.Abs(x) + math.Abs(o))
		largest = max(largest, math.Abs(n), math.Abs(o), math.Abs(x))
	}
	if size >= 0x1p-500 && largest <= 0x1p500 && math.Abs(sum) > 0x1p-48*size {
		if sum > 0 {
			return 1
		}
		return -1
	}
	return sideOf(r.exact, v)
}

func ratDot(a, b [3]*big.Rat) *big.Rat {
	s := new(big.Rat)
	for k := range 3 {
		s.Add(s, new(big.Rat).Mul(a[k], b[k]))
	}
	return s
}

func ratNeg(a [3]*big.Rat) [3]*big.Rat {
	return [3]*big.Rat{new(big.Rat).Neg(a[0]), new(big.Rat).Neg(a[1]), new(big.Rat).Neg(a[2])}
}

func ratIsZero(a [3]*big.Rat) bool { return a[0].Sign() == 0 && a[1].Sign() == 0 && a[2].Sign() == 0 }

// ivPoint is the exact value of a degenerate interval, or nil.
func ivPoint(iv proofbound.RatInterval) *big.Rat {
	if iv.Lo == nil || iv.Hi == nil || iv.Lo.Cmp(iv.Hi) != 0 {
		return nil
	}
	return iv.Lo
}

func ivPoint3(iv proofbound.IvVec3) ([3]*big.Rat, bool) {
	var out [3]*big.Rat
	for k := range 3 {
		if out[k] = ivPoint(iv[k]); out[k] == nil {
			return out, false
		}
	}
	return out, true
}

func ratFrameEqual(a, b [4][3]*big.Rat) bool {
	for i := range a {
		for k := range 3 {
			if a[i][k].Cmp(b[i][k]) != 0 {
				return false
			}
		}
	}
	return true
}
