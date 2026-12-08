package meshbool

import (
	"fmt"
	"math"
	"math/big"
	"sort"

	"github.com/lestrrat-3d/decad/internal/flushface"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// This file charges the result near a crossing of two circle intervals (agent-docs/flush-contact-design.md §4.4.1,
// "The zone and the bounds"): every kept triangle near the zone takes the zone's reach at each corner, and the planar
// triangles that stand for the corner's true region are checked to keep their pieces.

// zoneCharge is one crossing's zone and the exact plane the two carrier faces lie in.
type zoneCharge struct {
	*flushface.Zone
	plane exactPlane
}

// zoneBoxSlack is how many floats a kept corner's rounded position may differ from its exact one, in each direction.
const zoneBoxSlack = 2

// chargeZones raises the bounds of the kept facets near each zone. A zone whose charged facets are not all planar
// refuses (refuseBandZone); a planar zone must pass planarZoneCharge. Both read only the exact kept corners.
func chargeZones(zones []*zoneCharge, kept []KeptFacet) error {
	boxes := make([][2]r3.Vec, len(kept))
	for i := range kept {
		boxes[i] = keptBox(kept[i])
	}
	claimed := make([]int, len(kept))
	for zi, z := range zones {
		var charged []int
		for i := range kept {
			if boxesMeet(boxes[i], z.Box) {
				charged = append(charged, i)
			}
		}
		if err := refuseBandZone(z, kept, charged); err != nil {
			return err
		}
		for _, i := range charged {
			if claimed[i] != 0 {
				return ErrUnclassifiableContact(`two flush crossings charge one result triangle`)
			}
			claimed[i] = zi + 1
		}
		if err := z.chargePlanar(kept, boxes, charged); err != nil {
			return err
		}
	}
	return nil
}

// refuseBandZone is the stand-in for the band charge of agent-docs/flush-contact-design.md §4.4.1 ("The band near the
// corner"): a crossing whose zone charges a kept facet that is not in the carrier plane, a band or a wall meeting the
// outline, refuses the pair as it was refused before the rule existed. The band charge replaces this function.
func refuseBandZone(z *zoneCharge, kept []KeptFacet, charged []int) error {
	for _, i := range charged {
		if !z.plane.holdsX(kept[i].V[:]...) {
			return ErrUnclassifiableContact(`a flush crossing's zone charges a facet off the carrier plane`)
		}
	}
	return nil
}

// chargePlanar charges the planar triangles near the crossing. The region R they cover must be one polygon whose
// boundary runs along the carrier outlines through the held crossing and back along sides they share with uncharged
// triangles. Each triangle t then takes max(M + s, g, b_t) at every corner: M the largest of its corner bounds and the
// zone's reach, s the corner arcs' sagitta, g the bound of the largest move of R's boundary onto the true one, and b_t
// the distance a point of t may lie from the part of t every true piece covers.
func (z *zoneCharge) chargePlanar(kept []KeptFacet, boxes [][2]r3.Vec, charged []int) error {
	if len(charged) == 0 {
		return ErrUnclassifiableContact(`a flush crossing has no result triangle`)
	}
	region := boxes[charged[0]]
	for _, i := range charged[1:] {
		region = joinBoxes(region, boxes[i])
	}
	if err := z.checkRegion(kept, boxes, charged, region); err != nil {
		return err
	}
	charge := make([]float64, len(charged))
	g := 0.0
	for n, i := range charged {
		m := z.Reach
		for _, b := range kept[i].Beta {
			m = max(m, b)
		}
		charge[n] = proofbound.AbsSumUpper(m, z.Sagitta)
		g = max(g, charge[n])
	}
	ow := 0.0
	for _, e := range z.Edges {
		if boxesMeet(e.Box, region) {
			ow = max(ow, e.Width)
		}
	}
	g = max(g, proofbound.AbsSumUpper(ow, z.Sagitta))
	g = proofbound.AbsSumUpper(g, proofbound.ProductUpper(g, 1e-9))
	for n, i := range charged {
		b, ok := insetBound(kept[i], g)
		if !ok {
			return ErrUnclassifiableContact(`a flush crossing's triangle is too thin for its bound`)
		}
		c := max(charge[n], g, b)
		for k := range kept[i].Beta {
			kept[i].Beta[k] = max(kept[i].Beta[k], c)
		}
		kept[i].Delta = max(kept[i].Delta, c)
	}
	return nil
}

// boundarySide is one side of R's boundary: its end keys and points, whether an uncharged planar triangle lies across
// it (inner), and, for an outline side, which interval it lies on.
type boundarySide struct {
	a, b   string
	pa, pb proof.Xpt
	inner  bool
	owner  int
}

// checkRegion checks the shape of R, the union of the charged triangles.
func (z *zoneCharge) checkRegion(kept []KeptFacet, boxes [][2]r3.Vec, charged []int, region [2]r3.Vec) error {
	refuse := func(what string) error {
		return ErrUnclassifiableContact(fmt.Sprintf(`a flush crossing's charged region %s`, what))
	}
	inside := make(map[int]struct{}, len(charged))
	for _, i := range charged {
		inside[i] = struct{}{}
	}
	// Every planar triangle that may share a side with R counts its sides, charged ones apart. A vertex of one
	// triangle that lies inside the side of another splits that side, so the two meet along equal pieces.
	var near []int
	verts := map[string]proof.Xpt{}
	for i := range kept {
		if !boxesMeet(boxes[i], region) {
			continue
		}
		if _, ours := inside[i]; !ours && !z.plane.holdsX(kept[i].V[:]...) {
			continue
		}
		near = append(near, i)
		for k := range 3 {
			verts[keyOfKept(kept[i], k)] = kept[i].V[k]
		}
	}
	total, own := map[[2]string]int{}, map[[2]string]int{}
	for _, i := range near {
		_, ours := inside[i]
		for k := range 3 {
			for _, piece := range sidePieces(kept[i], k, verts) {
				total[piece.key()]++
				if ours {
					own[piece.key()]++
				}
			}
		}
	}
	var sides []boundarySide
	degree := map[string][]int{}
	for _, i := range charged {
		for k := range 3 {
			for _, piece := range sidePieces(kept[i], k, verts) {
				e := piece.key()
				if total[e] > 2 {
					return refuse(`has a side shared by three triangles`)
				}
				if own[e] != 1 {
					continue
				}
				s := boundarySide{a: piece.a, b: piece.b, pa: piece.pa, pb: piece.pb, inner: total[e] == 2, owner: -1}
				degree[s.a] = append(degree[s.a], len(sides))
				degree[s.b] = append(degree[s.b], len(sides))
				sides = append(sides, s)
			}
		}
	}
	if len(sides) < 3 {
		return refuse(`has no boundary`)
	}
	for _, at := range degree {
		if len(at) != 2 {
			return refuse(`has a boundary that is not a simple loop`)
		}
	}
	walk, ok := walkBoundary(sides, degree)
	if !ok {
		return refuse(`has more than one boundary loop`)
	}
	for n := range walk {
		if walk[n].inner {
			continue
		}
		face, ok := z.chainOwner(walk[n].pa, walk[n].pb)
		if !ok {
			return refuse(`has an outline side off the crossing's intervals`)
		}
		walk[n].owner = face
	}
	if !z.runThroughCrossing(walk) {
		return refuse(`has an outline that is not one run through the held crossing`)
	}
	return nil
}

// walkBoundary orders the sides of a boundary whose every vertex has two sides into one loop, each side turned to
// run from the vertex the walk stands on. It reports false when the sides form more than one loop.
func walkBoundary(sides []boundarySide, degree map[string][]int) ([]boundarySide, bool) {
	out := make([]boundarySide, 0, len(sides))
	seen := make([]bool, len(sides))
	cur, from := 0, sides[0].a
	for {
		s := sides[cur]
		seen[cur] = true
		if s.a != from {
			s.a, s.b, s.pa, s.pb = s.b, s.a, s.pb, s.pa
		}
		out = append(out, s)
		next := -1
		for _, cand := range degree[s.b] {
			if !seen[cand] {
				next = cand
			}
		}
		if next < 0 {
			break
		}
		cur, from = next, s.b
	}
	return out, len(out) == len(sides)
}

// runThroughCrossing reports whether the sides of the loop with no triangle across form one run that turns from the
// first interval to the second (or back) at the held crossing exactly, and whose far ends are not the crossing.
func (z *zoneCharge) runThroughCrossing(walk []boundarySide) bool {
	n := len(walk)
	start := -1
	for i := range walk {
		if walk[i].owner >= 0 && walk[(i+n-1)%n].owner < 0 {
			if start >= 0 {
				return false
			}
			start = i
		}
	}
	if start < 0 {
		return false
	}
	switches := 0
	var turn proof.Xpt
	for k := 0; k < n && walk[(start+k)%n].owner >= 0; k++ {
		cur := walk[(start+k)%n]
		if k > 0 && cur.owner != walk[(start+k-1)%n].owner {
			switches++
			turn = cur.pa
		}
	}
	return switches == 1 && z.atCrossing(turn)
}

// atCrossing reports whether the exact point p is the held crossing.
func (z *zoneCharge) atCrossing(p proof.Xpt) bool {
	at := xptRat(p)
	for i := range at {
		if at[i].Cmp(z.XH[i]) != 0 {
			return false
		}
	}
	return true
}

// chainOwner returns the interval (0 for the first outline, 1 for the second) whose held edge holds both points of an
// outline side, exactly. A side on edges of both, or of neither, answers false.
func (z *zoneCharge) chainOwner(a, b proof.Xpt) (int, bool) {
	pa, pb := xptRat(a), xptRat(b)
	owner := -1
	for i, e := range z.Chain {
		if !onSegment(pa, e) || !onSegment(pb, e) {
			continue
		}
		face := 0
		if i >= z.ChainSplit {
			face = 1
		}
		if owner >= 0 && owner != face {
			return 0, false
		}
		owner = face
	}
	return owner, owner >= 0
}

// onSegment reports whether the exact point p lies on the held segment e: collinear and between its ends.
func onSegment(p [3]*big.Rat, e [2]r3.Vec) bool {
	a, b := ratVec(e[0]), ratVec(e[1])
	d, w := ratSub(b, a), ratSub(p, a)
	if !ratIsZero(ratCross(d, w)) {
		return false
	}
	t := ratDot(d, w)
	return t.Sign() >= 0 && t.Cmp(ratDot(d, d)) <= 0
}

func xptRat(p proof.Xpt) [3]*big.Rat {
	return [3]*big.Rat{new(big.Rat).SetFrac(p.X, p.W), new(big.Rat).SetFrac(p.Y, p.W), new(big.Rat).SetFrac(p.Z, p.W)}
}

// holdsX reports whether every exact point lies in the plane.
func (p *exactPlane) holdsX(pts ...proof.Xpt) bool {
	for _, x := range pts {
		if ratDot(p.n, ratSub(xptRat(x), p.o)).Sign() != 0 {
			return false
		}
	}
	return true
}

func keyOfKept(f KeptFacet, k int) string {
	if f.Keys[k] != "" {
		return f.Keys[k]
	}
	return f.V[k].Key()
}

// sidePiece is a part of one side of a kept triangle: the side, or the stretch between two of the vertices that lie
// on it.
type sidePiece struct {
	a, b   string
	pa, pb proof.Xpt
}

func (p sidePiece) key() [2]string {
	if p.b < p.a {
		return [2]string{p.b, p.a}
	}
	return [2]string{p.a, p.b}
}

// sidePieces splits side k of f at every vertex of verts that lies exactly inside it, in order from corner k.
func sidePieces(f KeptFacet, k int, verts map[string]proof.Xpt) []sidePiece {
	a, b := f.V[k], f.V[(k+1)%3]
	ka, kb := keyOfKept(f, k), keyOfKept(f, (k+1)%3)
	pa, pb := xptRat(a), xptRat(b)
	d := ratSub(pb, pa)
	type onSide struct {
		key string
		at  proof.Xpt
		t   *big.Rat
	}
	var inner []onSide
	for key, v := range verts {
		if key == ka || key == kb {
			continue
		}
		w := ratSub(xptRat(v), pa)
		if !ratIsZero(ratCross(d, w)) {
			continue
		}
		if t := ratDot(d, w); t.Sign() > 0 && t.Cmp(ratDot(d, d)) < 0 {
			inner = append(inner, onSide{key, v, t})
		}
	}
	sort.Slice(inner, func(i, j int) bool { return inner[i].t.Cmp(inner[j].t) < 0 })
	out := make([]sidePiece, 0, len(inner)+1)
	from, fromKey := a, ka
	for _, v := range inner {
		out = append(out, sidePiece{fromKey, v.key, from, v.at})
		from, fromKey = v.at, v.key
	}
	return append(out, sidePiece{fromKey, kb, from, b})
}

// keptBox is the box of a kept facet's rounded corners, widened by zoneBoxSlack floats each way.
func keptBox(f KeptFacet) [2]r3.Vec {
	inf := math.Inf(1)
	lo, hi := r3.Vec{X: inf, Y: inf, Z: inf}, r3.Vec{X: -inf, Y: -inf, Z: -inf}
	for _, p := range f.V {
		v := p.Vec()
		lo = r3.Vec{X: min(lo.X, v.X), Y: min(lo.Y, v.Y), Z: min(lo.Z, v.Z)}
		hi = r3.Vec{X: max(hi.X, v.X), Y: max(hi.Y, v.Y), Z: max(hi.Z, v.Z)}
	}
	step := func(x, to float64) float64 {
		for range zoneBoxSlack {
			x = math.Nextafter(x, to)
		}
		return x
	}
	return [2]r3.Vec{
		{X: step(lo.X, -inf), Y: step(lo.Y, -inf), Z: step(lo.Z, -inf)},
		{X: step(hi.X, inf), Y: step(hi.Y, inf), Z: step(hi.Z, inf)},
	}
}

// boxesMeet reports whether two boxes share a point, or may.
func boxesMeet(a, b [2]r3.Vec) bool {
	return !(a[0].X > b[1].X || b[0].X > a[1].X || a[0].Y > b[1].Y || b[0].Y > a[1].Y ||
		a[0].Z > b[1].Z || b[0].Z > a[1].Z)
}

func joinBoxes(a, b [2]r3.Vec) [2]r3.Vec {
	return [2]r3.Vec{
		{X: min(a[0].X, b[0].X), Y: min(a[0].Y, b[0].Y), Z: min(a[0].Z, b[0].Z)},
		{X: max(a[1].X, b[1].X), Y: max(a[1].Y, b[1].Y), Z: max(a[1].Z, b[1].Z)},
	}
}

// insetBound bounds, from above, how far a point of the exact triangle f may lie from the part of f at least g from
// its sides. That part is f scaled about its incentre by (r − g)/r, r the inradius, so a point lies within g·d/r of
// it, d the largest distance from the incentre to a corner. Such a part lies in the true region of R whatever the
// pieces of the other triangles do, since R's boundary lies on f's sides or outside f. It answers false when the
// inradius does not exceed g.
func insetBound(f KeptFacet, g float64) (float64, bool) {
	p := [3][3]*big.Rat{xptRat(f.V[0]), xptRat(f.V[1]), xptRat(f.V[2])}
	cr := ratCross(ratSub(p[1], p[0]), ratSub(p[2], p[0]))
	// twiceArea is |cross| = 2·area, so r = twiceArea / perimeter.
	var lo, hi [3]float64
	for k := range 3 {
		d := ratSub(p[(k+1)%3], p[k])
		sq := ratDot(d, d)
		lo[k] = math.Nextafter(math.Sqrt(math.Nextafter(ratFloatDown(sq), 0)), 0)
		hi[k] = math.Nextafter(math.Sqrt(math.Nextafter(ratFloatUp(sq), math.Inf(1))), math.Inf(1))
	}
	twiceAreaLo := math.Nextafter(math.Sqrt(math.Nextafter(ratFloatDown(ratDot(cr, cr)), 0)), 0)
	twiceAreaHi := math.Nextafter(math.Sqrt(math.Nextafter(ratFloatUp(ratDot(cr, cr)), math.Inf(1))), math.Inf(1))
	perimHi := proofbound.AbsSumUpper(hi[0], hi[1], hi[2])
	perimLo := math.Nextafter(lo[0]+lo[1]+lo[2], 0)
	if !(twiceAreaLo > 0) || proofbound.IsNonFinite(perimHi) || !(perimLo > 0) {
		return 0, false
	}
	rLo := math.Nextafter(twiceAreaLo/perimHi, 0)
	if !(rLo > g) {
		return 0, false
	}
	rHi := proofbound.DivUpper(twiceAreaHi, perimLo)
	far := 0.0
	for k := range 3 {
		// The tangent length from corner k is (b + c − a)/2 for the side a opposite it.
		sum := proofbound.AbsSumUpper(hi[(k+1)%3], hi[(k+2)%3])
		tangent := math.Max(0, math.Nextafter(sum-lo[k], math.Inf(1))/2)
		far = max(far, vecLenBound(rHi, tangent))
	}
	return proofbound.DivUpper(proofbound.ProductUpper(g, far), rLo), true
}

// vecLenBound is an upper bound of √(a² + b²) for non-negative a and b.
func vecLenBound(a, b float64) float64 {
	sq := proofbound.AbsSumUpper(proofbound.ProductUpper(a, a), proofbound.ProductUpper(b, b))
	return proofbound.UpRound(math.Sqrt(math.Nextafter(sq, math.Inf(1))))
}

func ratFloatUp(r *big.Rat) float64 {
	f, _ := r.Float64()
	if exact := new(big.Rat).SetFloat64(f); exact != nil && exact.Cmp(r) < 0 {
		f = math.Nextafter(f, math.Inf(1))
	}
	return f
}

func ratFloatDown(r *big.Rat) float64 {
	f, _ := r.Float64()
	if exact := new(big.Rat).SetFloat64(f); exact != nil && exact.Cmp(r) > 0 {
		f = math.Nextafter(f, math.Inf(-1))
	}
	return f
}
