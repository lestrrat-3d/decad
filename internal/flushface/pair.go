package flushface

import (
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Zone is the neighbourhood of one held crossing of two circle intervals whose true crossing may lie elsewhere
// (agent-docs/flush-contact-design.md §4.4.1). Every point of the result near the crossing whose position the held
// outlines do not fix lies in Box, a disc of radius Reach/2 about Center, rounded outward.
type Zone struct {
	// XH is the held crossing, exact; Center is XH rounded to floats.
	XH     [3]*big.Rat
	Center r3.Vec
	// Box is the box of the zone disc, and Reach its diameter 2 r_Z, rounded up.
	Box   [2]r3.Vec
	Reach float64
	// Circles holds the circle of each outline's interval, the first outline passed to Clear first, and Run the held
	// edges of each interval's whole run, in run order. Arcs reports that every edge of each run turns the same way
	// about its circle's centre; only then does Inside say, for each outline, whether its face lies inside its circle.
	Circles [2]Circle
	Run     [2][]Edge
	Arcs    bool
	Inside  [2]bool
	// Edges holds every outline edge of both faces, shared by the pair's zones.
	Edges []ZoneEdge
}

// ZoneEdge is one held outline edge: the outline it belongs to (0 for the first passed to Clear), its ends, box and
// width.
type ZoneEdge struct {
	Face  int
	A, B  r3.Vec
	Box   [2]r3.Vec
	Width float64
}

func newZoneEdges(outs [2]Outline) []ZoneEdge {
	var out []ZoneEdge
	for f, o := range outs {
		for _, e := range o.Edges {
			out = append(out, ZoneEdge{Face: f, A: e.A, B: e.B, Box: segBox(e.A, e.B), Width: e.width()})
		}
	}
	return out
}

// pairEdges lists an interval's outline edges.
func (s *solver) pairEdges(iv interval) []int {
	return s.runs[iv.face][iv.run].edges[iv.lo : iv.hi+1]
}

// checkPair checks I4 to I8 for the intervals ivs[key[0]] and ivs[key[1]] and builds the zone (§2.5).
func (s *solver) checkPair(key [2]int, fails []failure) (*Zone, bool, error) {
	ivs := [2]interval{s.ivs[key[0]], s.ivs[key[1]]}
	if ivs[0].face == ivs[1].face {
		return nil, false, nil
	}
	if ivs[0].face == 1 {
		ivs[0], ivs[1] = ivs[1], ivs[0]
	}
	edges := [2][]int{s.pairEdges(ivs[0]), s.pairEdges(ivs[1])}
	circles := [2]Circle{s.runs[0][ivs[0].run].circle, s.runs[1][ivs[1].run].circle}
	if !transversal(circles[0], circles[1]) {
		return nil, false, nil
	}
	hit, ok, err := s.heldCrossing(edges)
	if err != nil || !ok {
		return nil, false, err
	}
	w := 0.0
	for f := range edges {
		for _, e := range edges[f] {
			ed := s.outs[f].Edges[e]
			w = max(w, ed.RA, ed.RB)
		}
	}
	if !s.secondPointApart(circles, edges, w) {
		return nil, false, nil
	}
	if !s.vertexSides(circles, edges, hit, fails) {
		return nil, false, nil
	}
	z, ok := s.zoneOf(hit, fails, w)
	if !ok {
		return nil, false, nil
	}
	z.Circles, z.Arcs = circles, true
	for f := range ivs {
		run := s.runs[ivs[f].face][ivs[f].run].edges
		turn := 0
		for _, e := range run {
			ed := s.outs[f].Edges[e]
			z.Run[f] = append(z.Run[f], ed)
			t := dot3(cross3(sub3(ratVec3(ed.B), ratVec3(ed.A)), sub3(ratVec3(circles[f].C), ratVec3(ed.A))),
				ratVec3(circles[f].N)).Sign()
			if t == 0 || (turn != 0 && t != turn) {
				z.Arcs = false
			}
			turn = t
		}
		// The face lies left of its outline edges as seen against its outward normal; the centre lies left of a run
		// that turns positively about N. Out relates the two normals.
		z.Inside[f] = turn*int(circles[f].Out) > 0
		if circles[f].Out == 0 {
			z.Arcs = false
		}
	}
	return z, true, nil
}

// transversal is I5: the circles differ and cross in two points, (R₁−R₂)² < |C₁−C₂|² < (R₁+R₂)², exactly.
func transversal(a, b Circle) bool {
	if a.same(b) || !(a.R > 0) || !(b.R > 0) || math.IsInf(a.R, 0) || math.IsInf(b.R, 0) {
		return false
	}
	ra, rb := new(big.Rat).SetFloat64(a.R), new(big.Rat).SetFloat64(b.R)
	d := sub3(ratVec3(b.C), ratVec3(a.C))
	d2 := dot3(d, d)
	diff := new(big.Rat).Sub(ra, rb)
	sum := new(big.Rat).Add(ra, rb)
	return new(big.Rat).Mul(diff, diff).Cmp(d2) < 0 && d2.Cmp(new(big.Rat).Mul(sum, sum)) < 0
}

// crossing is the held crossing of two intervals: the edge of each it lies on, and its exact point.
type crossing struct {
	edge [2]int
	pos  [2]int
	xh   [3]*big.Rat
}

// heldCrossing is I4: the intervals share exactly one point, a proper crossing of one edge of each, decided by exact
// orientations over the edge pairs whose boxes meet. A touch or an overlap refuses.
func (s *solver) heldCrossing(edges [2][]int) (crossing, bool, error) {
	var hit crossing
	count := 0
	for ia, ea := range edges[0] {
		a := s.outs[0].Edges[ea]
		for ib, eb := range edges[1] {
			b := s.outs[1].Edges[eb]
			if err := s.budget.Step(); err != nil {
				return crossing{}, false, err
			}
			if !within(segBox(a.A, a.B), segBox(b.A, b.B), 0) {
				continue
			}
			p, q, c, d := rat2(a.A, s.outs[0].Axis), rat2(a.B, s.outs[0].Axis), rat2(b.A, s.outs[0].Axis), rat2(b.B, s.outs[0].Axis)
			o1, o2 := orient(c, d, p), orient(c, d, q)
			if o1.Sign()*o2.Sign() < 0 && orient(p, q, c).Sign()*orient(p, q, d).Sign() < 0 {
				count++
				t := new(big.Rat).Quo(o1, new(big.Rat).Sub(o1, o2))
				pa, pb := ratVec3(a.A), ratVec3(a.B)
				var xh [3]*big.Rat
				for k := range xh {
					xh[k] = new(big.Rat).Add(pa[k], new(big.Rat).Mul(t, new(big.Rat).Sub(pb[k], pa[k])))
				}
				hit = crossing{edge: [2]int{ea, eb}, pos: [2]int{ia, ib}, xh: xh}
				continue
			}
			if segSegDist2(p, q, c, d).Sign() == 0 {
				return crossing{}, false, nil
			}
		}
	}
	return hit, count == 1, nil
}

// secondPointApart is I7: of the two points where the circles meet, exactly one lies in the box of the held chains
// grown by w, and the other lies apart from it.
func (s *solver) secondPointApart(circles [2]Circle, edges [2][]int, w float64) bool {
	ra, rb := new(big.Rat).SetFloat64(circles[0].R), new(big.Rat).SetFloat64(circles[1].R)
	ca, cb, n := ratVec3(circles[0].C), ratVec3(circles[1].C), ratVec3(circles[0].N)
	d := sub3(cb, ca)
	d2 := dot3(d, d)
	nn := dot3(n, n)
	if d2.Sign() == 0 || nn.Sign() == 0 {
		return false
	}
	ra2, rb2 := new(big.Rat).Mul(ra, ra), new(big.Rat).Mul(rb, rb)
	num := new(big.Rat).Add(new(big.Rat).Sub(ra2, rb2), d2)
	k := new(big.Rat).Quo(num, new(big.Rat).Mul(big.NewRat(2, 1), d2))
	h2 := new(big.Rat).Sub(ra2, new(big.Rat).Quo(new(big.Rat).Mul(num, num), new(big.Rat).Mul(big.NewRat(4, 1), d2)))
	if h2.Sign() <= 0 {
		return false
	}
	q := new(big.Rat).Quo(h2, new(big.Rat).Mul(nn, d2))
	lo, hi := sqrtBounds(q)
	perp := cross3(n, d)
	var boxes [2][3][2]*big.Rat
	for i := range 3 {
		mid := new(big.Rat).Add(ca[i], new(big.Rat).Mul(k, d[i]))
		a, b := new(big.Rat).Mul(lo, perp[i]), new(big.Rat).Mul(hi, perp[i])
		if a.Cmp(b) > 0 {
			a, b = b, a
		}
		boxes[0][i] = [2]*big.Rat{new(big.Rat).Add(mid, a), new(big.Rat).Add(mid, b)}
		boxes[1][i] = [2]*big.Rat{new(big.Rat).Sub(mid, b), new(big.Rat).Sub(mid, a)}
	}
	held := s.chainBox(edges, w)
	meets := func(b [3][2]*big.Rat) bool {
		for i := range 3 {
			l, h := new(big.Rat).SetFloat64(held[0][i]), new(big.Rat).SetFloat64(held[1][i])
			if b[i][1].Cmp(l) < 0 || b[i][0].Cmp(h) > 0 {
				return false
			}
		}
		return true
	}
	return meets(boxes[0]) != meets(boxes[1])
}

// chainBox is the box of the held edges of both intervals grown by w, rounded outward.
func (s *solver) chainBox(edges [2][]int, w float64) [2][3]float64 {
	lo := [3]float64{math.Inf(1), math.Inf(1), math.Inf(1)}
	hi := [3]float64{math.Inf(-1), math.Inf(-1), math.Inf(-1)}
	for f := range edges {
		for _, e := range edges[f] {
			ed := s.outs[f].Edges[e]
			for _, p := range [2]r3.Vec{ed.A, ed.B} {
				for i, c := range [3]float64{p.X, p.Y, p.Z} {
					lo[i], hi[i] = min(lo[i], c), max(hi[i], c)
				}
			}
		}
	}
	for i := range lo {
		lo[i], hi[i] = dn(lo[i]-w), up(hi[i]+w)
	}
	return [2][3]float64{lo, hi}
}

// sqrtBounds returns rationals lo ≤ √q ≤ hi, 2⁻¹⁶⁰ apart, for a positive rational q.
func sqrtBounds(q *big.Rat) (*big.Rat, *big.Rat) {
	const bits = 160
	n := new(big.Int).Lsh(q.Num(), 2*bits)
	n.Quo(n, q.Denom())
	s := new(big.Int).Sqrt(n)
	den := new(big.Int).Lsh(big.NewInt(1), bits)
	return new(big.Rat).SetFrac(s, den), new(big.Rat).SetFrac(new(big.Int).Add(s, big.NewInt(1)), den)
}

// side is I8's classification of the vertex v, moving by rho, against the circle c grown by its Bound: +1 outside it,
// -1 inside it, 0 when the move may reach the true outline.
func side(v r3.Vec, rho float64, c Circle) int {
	// The true vertex lies within rho of v and the true outline within Bound of the circle.
	rho = proofbound.AbsSumUpper(rho, c.Bound)
	if math.IsInf(rho, 0) || math.IsNaN(rho) {
		return 0
	}
	d := sub3(ratVec3(v), ratVec3(c.C))
	d2 := dot3(d, d)
	r, e := new(big.Rat).SetFloat64(c.R), new(big.Rat).SetFloat64(rho)
	out := new(big.Rat).Add(r, e)
	if d2.Cmp(new(big.Rat).Mul(out, out)) > 0 {
		return 1
	}
	in := new(big.Rat).Sub(r, e)
	if in.Sign() > 0 && d2.Cmp(new(big.Rat).Mul(in, in)) < 0 {
		return -1
	}
	return 0
}

// vertexSides is I8: no failing vertex of one interval changes its side of the other's circle. The two guards of an
// interval lie on opposite sides of the other circle, and a vertex lies on its first guard's side exactly when it comes
// before the crossing along the interval.
func (s *solver) vertexSides(circles [2]Circle, edges [2][]int, hit crossing, fails []failure) bool {
	vertex := func(f, i int) (r3.Vec, float64) {
		if i < len(edges[f]) {
			e := s.outs[f].Edges[edges[f][i]]
			return e.A, e.RA
		}
		e := s.outs[f].Edges[edges[f][i-1]]
		return e.B, e.RB
	}
	for f := range edges {
		other := circles[1-f]
		v0, r0 := vertex(f, 0)
		vn, rn := vertex(f, len(edges[f]))
		first, last := side(v0, r0, other), side(vn, rn, other)
		if first == 0 || last == 0 || first == last {
			return false
		}
		for _, fl := range fails {
			if fl.face != f || fl.part == partEdge {
				continue
			}
			i := slices.Index(edges[f], fl.m)
			if fl.part == partB {
				i++
			}
			if i <= 0 || i >= len(edges[f]) {
				return false
			}
			v, r := vertex(f, i)
			sd := side(v, r, other)
			if sd == 0 || (sd == first) != (i <= hit.pos[f]) {
				return false
			}
		}
	}
	return true
}

// zoneOf builds the zone of §2.5: the disc about the held crossing that holds every failure's box piece and reaches w
// past it.
func (s *solver) zoneOf(hit crossing, fails []failure, w float64) (*Zone, bool) {
	var center r3.Vec
	for i, c := range hit.xh {
		center = setComponent(center, i, ratNearest(c))
	}
	far := 0.0
	for _, fl := range fails {
		part := s.outs[fl.face].Edges[fl.m]
		box := segBox(part.A, part.B)
		switch fl.part {
		case partA:
			box = [2]r3.Vec{part.A, part.A}
		case partB:
			box = [2]r3.Vec{part.B, part.B}
		}
		target := s.outs[1-fl.face].Edges[fl.e]
		piece := intersect(box, grow(segBox(target.A, target.B), fl.pad))
		for _, corner := range corners(piece) {
			far = max(far, vecLenUp(corner.Sub(center)))
		}
	}
	mag := 0.0
	for _, c := range [3]float64{center.X, center.Y, center.Z} {
		mag = max(mag, math.Abs(c))
	}
	// The held crossing is rounded to the nearest floats, within a few ulps of the largest coordinate.
	slack := proofbound.ProductUpper(mag, 8*0x1p-52)
	rz := proofbound.AbsSumUpper(far, w, slack)
	reach := proofbound.AbsSumUpper(rz, rz)
	if !finiteBound(reach) {
		return nil, false
	}
	return &Zone{XH: hit.xh, Center: center, Reach: reach, Box: grow([2]r3.Vec{center, center}, rz)}, true
}

func vecLenUp(v r3.Vec) float64 {
	sq := proofbound.AbsSumUpper(proofbound.ProductUpper(math.Abs(v.X), math.Abs(v.X)),
		proofbound.ProductUpper(math.Abs(v.Y), math.Abs(v.Y)), proofbound.ProductUpper(math.Abs(v.Z), math.Abs(v.Z)))
	return proofbound.UpRound(math.Sqrt(up(sq)))
}

// grow widens a box by r on every side, rounded outward.
func grow(b [2]r3.Vec, r float64) [2]r3.Vec {
	return [2]r3.Vec{
		{X: dn(b[0].X - r), Y: dn(b[0].Y - r), Z: dn(b[0].Z - r)},
		{X: up(b[1].X + r), Y: up(b[1].Y + r), Z: up(b[1].Z + r)},
	}
}

// intersect is the box common to a and b, or a when they share no point.
func intersect(a, b [2]r3.Vec) [2]r3.Vec {
	out := [2]r3.Vec{
		{X: max(a[0].X, b[0].X), Y: max(a[0].Y, b[0].Y), Z: max(a[0].Z, b[0].Z)},
		{X: min(a[1].X, b[1].X), Y: min(a[1].Y, b[1].Y), Z: min(a[1].Z, b[1].Z)},
	}
	if out[0].X > out[1].X || out[0].Y > out[1].Y || out[0].Z > out[1].Z {
		return a
	}
	return out
}

func corners(b [2]r3.Vec) []r3.Vec {
	out := make([]r3.Vec, 0, 8)
	for _, x := range [2]float64{b[0].X, b[1].X} {
		for _, y := range [2]float64{b[0].Y, b[1].Y} {
			for _, z := range [2]float64{b[0].Z, b[1].Z} {
				out = append(out, r3.Vec{X: x, Y: y, Z: z})
			}
		}
	}
	return out
}

func setComponent(v r3.Vec, i int, c float64) r3.Vec {
	switch i {
	case 0:
		v.X = c
	case 1:
		v.Y = c
	default:
		v.Z = c
	}
	return v
}

// ratNearest is the float nearest the rational r.
func ratNearest(r *big.Rat) float64 {
	f, _ := r.Float64()
	return f
}

func ratVec3(v r3.Vec) [3]*big.Rat {
	return [3]*big.Rat{new(big.Rat).SetFloat64(v.X), new(big.Rat).SetFloat64(v.Y), new(big.Rat).SetFloat64(v.Z)}
}

func sub3(a, b [3]*big.Rat) [3]*big.Rat {
	return [3]*big.Rat{new(big.Rat).Sub(a[0], b[0]), new(big.Rat).Sub(a[1], b[1]), new(big.Rat).Sub(a[2], b[2])}
}

func dot3(a, b [3]*big.Rat) *big.Rat {
	out := new(big.Rat)
	for i := range 3 {
		out.Add(out, new(big.Rat).Mul(a[i], b[i]))
	}
	return out
}

func cross3(a, b [3]*big.Rat) [3]*big.Rat {
	mul := func(i, j int) *big.Rat {
		return new(big.Rat).Sub(new(big.Rat).Mul(a[i], b[j]), new(big.Rat).Mul(a[j], b[i]))
	}
	return [3]*big.Rat{mul(1, 2), mul(2, 0), mul(0, 1)}
}
