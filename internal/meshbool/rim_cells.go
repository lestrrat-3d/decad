package meshbool

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// polytope is a convex solid as its faces' corners. Clipping keeps a little more than asked, never less.
type polytope [][]r3.Vec

func boxAround(axes [3]r3.Vec, half [3]float64) polytope {
	at := func(i, j, k float64) r3.Vec {
		return axes[0].Scale(i * half[0]).Add(axes[1].Scale(j * half[1])).Add(axes[2].Scale(k * half[2]))
	}
	var out polytope
	for _, s := range [2]float64{-1, 1} {
		out = append(out,
			[]r3.Vec{at(s, -1, -1), at(s, 1, -1), at(s, 1, 1), at(s, -1, 1)},
			[]r3.Vec{at(-1, s, -1), at(1, s, -1), at(1, s, 1), at(-1, s, 1)},
			[]r3.Vec{at(-1, -1, s), at(1, -1, s), at(1, 1, s), at(-1, 1, s)})
	}
	return out
}

// clip keeps the part with n·v ≤ h, and reports whether any is left.
func (p polytope) clip(n r3.Vec, h float64) polytope {
	lowest, highest, corners := math.Inf(1), math.Inf(-1), 0
	for _, f := range p {
		corners += len(f)
		for _, v := range f {
			d := n.Dot(v) - h
			lowest, highest = min(lowest, d), max(highest, d)
		}
	}
	if lowest >= 0 {
		return nil
	}
	if highest <= 0 {
		return p
	}
	out := make(polytope, 0, len(p)+1)
	// Faces that stay whole are shared. The cut ones take their corners from one piece of memory.
	// One piece of memory holds both: the cut faces' corners first, then the lid's.
	most := corners + 2*len(p)
	both := make([]r3.Vec, most+2*len(p))
	room, lid := both[:0:most], both[most:most]
	for _, f := range p {
		from := len(room)
		a := n.Dot(f[0]) - h
		for i, v := range f {
			w := f[(i+1)%len(f)]
			b := n.Dot(w) - h
			if a <= 0 {
				room = append(room, v)
				if a == 0 {
					lid = append(lid, v)
				}
			}
			if a < 0 && b > 0 || a > 0 && b < 0 {
				c := v.Add(w.Sub(v).Scale(a / (a - b)))
				room, lid = append(room, c), append(lid, c)
			}
			a = b
		}
		if next := room[from:len(room):len(room)]; len(next) > 2 {
			if slices.Equal(next, f) {
				next, room = f, room[:from]
			}
			out = append(out, next)
		}
	}
	if len(lid) > 2 {
		mid := r3.Vec{}
		for _, v := range lid {
			mid = mid.Add(v.Scale(1 / float64(len(lid))))
		}
		u := n.Cross(r3.Vec{X: 1})
		if math.Abs(n.X) > 0.7 {
			u = n.Cross(r3.Vec{Y: 1})
		}
		w := n.Cross(u)
		var few [32]float64
		turns := few[:0]
		for _, v := range lid {
			turns = append(turns, math.Atan2(w.Dot(v.Sub(mid)), u.Dot(v.Sub(mid))))
		}
		for i := 1; i < len(lid); i++ {
			for j := i; j > 0 && turns[j] < turns[j-1]; j-- {
				turns[j], turns[j-1], lid[j], lid[j-1] = turns[j-1], turns[j], lid[j-1], lid[j]
			}
		}
		out = append(out, lid)
	}
	return out
}

func (p polytope) corners() []r3.Vec {
	out := make([]r3.Vec, 0, 2*len(p))
	for _, f := range p {
		for _, v := range f {
			if !slices.Contains(out, v) {
				out = append(out, v)
			}
		}
	}
	return out
}

// cellPlane says that some faces of one side, or of both, lie in lo ≤ normal·v ≤ hi.
type cellPlane struct {
	normal r3.Vec
	lo, hi float64
	on     [2]bool
	// split says that what lies there is one surface through and through, so each point there is on the one side of it or
	// on the other, for both operands alike.
	split bool
	// bend is how far the surface's unit normal there differs from this one at most, as the length of the difference.
	bend float64
	// turned says that facets facing the other way lie on this plane too, so no way leaves the set through it once at most.
	turned bool
	face   int
	facet  int
}

// sides is in how many of the pieces that cellsWithout cuts the cell into along this plane something is left.
func (p *cellPlane) sides(cell polytope, thick bool, slack float64) int {
	lo, hi := math.Inf(1), math.Inf(-1)
	for _, f := range cell {
		for _, v := range f {
			h := p.normal.Dot(v)
			lo, hi = min(lo, h), max(hi, h)
		}
	}
	// Rounding may move the corners that cutting along the planes between makes.
	lo, hi = lo-slack, hi+slack
	n := 0
	if hi > p.hi-slack {
		n++
	}
	if lo < p.lo+slack {
		n++
	}
	if thick && p.hi > p.lo && hi > p.lo-slack && lo < p.hi+slack {
		n++
	}
	return max(n, 1)
}

type cellState int8

const (
	cellUnknown cellState = iota
	cellIn
	cellOut
)

// cellReader answers for the cells of one list of planes whether a side's set holds them.
type cellReader struct {
	pair   [2]*cornerMesh
	mid    r3.Vec
	window polytope
	planes []cellPlane
	near   [2][]int
	// truth asks for points that lie clear of the facets' bounds, where the true operand answers as the held one does.
	truth bool
	slack float64
	room  float64
	known [2]map[[maxCellPlanes]int8]cellState
}

// state says whether the set holds the part of the window on the given sides of the planes. thin lists what the signs of
// split planes stand for: the side of the surface, not of its whole slab. Each such part must lead into the part past the
// slabs: some direction goes away from all its surfaces, and the way past their slabs is no longer than room.
func (c *cellReader) state(side int, signs []int8, thin []bool) cellState {
	if thin != nil {
		var room [maxCellPlanes]surfaceMove
		asks := room[:0]
		some := false
		for k, p := range c.planes {
			if p.on[side] {
				some = some || thin[k]
				asks = append(asks, surfaceMove{p.normal.Scale(float64(signs[k])), 1})
			}
		}
		if some {
			d, ok := moveDirection(asks, asks, math.Inf(1), nil)
			if !ok {
				return cellUnknown
			}
			for k, p := range c.planes {
				if !p.on[side] {
					continue
				}
				along := float64(signs[k])*p.normal.Dot(d) - p.bend - 4*cornerSlack
				if along <= 0 || thin[k] && (p.hi-p.lo)/along > c.room {
					return cellUnknown
				}
			}
		}
	}
	var key [maxCellPlanes]int8
	for k, p := range c.planes {
		if p.on[side] {
			key[k] = signs[k] + 2
			if signs[k] == 0 {
				return cellUnknown
			}
		}
	}
	if s, ok := c.known[side][key]; ok {
		return s
	}
	cell := c.window
	for k, p := range c.planes {
		if !p.on[side] || cell == nil {
			continue
		}
		if signs[k] > 0 {
			cell = cell.clip(p.normal.Scale(-1), -p.hi)
		} else {
			cell = cell.clip(p.normal, p.lo)
		}
	}
	s := c.ask(side, cell)
	if c.known[side] == nil {
		c.known[side] = map[[maxCellPlanes]int8]cellState{}
	}
	c.known[side][key] = s
	return s
}

func (c *cellReader) ask(side int, cell polytope) cellState {
	if cell == nil {
		return cellUnknown
	}
	corners := cell.corners()
	mid := r3.Vec{}
	for _, v := range corners {
		mid = mid.Add(v.Scale(1 / float64(len(corners))))
	}
	m := c.pair[side]
	tries := []r3.Vec{mid}
	if c.truth {
		for _, v := range corners[:min(len(corners), 12)] {
			tries = append(tries, mid.Add(v.Sub(mid).Scale(0.6)))
		}
	}
	for _, v := range tries {
		if m.spend(rimCornerWork + len(c.near[side])); m.err != nil {
			return cellUnknown
		}
		at := c.mid.Add(v)
		free := true
		if c.truth {
			for _, t := range c.near[side] {
				if !pointTriDistanceExceeds(at, TriCorners(m.bm, t), proofbound.AbsSumUpper(m.bm.FacetBound[t], c.slack)) {
					free = false
					break
				}
			}
		} else {
			// Rounding must not carry the point over a plane.
			for _, p := range c.planes {
				if h := p.normal.Dot(v); p.on[side] && h > p.lo-2*c.slack && h < p.hi+2*c.slack {
					free = false
					break
				}
			}
		}
		if !free {
			continue
		}
		without := m.op == OpUnion || m.op == OpCut && side == 1
		if inside, known := m.contains(at); known && inside != without {
			return cellIn
		} else if known {
			return cellOut
		}
	}
	return cellUnknown
}

const (
	maxCellPlanes = 20
	maxCells      = 4000
)

// cellsOf leaves out the cells for which skip rules out the first operand's signs, whose planes come first. It calls
// each for every cell the planes cut the window into, thick planes counting as cells too.
func cellsOf(window polytope, planes []cellPlane, thick bool, slack float64, skip func([]int8) bool, each func(polytope, []int8) bool) bool {
	return cellsWithout(window, planes, thick, slack, nil, skip, each)
}

// cellsWithout is cellsOf that leaves out the cells of a part of the window for which covered answers.
func cellsWithout(window polytope, planes []cellPlane, thick bool, slack float64, covered func(polytope) bool, skip func([]int8) bool, each func(polytope, []int8) bool) bool {
	signs := make([]int8, len(planes))
	first := 0
	for first < len(planes) && planes[first].on[0] {
		first++
	}
	count := 0
	var walk, deeper func(polytope, int) bool
	walk = func(cell polytope, k int) bool {
		if cell == nil {
			return true
		}
		if covered != nil && covered(cell) {
			// The most cells the part can have count, so that a reading of each stays within maxCells too.
			most := 1
			for _, p := range planes[k:] {
				if most *= p.sides(cell, thick, slack); most > maxCells {
					return deeper(cell, k)
				}
			}
			count += most
			return count <= maxCells
		}
		return deeper(cell, k)
	}
	deeper = func(cell polytope, k int) bool {
		if k == first && skip(signs) {
			return true
		}
		if k == len(planes) {
			count++
			return count <= maxCells && each(cell, signs)
		}
		p := planes[k]
		signs[k] = 1
		if !walk(cell.clip(p.normal.Scale(-1), -p.hi+slack), k+1) {
			return false
		}
		signs[k] = -1
		if !walk(cell.clip(p.normal, p.lo+slack), k+1) {
			return false
		}
		signs[k] = 0
		if thick && p.hi > p.lo {
			if in := cell.clip(p.normal, p.hi+slack); in != nil {
				return walk(in.clip(p.normal.Scale(-1), -p.lo+slack), k+1)
			}
		}
		return true
	}
	return walk(window, 0)
}

type cellAsk struct {
	normal r3.Vec
	room   float64
}

func fitsAll(asks []cellAsk, u r3.Vec) bool {
	for _, a := range asks {
		if a.normal.Dot(u) > a.room {
			return false
		}
	}
	return true
}

// shortestShift finds the shortest u with normal·u ≤ room for every ask, and bounds its length.
func shortestShift(m *cornerMesh, asks []cellAsk, most, slack float64) (float64, r3.Vec) {
	if fitsAll(asks, r3.Vec{}) {
		return 0, r3.Vec{}
	}
	for _, a := range asks {
		if -a.room > most {
			return math.Inf(1), r3.Vec{}
		}
	}
	if m.spend(len(asks) * len(asks) * len(asks)); m.err != nil {
		return math.Inf(1), r3.Vec{}
	}
	best, way := most, r3.Vec{}
	found := false
	try := func(u r3.Vec) {
		if l := u.Len(); l < best && fitsAll(asks, u) {
			best, way, found = l, u, true
		}
	}
	const over = 1 + 0x1p-20
	for i, a := range asks {
		ra := a.room - slack
		if ra < 0 {
			try(a.normal.Scale(ra * over))
		}
		for j := i + 1; j < len(asks); j++ {
			b := asks[j]
			rb := b.room - slack
			w := b.normal.Sub(a.normal.Scale(a.normal.Dot(b.normal)))
			if sq := w.Dot(w); sq > 1e-16 {
				try(a.normal.Scale(ra).Add(w.Scale((rb - ra*a.normal.Dot(b.normal)) / sq)))
			}
			for k := j + 1; k < len(asks); k++ {
				c := asks[k]
				rc := c.room - slack
				if det := a.normal.Dot(b.normal.Cross(c.normal)); math.Abs(det) > 1e-9 {
					try(b.normal.Cross(c.normal).Scale(ra).Add(c.normal.Cross(a.normal).Scale(rb)).Add(a.normal.Cross(b.normal).Scale(rc)).Scale(1 / det))
				}
			}
		}
	}
	if !found {
		return math.Inf(1), way
	}
	return proofbound.AbsSumUpper(best, slack), way
}

func sameTrue(s, t TrueSurface) bool {
	if s.same(t) {
		return true
	}
	return s.Screw != nil && t.Screw != nil && s.Screw.Delta == 0 && s.Delta == 0 && t.Delta == 0 && *s.Screw == *t.Screw
}

// emptyCell proves that no point lies strictly on the given sides of the planes, each the exact plane of a held facet:
// some of the outward normals, weighed by amounts of one sign, cancel, and their heights do not leave room.
func emptyCell(pair [2]*cornerMesh, planes []cellPlane, signs []int8) bool {
	type exact struct {
		n proof.DyV3
		h proof.Dyadic // heights are negated for the side below
		f r3.Vec
	}
	var list []exact
	for k, p := range planes {
		if signs[k] == 0 || p.hi > p.lo {
			continue
		}
		t := TriCorners(pair[p.face].bm, p.facet)
		a := proof.DyVec(t[0])
		n := proof.DvCross(proof.DvSub(proof.DyVec(t[1]), a), proof.DvSub(proof.DyVec(t[2]), a))
		if signs[k] < 0 {
			n = proof.DvSub(proof.DyVec(r3.Vec{}), n)
		}
		list = append(list, exact{n, proof.DvDot(n, a), p.normal.Scale(float64(signs[k]))})
	}
	if pair[0].spend(rimCornerWork * len(list) * len(list) * len(list) * len(list)); pair[0].err != nil {
		return false
	}
	// Strictly inside, n·x > h for all. With weights w ≥ 0, not all 0, and Σ w·n = 0 that needs Σ w·h < 0.
	proves := func(w []proof.Dyadic, of []exact) bool {
		sum, some := proof.Dyadic{}, false
		at := [3]proof.Dyadic{}
		for i, x := range of {
			if w[i].Sign() < 0 {
				return false
			}
			some = some || w[i].Sign() > 0
			sum = proof.DyAdd(sum, proof.DyMul(w[i], x.h))
			for c := range 3 {
				at[c] = proof.DyAdd(at[c], proof.DyMul(w[i], x.n[c]))
			}
		}
		return some && sum.Sign() >= 0 && at[0].Sign() == 0 && at[1].Sign() == 0 && at[2].Sign() == 0
	}
	neg := func(d proof.Dyadic) proof.Dyadic { return proof.DySubScalar(proof.Dyadic{}, d) }
	flip := func(w []proof.Dyadic) []proof.Dyadic {
		for _, d := range w {
			if d.Sign() > 0 {
				return w
			}
		}
		for i := range w {
			w[i] = neg(w[i])
		}
		return w
	}
	const near = 1e-9
	for i, a := range list {
		for j := i + 1; j < len(list); j++ {
			b := list[j]
			ab := a.f.Cross(b.f)
			for k := j + 1; k < len(list); k++ {
				c := list[k]
				det := ab.Dot(c.f)
				if math.Abs(det) < near {
					// Three planes along one line: weigh by the cross products along the line's largest part.
					x := proof.DvCross(b.n, c.n)
					y := proof.DvCross(c.n, a.n)
					z := proof.DvCross(a.n, b.n)
					big := 0
					if v := ab; math.Abs(v.Y) > math.Abs(v.X) && math.Abs(v.Y) >= math.Abs(v.Z) {
						big = 1
					} else if math.Abs(v.Z) > math.Abs(v.X) {
						big = 2
					}
					if proves(flip([]proof.Dyadic{x[big], y[big], z[big]}), []exact{a, b, c}) {
						return true
					}
				}
				for l := k + 1; l < len(list); l++ {
					d := list[l]
					// d.n·det + ... = 0 for the weights below.
					wa, wb, wc := -d.f.Dot(b.f.Cross(c.f)), -a.f.Dot(d.f.Cross(c.f)), -a.f.Dot(b.f.Cross(d.f))
					s := math.Copysign(1, det)
					if s*wa < -near || s*wb < -near || s*wc < -near {
						continue
					}
					w := flip([]proof.Dyadic{neg(proof.DvDot(d.n, proof.DvCross(b.n, c.n))), neg(proof.DvDot(a.n, proof.DvCross(d.n, c.n))),
						neg(proof.DvDot(a.n, proof.DvCross(b.n, d.n))), proof.DvDot(a.n, proof.DvCross(b.n, c.n))})
					if proves(w, []exact{a, b, c, d}) {
						return true
					}
				}
			}
		}
	}
	return false
}

// sheetNormal returns the unit normal n of the exact plane, cylinder or cone at mid, read from the surface itself, and how
// far its unit normal differs from n at most anywhere in the box of half length half along e and wide across it. The
// surface is F = 0 with |∇F| = 1, and ∇F differs from n by at most turn all over the box, on the surface or off it. A way
// along a unit d with n·d > turn therefore meets the surface once at most, whatever facets hold it. For a cylinder
// F = ρ − Radius, and for a cone F = a·(ρ − Rho1) + b·(z − Z1). Both gradients change only with the direction from the axis,
// by at most the way across the axis over the least ρ. It reports false where the box comes near the axis, and so near an
// apex, or where no one exact surface holds the face.
func sheetNormal(s TrueSurface, mid, e r3.Vec, half, wide float64) (r3.Vec, float64, bool) {
	var origin, axis r3.Vec
	along, steep := 0.0, 1.0
	switch {
	case s.Delta != 0:
		return r3.Vec{}, 0, false
	case s.Plane != nil && s.Plane.delta == 0:
		n, ok := s.Plane.normal()
		return n, 0, ok
	case s.Cylinder != nil && s.Cylinder.Delta == 0:
		origin, axis = s.Cylinder.Origin, s.Cylinder.Axis
	case s.Screw != nil && s.Screw.Delta == 0 && s.Screw.Pitch == 0:
		origin, axis = s.Screw.Origin, s.Screw.Axis
		dr, dz := s.Screw.Rho2-s.Screw.Rho1, s.Screw.Z2-s.Screw.Z1
		length := math.Hypot(dr, dz)
		if !(length > 0) {
			return r3.Vec{}, 0, false
		}
		steep, along = -dz/length, dr/length
	default:
		return r3.Vec{}, 0, false
	}
	w, ok := axis.Normalize()
	from := mid.Sub(origin)
	away := from.Sub(w.Scale(from.Dot(w)))
	rho := away.Len()
	slack := 16 * cornerSlack * (largestCoordinate(mid) + largestCoordinate(origin))
	across := proofbound.AbsSumUpper(half*e.Cross(w).Len(), 1.5*wide, wide*e.Cross(w).Len(), slack)
	least := rho - across
	if !ok || !(least > across) {
		return r3.Vec{}, 0, false
	}
	return away.Scale(steep / rho).Add(w.Scale(along)), proofbound.DivUpper(across, least), true
}

// sheetSlab bounds normal·v over the points mid+v of the exact surface s in the box of this half length and half width,
// for normal its unit normal at mid or the opposite.
func sheetSlab(s TrueSurface, mid, normal r3.Vec, length, across float64) (lo, hi float64, ok bool) {
	near, ok := s.near(mid)
	if !ok {
		return 0, 0, false
	}
	reach := proofbound.UpRound(math.Hypot(length, math.Sqrt2*across) * (1 + cornerSlack))
	at, ok := near(r3.Vec{}, reach)
	if !ok {
		return 0, 0, false
	}
	if at.normal.Dot(normal) < 0 {
		at.normal, at.height = at.normal.Scale(-1), -at.height
	}
	half := proofbound.AbsSumUpper(at.half, proofbound.ProductUpper(normal.Sub(at.normal).Len(), reach))
	return at.height - half, at.height + half, true
}

func side01(on [2]bool) int {
	if on[0] {
		return 0
	}
	return 1
}

// cellBound bounds how far apart the held and the true boundary lie within around of the segment, for any shape of the two
// sets there. The planes of the faces cut the window into cells no boundary passes through. Every cell that may hold a point
// of what the sets share is shifted as a whole into one that both sets are proven to hold, held and true.
func cellBound(pair [2]*cornerMesh, s [2]r3.Vec, around, room float64) float64 {
	return cellReading(pair, s, around, room, false)
}

// cellReading is cellBound. Where exists is set it reports only whether there is a bound: a finite answer then says that
// cellBound has one, and may be the smaller. It leaves out whole groups of cells that one shift takes along.
func cellReading(pair [2]*cornerMesh, s [2]r3.Vec, around, room float64, exists bool) float64 {
	mid := s[0].Add(s[1]).Scale(0.5)
	e, ok := s[1].Sub(s[0]).Normalize()
	if !ok {
		return math.Inf(1)
	}
	u := e.Cross(r3.Vec{X: 1})
	if math.Abs(e.X) > 0.7 {
		u = e.Cross(r3.Vec{Y: 1})
	}
	u, _ = u.Normalize()
	axes := [3]r3.Vec{e, u, e.Cross(u)}
	half := s[1].Sub(s[0]).Len() / 2
	wide := proofbound.AbsSumUpper(around, room)
	size := largestCoordinate(mid) + half + 2*wide
	slack := 8 * cornerSlack * size
	small := boxAround(axes, [3]float64{half + around + slack, around + slack, around + slack})
	big := boxAround(axes, [3]float64{half + wide + 2*slack, wide + 2*slack, wide + 2*slack})

	var near [2][]int
	var faces, held []cellPlane
	// heldCut holds a facet's points in the window, and trueCut also every point of it that one of its true points in the
	// window can stand for, which lies farther off by up to the facet's own bound.
	type part struct {
		plane, side, facet int
		heldCut, trueCut   []r3.Vec
	}
	var parts []part
	box := wide + 4*slack
	for k, m := range pair {
		near[k] = m.nearSegment(s, 1.8*wide+8*slack)
		if len(near[k]) == 0 {
			return 0
		}
		// Each facet is held against every plane.
		if m.spend(maxCellPlanes * len(near[k])); m.err != nil {
			return math.Inf(1)
		}
		index := map[int]int{}
		for _, f := range near[k] {
			n := m.unitNormal(f)
			if n == (r3.Vec{}) {
				return math.Inf(1)
			}
			tri := TriCorners(m.bm, f)
			for c := range tri {
				tri[c] = tri[c].Sub(mid)
			}
			i, ok := index[m.bm.trueFace(f)]
			if !ok {
				if len(faces) == maxCellPlanes {
					return math.Inf(1)
				}
				i = len(faces)
				index[m.bm.trueFace(f)] = i
				p := cellPlane{normal: n, lo: math.Inf(1), hi: math.Inf(-1), face: m.bm.trueFace(f), facet: f}
				// A moved operand's surfaces are those of the moved solid, and the bounds here count from the unmoved one.
				if m.bm.DecidedBound == nil {
					if sheet, turn, ok := sheetNormal(m.surfaceOf(f), mid, e, half, wide+2*slack); ok {
						p.normal, p.bend, p.split = sheet.Scale(math.Copysign(1, sheet.Dot(n))), turn, true
					}
				}
				p.on[k] = true
				faces = append(faces, p)
			}
			pad := box + m.bm.FacetBound[f]
			parts = append(parts, part{i, k, f, clipAlong(tri, e, half+box, box), clipAlong(tri, e, half+pad, pad)})
		}
	}
	// The held facets: those that lie exactly on one plane count as one, of either operand. The others of a face make one
	// thick plane, except where the other operand has a face on the same surface: there a sliver may lie between the two.
	shared := make([]bool, len(faces))
	for i := range faces {
		for j := range faces {
			if faces[i].on[0] && faces[j].on[1] && sameTrue(pair[0].surfaceOf(faces[i].facet), pair[1].surfaceOf(faces[j].facet)) {
				shared[i], shared[j] = true, true
			}
		}
	}
	thick := map[int]int{}
	for _, p := range parts {
		if len(p.heldCut) == 0 {
			continue
		}
		corners := TriCorners(pair[p.side].bm, p.facet)
		n := pair[p.side].unitNormal(p.facet)
		on := -1
		for j := range held {
			q := &held[j]
			if q.hi > q.lo && (!q.on[p.side] || q.normal.Dot(n) < 0) {
				continue
			}
			t := TriCorners(pair[q.face].bm, q.facet)
			if proof.OrientSign(t[0], t[1], t[2], corners[0]) == 0 && proof.OrientSign(t[0], t[1], t[2], corners[1]) == 0 &&
				proof.OrientSign(t[0], t[1], t[2], corners[2]) == 0 {
				on, q.turned = j, q.turned || q.normal.Dot(n) < 0
				break
			}
		}
		j, first := thick[p.plane]
		// The facets of a face point the same way, so on a way along their normals the set is left once at most. A point in
		// their slab is then in the set only if the part under the slab is.
		if on < 0 && first && !held[j].turned && held[j].on == [2]bool{p.side == 0, p.side == 1} && held[j].normal.Dot(n) > 0.9 {
			q := &held[j]
			lo, hi := q.lo, q.hi
			for _, v := range p.heldCut {
				h := q.normal.Dot(v)
				lo, hi = min(lo, h-slack), max(hi, h+slack)
			}
			if !shared[p.plane] || hi-lo <= 16*slack {
				q.lo, q.hi, on, q.split = lo, hi, j, true
				q.bend = max(q.bend, proofbound.AbsSumUpper(q.normal.Sub(n).Len(), cornerSlack))
			}
		}
		if on < 0 {
			if len(held) == maxCellPlanes {
				return math.Inf(1)
			}
			h := n.Dot(corners[0].Sub(mid))
			held = append(held, cellPlane{normal: n, lo: h, hi: h, face: p.side, facet: p.facet})
			on = len(held) - 1
			if !first {
				thick[p.plane] = on
			}
		}
		held[on].on[p.side] = true
	}
	// enclose widens q to hold the facet and its true piece in the window. A true point lies within the facet's bound of
	// one of the facet's, and within its slab of the facet's plane, so along q's normal it is off by no more than the slab
	// and the bound's share across the facet's own normal.
	enclose := func(q *cellPlane, p part) {
		m := pair[p.side]
		n := m.unitNormal(p.facet)
		off := m.bm.FacetBound[p.facet]
		tilt := q.normal.Sub(n.Scale(q.normal.Dot(n))).Len()
		by := proofbound.AbsSumUpper(min(off, proofbound.AbsSumUpper(m.bm.Slab(p.facet), proofbound.ProductUpper(off, tilt))), 2*slack)
		for _, v := range p.trueCut {
			h := q.normal.Dot(v)
			q.lo, q.hi = min(q.lo, h-by), max(q.hi, h+by)
		}
	}
	for _, p := range parts {
		enclose(&faces[p.plane], p)
	}
	// A face none of whose points can lie in the window is no face there.
	keep := make([]int, len(faces))
	some := faces[:0:0]
	for i, q := range faces {
		keep[i] = -1
		if q.lo <= q.hi {
			keep[i] = len(some)
			some = append(some, q)
		}
	}
	faces = some
	// The true faces. A face on an exact surface has one sheet (sheetNormal), so a point in its slab is on the one side of
	// it or on the other. Two faces on one surface are one plane. The surface itself says where that lies, however coarsely
	// either mesh holds it. A goal must be clear of both faces' held facets too.
	truth := slices.Clone(faces)
	gone := map[int]bool{}
	for i := range truth {
		for j := range truth {
			if gone[i] || gone[j] || !faces[i].on[0] || !faces[j].on[1] || !truth[i].split || !truth[j].split ||
				!sameTrue(pair[0].surfaceOf(truth[i].facet), pair[1].surfaceOf(truth[j].facet)) {
				continue
			}
			for _, p := range parts {
				if keep[p.plane] == j {
					enclose(&truth[i], p)
				}
			}
			if lo, hi, ok := sheetSlab(pair[0].surfaceOf(truth[i].facet), mid, truth[i].normal, half+wide+2*slack, wide+2*slack); ok {
				truth[i].lo, truth[i].hi = max(truth[i].lo, lo-slack), min(truth[i].hi, hi+slack)
				faces[i].lo, faces[i].hi = truth[i].lo, truth[i].hi
				for _, p := range parts {
					if k := keep[p.plane]; k == i || k == j {
						for _, v := range p.heldCut {
							h := truth[i].normal.Dot(v)
							faces[i].lo, faces[i].hi = min(faces[i].lo, h-slack), max(faces[i].hi, h+slack)
						}
					}
				}
			} else {
				faces[i].lo, faces[i].hi = truth[i].lo, truth[i].hi
			}
			truth[i].on = [2]bool{true, true}
			gone[j] = true
		}
	}
	for i := range faces {
		faces[i].on = truth[i].on
	}
	drop := func(planes []cellPlane) []cellPlane {
		var kept []cellPlane
		for i, p := range planes {
			if !gone[i] {
				kept = append(kept, p)
			}
		}
		slices.SortStableFunc(kept, func(a, b cellPlane) int { return side01(a.on) - side01(b.on) })
		return kept
	}
	faces, truth = drop(faces), drop(truth)
	// The cells both sets are proven to hold.
	goal := cellReader{pair: pair, mid: mid, window: big, planes: faces, near: near, truth: true, slack: slack}
	var goals [][]cellAsk
	if !cellsOf(big, faces, false, 0, func(signs []int8) bool { return goal.state(0, signs, nil) != cellIn }, func(_ polytope, signs []int8) bool {
		if pair[0].spend(rimCornerWork); pair[0].err != nil || pair[1].err != nil {
			return false
		}
		if goal.state(0, signs, nil) != cellIn || goal.state(1, signs, nil) != cellIn {
			return true
		}
		var asks []cellAsk
		for k, p := range faces {
			if signs[k] > 0 {
				asks = append(asks, cellAsk{p.normal.Scale(-1), -p.hi})
			} else {
				asks = append(asks, cellAsk{p.normal, p.lo})
			}
		}
		goals = append(goals, asks)
		return true
	}) {
		return math.Inf(1)
	}
	// The first operand's planes come first.
	for _, planes := range [2][]cellPlane{held, truth} {
		slices.SortStableFunc(planes, func(a, b cellPlane) int { return side01(a.on) - side01(b.on) })
	}
	var last []r3.Vec
	worst, stop := 0.0, false
	group := cellGroup{pair: pair, faces: faces, goals: goals, room: room, slack: slack}
	if exists {
		group.shift(small)
	}
	for way, planes := range [2][]cellPlane{held, truth} {
		from := cellReader{pair: pair, mid: mid, window: big, planes: planes, near: near, truth: way == 1, slack: slack, room: room}
		thin := make([]bool, len(planes))
		// may reports whether the first sides sets can hold a point with these signs. One beside a surface is on one side of it.
		may := func(signs []int8, sides int) bool {
			for k, s := range signs {
				thin[k] = s == 0 && planes[k].split
			}
			var both func(int) bool
			both = func(k int) bool {
				for ; k < len(planes); k++ {
					if thin[k] && (sides == 2 || planes[k].on[0]) {
						signs[k] = 1
						yes := both(k + 1)
						signs[k] = -1
						yes = yes || both(k+1)
						signs[k] = 0
						return yes
					}
				}
				return from.state(0, signs, thin) != cellOut && (sides < 2 || from.state(1, signs, thin) != cellOut)
			}
			return both(0)
		}
		var covered func(polytope) bool
		if exists {
			covered = group.covers
		}
		done := cellsWithout(small, planes, true, slack, covered, func(signs []int8) bool { return !may(signs, 1) }, func(cell polytope, signs []int8) bool {
			if pair[0].spend(rimCornerWork + len(goals)*len(faces)); pair[0].err != nil || pair[1].err != nil {
				return false
			}
			if !may(signs, 2) {
				return true
			}
			if exists && group.shift(cell) {
				return true
			}
			corners := cell.corners()
			best := math.Inf(1)
			var asked [maxCellPlanes]cellAsk
			for _, g := range goals {
				asks := asked[:len(g)]
				for i, a := range g {
					top := math.Inf(-1)
					for _, v := range corners {
						top = max(top, a.normal.Dot(v))
					}
					asks[i] = cellAsk{a.normal, a.room - top}
				}
				for _, u := range last {
					if l := u.Len(); l <= worst && fitsAll(asks, u) {
						best = l
						break
					}
				}
				if best <= worst {
					break
				}
				l, u := shortestShift(pair[0], asks, room, slack)
				if l < best {
					best = l
					if len(last) < 6 && u != (r3.Vec{}) {
						last = append(last, u)
					}
				}
				if best <= worst {
					break
				}
			}
			if best > worst && way == 0 {
				// Rounding may leave a sliver of a cell that has no point at all.
				thin := math.Inf(1)
				for _, p := range planes {
					lo, hi := math.Inf(1), math.Inf(-1)
					for _, v := range corners {
						h := p.normal.Dot(v)
						lo, hi = min(lo, h), max(hi, h)
					}
					thin = min(thin, hi-lo)
				}
				if thin <= 256*slack && emptyCell(pair, planes, signs) {
					return true
				}
			}
			if best > worst {
				worst = best
				if math.IsInf(best, 1) {
					stop = true
					return false
				}
			}
			return true
		})
		if stop || !done {
			return math.Inf(1)
		}
	}
	return proofbound.AbsSumUpper(worst, slack)
}

// cellGroup finds shifts that take a convex part of the window into a cell both sets are proven to hold, and tries each on
// the parts after it.
type cellGroup struct {
	pair  [2]*cornerMesh
	faces []cellPlane
	goals [][]cellAsk
	known []cellShift
	room  float64
	slack float64
}

// cellShift is a shift and, for each face, how high and how low the part may reach before it.
type cellShift struct{ lo, hi [maxCellPlanes]float64 }

// covers reports that a known shift takes the whole part along. It asks for more room than rounding needs, so
// shortestShift finds a shift for every smaller part of it too.
func (g *cellGroup) covers(cell polytope) bool {
	if len(g.known) == 0 {
		return false
	}
	var low, high [maxCellPlanes]float64
	for k, p := range g.faces {
		lo, hi := math.Inf(1), math.Inf(-1)
		for _, f := range cell {
			for _, v := range f {
				h := p.normal.Dot(v)
				lo, hi = min(lo, h), max(hi, h)
			}
		}
		low[k], high[k] = lo, hi
	}
next:
	for i := len(g.known) - 1; i >= 0; i-- {
		by := &g.known[i]
		for k := range g.faces {
			if low[k] < by.lo[k] || high[k] > by.hi[k] {
				continue next
			}
		}
		return true
	}
	return false
}

// shift looks for a shift for the part, and remembers it.
func (g *cellGroup) shift(cell polytope) bool {
	corners := cell.corners()
	var room [maxCellPlanes]cellAsk
	for _, goal := range g.goals {
		asks := room[:len(goal)]
		for i, a := range goal {
			top := math.Inf(-1)
			for _, v := range corners {
				top = max(top, a.normal.Dot(v))
			}
			asks[i] = cellAsk{a.normal, a.room - top - 4*g.slack}
		}
		l, u := shortestShift(g.pair[0], asks, g.room-4*g.slack, g.slack)
		if math.IsInf(l, 1) {
			continue
		}
		by := cellShift{}
		for k, a := range goal {
			h := g.faces[k].normal.Dot(u)
			if a.normal.Dot(g.faces[k].normal) > 0 {
				by.lo[k], by.hi[k] = math.Inf(-1), a.room-h-4*g.slack
			} else {
				by.lo[k], by.hi[k] = -a.room-h+4*g.slack, math.Inf(1)
			}
		}
		g.known = append(g.known, by)
		return true
	}
	return false
}
