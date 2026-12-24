package meshbool

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

const (
	// maxMeetPlaces bounds the places meetBound follows from a corner.
	maxMeetPlaces = 256
	// maxMeetSteps bounds the balls trueReach shrinks and divides. The bound it has reached by then holds.
	maxMeetSteps = 1024
	// maxMeetMisses is how many corners of a body may fail meetBound, or get a bound too large to use (vagueCorner), before
	// it is no longer asked. One failure already leaves the body undecided, so further tries only cost time.
	maxMeetMisses = 32
	// minMeetDet is the least volume the normals of three facets may span for floats to place the point their planes share.
	minMeetDet = 0x1p-24
	// minCrossing is the least sine at which the faces of a crease must leave a wall for alongWall.
	minCrossing = 0x1p-6
)

// meetPlace holds every point where the true piece of one held crease edge can meet the true piece of one facet of the
// other operand: the points within radius of the segment a-b, all relative to the corner.
type meetPlace struct {
	a, b   r3.Vec
	radius float64
	// side is the operand the crease belongs to, facets the crease's two facets and the other operand's one.
	side   int
	facets [3]int
	verts  [2]int
	// along marks a crease that runs along the facet, and off is then how far the true rim runs from the held crease
	// (alongWall, flush, flushRims), 0 where one curve holds both. beside marks the reading of alongWall.
	along, beside bool
	off           float64
	// tube is how far the true crease lies from the line of a and b.
	tube float64
}

func (l meetPlace) reach() float64 {
	return proofbound.AbsSumUpper(max(l.a.Len(), l.b.Len()), l.radius)
}

// meetReading selects the bounds a place is read with: those of the solid the result states, or those that also charge
// the move the gap tolerance gave an operand.
type meetReading struct {
	slab  func(*BoolMesh, int) float64
	facet func(*BoolMesh, int) float64
	vert  func(*BoolMesh, int) float64
}

var (
	decidedReading = meetReading{(*BoolMesh).decidedSlab, (*BoolMesh).decidedFacetBound, (*BoolMesh).decidedVertexBound}
	chargedReading = meetReading{(*BoolMesh).Slab, func(m *BoolMesh, f int) float64 { return m.FacetBound[f] },
		func(m *BoolMesh, v int) float64 { return m.VertexBound[v] }}
)

func (bm *BoolMesh) decidedSlab(f int) float64 { return min(bm.Slab(f), bm.decidedFacetBound(f)) }

// meetBound bounds the corner at p by the places where the creases around it, the edges between two faces of one
// operand, can meet the other operand (agent-docs/faceted-vertex-bounds-design.md §3.2.1, "Places"). It takes any number
// of faces and creases, and a crease that runs along the other operand.
//
// Take the held faces to the true ones along straight ways. All the while a crease edge stays within its ends' bound of
// the held edge and within the slabs of its two facets, and a facet of the other operand within its slab and its bound.
// So a point where a crease meets the other operand is always in some place. It moves without a jump, also where it
// passes from one crease to the next, so the one that starts at p stays in the places that hang together with p, or
// meets another there and both vanish. At the end it also lies on the true surfaces, so trueReach leaves out the parts
// of the places those surfaces do not pass through.
func meetBound(pair [2]*cornerMesh, p *rimPoint) (cornerBound, bool) {
	set, ok := joinedPlaces(pair, p)
	if !ok {
		return cornerBound{}, false
	}
	joined, off, away := set.places, set.off, set.away
	if set.through {
		away = 0
	}
	if len(joined) == 0 {
		return cornerBound{max(off, away), max(off, away)}, set.along
	}
	slack := 4 * cornerSlack * largestCoordinate(p.at)
	bound := cornerBound{decided: max(away, proofbound.AbsSumUpper(trueReach(pair, joined, p, false), off))}
	bound.rim = bound.decided
	if pair[0].bm.DecidedBound != nil || pair[1].bm.DecidedBound != nil {
		var charged []meetPlace
		for _, l := range joined {
			if pointSegDist3(r3.Vec{}, l.a, l.b) > slack+4*cornerSlack*(l.a.Len()+l.b.Len()) {
				continue
			}
			if c, ok := meetPlaceOf(pair, l.side, l.facets, l.verts, p.at, chargedReading); ok {
				charged = append(charged, c)
			}
		}
		bound.rim = max(bound.rim, trueReach(pair, charged, p, true))
	}
	return bound, pair[0].err == nil && pair[1].err == nil && !proofbound.IsNonFinite(bound.rim)
}

// trueCorner returns a ball that holds the true corner of p, its center relative to p. It has none where the corner may run
// along a crease, where the gap tolerance moved an operand, or where the places leave no point.
func trueCorner(pair [2]*cornerMesh, p *rimPoint) (r3.Vec, float64, bool) {
	if pair[0].bm.DecidedBound != nil || pair[1].bm.DecidedBound != nil {
		return r3.Vec{}, 0, false
	}
	set, ok := joinedPlaces(pair, p)
	if !ok || set.along || len(set.places) == 0 {
		return r3.Vec{}, 0, false
	}
	// The places ownParts read keep the parts it left. The search over the others cannot stop theirs short.
	places := set.places
	var own []meetBall
	if p.own != nil {
		own = p.own.left
		places = make([]meetPlace, 0, len(set.places))
		for _, l := range set.places {
			if !slices.Contains(p.own.keys, placeKey{l.side, l.facets}) {
				places = append(places, l)
			}
		}
	}
	left, _ := trueParts(pair, places, p, false, func(b meetBall) float64 { return b.radius }, p.pinned)
	left = append(left, own...)
	if len(left) == 0 {
		return r3.Vec{}, 0, false
	}
	largest := 0
	for i, b := range left {
		if b.radius > left[largest].radius {
			largest = i
		}
	}
	left[0], left[largest] = left[largest], left[0]
	radius := 0.0
	for _, b := range left {
		radius = max(radius, proofbound.AbsSumUpper(b.center.Sub(left[0].center).Len()*(1+cornerSlack), b.radius))
	}
	return left[0].center, radius, pair[0].err == nil && pair[1].err == nil
}

// ownRead is what ownParts found: the places it read and the parts it left of them.
type ownRead struct {
	keys []placeKey
	left []meetBall
}

// ownParts returns the parts trueParts leaves of the places of the facets that meet at p alone, and remembers them for
// trueCorner, whose ball holds them. It is empty where trueCorner has no answer.
func ownParts(pair [2]*cornerMesh, segs []rimSegment, p *rimPoint) []meetBall {
	if p.own != nil {
		return p.own.left
	}
	p.own = &ownRead{}
	if pair[0].bm.DecidedBound != nil || pair[1].bm.DecidedBound != nil {
		return nil
	}
	var facets [2][]int
	for _, s := range p.segs {
		for k, f := range segs[s].facet {
			if !slices.Contains(facets[k], f) {
				facets[k] = append(facets[k], f)
			}
		}
	}
	var places []meetPlace
	var keys []placeKey
	for side, m := range pair {
		for _, f := range facets[side] {
			for _, edge := range m.creaseEdges(f) {
				if !slices.Contains(facets[side], edge.facets[1]) {
					continue
				}
				for _, z := range facets[1-side] {
					key := placeKey{side, [3]int{edge.facets[0], edge.facets[1], z}}
					l, ok := readPlace(pair, key, edge.verts, p.at)
					if ok && l.along {
						return nil
					}
					if ok {
						places, keys = append(places, l), append(keys, key)
					}
				}
			}
		}
	}
	left, _ := trueParts(pair, places, p, false, func(b meetBall) float64 { return b.radius }, p.pinned)
	p.own = &ownRead{keys, left}
	return left
}

// pinned reports that b is small enough to stand for one point beside the bounds of the segments at p.
func (p *rimPoint) pinned(b meetBall) bool { return b.radius <= p.rim*0x1p-10 }

// placeSet is what joinedPlaces found around a corner.
type placeSet struct {
	places []meetPlace
	// off is how far from a crease the rim may run where it runs along one, as along reports.
	off   float64
	along bool
	// away adds the way from the corner to each such crease. It counts where the corner lies on none of them (through), for
	// the true corner may then have moved on to one.
	away    float64
	through bool
}

// joinedPlaces lists the places that hang together with p. It reports false where it cannot tell.
//
// The rim keeps to a crease that runs beside a wall (alongWall), but that says nothing about where along the crease it
// leaves it. Where the exact surfaces meet in single points there, the corner is one of them, and the crease has places
// like any other. Where they share a line there is no such point, and off is all there is to state.
func joinedPlaces(pair [2]*cornerMesh, p *rimPoint) (placeSet, bool) {
	if p.joined == nil {
		set, ok := readJoined(pair, p)
		p.joined = &joinedSet{set, ok}
	}
	return p.joined.set, p.joined.ok
}

type joinedSet struct {
	set placeSet
	ok  bool
}

// readJoined is joinedPlaces read afresh.
func readJoined(pair [2]*cornerMesh, p *rimPoint) (placeSet, bool) {
	if pair[0].reads == nil {
		pair[0].reads = &placeReads{number: [2]map[int]int{{}, {}}, seen: map[placeKey]struct{}{}}
	}
	reads := pair[0].reads
	reads.reset()
	set, beside, ok := followPlaces(pair, p, false, reads)
	if !ok || len(beside) == 0 || !pinnedParts(pair, beside, p) {
		return set, ok
	}
	if full, _, ok := followPlaces(pair, p, true, reads); ok && pinnedParts(pair, full.places, p) {
		return full, true
	}
	return set, true
}

// pinnedParts reports that the exact surfaces leave single points of places, at least one.
func pinnedParts(pair [2]*cornerMesh, places []meetPlace, p *rimPoint) bool {
	read := func(places []meetPlace) ([]meetBall, bool) {
		return trueParts(pair, places, p, false, func(b meetBall) float64 { return b.radius }, p.pinned)
	}
	if len(places) > 1 {
		// A place whose surfaces share a line has no points of its own, whatever the others leave, and one tells that soon.
		if _, done := read(places[:1]); !done {
			return false
		}
	}
	left, done := read(places)
	return done && len(left) > 0
}

// placeKey names a place by the operand its crease belongs to and its facets (meetPlace).
type placeKey struct {
	side   int
	facets [3]int
}

// creaseEdge is a crease edge verts between two facets.
type creaseEdge struct{ facets, verts [2]int }

// edgeReads is a crease edge with what readPlace found for each facet of the other operand, by its number in placeReads: 0
// where it was not read, -1 for no place, and else one more than the index of the place.
type edgeReads struct {
	creaseEdge
	places []int
}

// placeReads remembers what was read around one corner. A place depends on the corner and its facets alone, and followPlaces
// comes by the same facets from every place it follows. The next corner takes over the storage.
type placeReads struct {
	// number counts the facets of each operand in the order they were met, and edges lists the crease edges of each.
	number [2]map[int]int
	edges  [2][][]edgeReads
	places []meetPlace
	// facets, numbers, found and seen are the working space of followPlaces.
	facets, numbers [2][]int
	found           []int
	seen            map[placeKey]struct{}
}

// reset forgets the last corner.
func (r *placeReads) reset() {
	for side := range r.number {
		clear(r.number[side])
		r.edges[side] = r.edges[side][:0]
	}
	r.places = r.places[:0]
}

// extend returns s one longer. The new element is what the storage held there, for its own storage to be used again.
func extend[T any](s []T) []T {
	if len(s) < cap(s) {
		return s[:len(s)+1]
	}
	var none T
	return append(s, none)
}

// numbered appends the number of each facet of operand side to out.
func (r *placeReads) numbered(m *cornerMesh, side int, facets, out []int) []int {
	for _, f := range facets {
		n, ok := r.number[side][f]
		if !ok {
			n = len(r.number[side])
			r.number[side][f] = n
			r.edges[side] = extend(r.edges[side])
			edges := r.edges[side][n][:0]
			for _, e := range m.creaseEdges(f) {
				edges = extend(edges)
				last := &edges[len(edges)-1]
				last.creaseEdge, last.places = e, last.places[:0]
			}
			r.edges[side][n] = edges
		}
		out = append(out, n)
	}
	return out
}

// creaseEdges lists the crease edges of facet f that f holds as the lower facet.
func (m *cornerMesh) creaseEdges(f int) []creaseEdge {
	edges, ok := m.edges[f]
	if ok {
		return edges
	}
	for k := range 3 {
		if t, ok := m.twin(f, k); ok && t >= f && m.bm.trueFace(t) != m.bm.trueFace(f) {
			edges = append(edges, creaseEdge{facets: [2]int{f, t}, verts: [2]int{m.bm.Tris[f][k], m.bm.Tris[f][(k+1)%3]}})
		}
	}
	if m.edges == nil {
		m.edges = map[int][]creaseEdge{}
	}
	m.edges[f] = edges
	return edges
}

// surfaceOf is BoolMesh.surfaceOf, remembered.
func (m *cornerMesh) surfaceOf(f int) TrueSurface {
	s, ok := m.surfaces[f]
	if !ok {
		s = m.bm.surfaceOf(f)
		if m.surfaces == nil {
			m.surfaces = map[int]TrueSurface{}
		}
		m.surfaces[f] = s
	}
	return s
}

// extent is a box that holds the mesh and every true piece of its facets.
func (m *cornerMesh) extent() [2]r3.Vec {
	if m.region == nil {
		m.spend(len(m.bm.Boxes))
		var box [2]r3.Vec
		for f, b := range m.bm.Boxes {
			b = growBox(b, m.bm.FacetBound[f])
			if f == 0 {
				box = b
			}
			box = [2]r3.Vec{{X: min(box[0].X, b[0].X), Y: min(box[0].Y, b[0].Y), Z: min(box[0].Z, b[0].Z)},
				{X: max(box[1].X, b[1].X), Y: max(box[1].Y, b[1].Y), Z: max(box[1].Z, b[1].Z)}}
		}
		m.region = &box
	}
	return *m.region
}

// followPlaces is joinedPlaces for one reading of the creases beside a wall: as places, or, where through is not set, as
// creases the rim runs along, listed in beside.
func followPlaces(pair [2]*cornerMesh, p *rimPoint, through bool, reads *placeReads) (set placeSet, beside []meetPlace, ok bool) {
	slack := 4 * cornerSlack * largestCoordinate(p.at)
	seen := reads.seen
	clear(seen)
	joined := []meetPlace{{}}
	for i := 0; i < len(joined); i++ {
		from := joined[i]
		facets, numbers := &reads.facets, &reads.numbers
		for k, m := range pair {
			facets[k] = m.nearPlace(facets[k][:0], p.at, from)
			if m.err != nil || m.openNear(facets[k], p.at, from) {
				return placeSet{}, nil, false
			}
		}
		for k, m := range pair {
			numbers[k] = reads.numbered(m, k, facets[k], numbers[k][:0])
		}
		for side := range pair {
			for _, n := range meetPlaces(pair, side, p.at, reads) {
				l := &reads.places[n]
				key := placeKey{l.side, l.facets}
				if _, ok := seen[key]; ok ||
					segSegDistanceExceeds([2]r3.Vec{l.a, l.b}, [2]r3.Vec{from.a, from.b}, proofbound.AbsSumUpper(l.radius, from.radius, slack)) {
					continue
				}
				seen[key] = struct{}{}
				if l.along && (!through || !l.beside) {
					// The claim holds at the point of the crease nearest the corner, which may lie some way off.
					aside := pointSegDist3(r3.Vec{}, l.a, l.b)
					set.off, set.along = max(set.off, l.off), true
					set.away = max(set.away, proofbound.AbsSumUpper(aside, l.off, slack))
					set.through = set.through || aside <= slack+4*cornerSlack*(l.a.Len()+l.b.Len())
					if l.beside {
						beside = append(beside, *l)
					}
					continue
				}
				if len(joined) >= maxMeetPlaces {
					return placeSet{}, nil, false
				}
				joined = append(joined, *l)
			}
		}
		if pair[0].err != nil || pair[1].err != nil {
			return placeSet{}, nil, false
		}
	}
	set.places = joined[1:]
	return set, beside, true
}

// nearPlace appends to found the facets whose boxes, grown by their own bound, come to the place l about at.
func (m *cornerMesh) nearPlace(found []int, at r3.Vec, l meetPlace) []int {
	m.plant()
	lo := r3.Vec{X: min(l.a.X, l.b.X), Y: min(l.a.Y, l.b.Y), Z: min(l.a.Z, l.b.Z)}
	hi := r3.Vec{X: max(l.a.X, l.b.X), Y: max(l.a.Y, l.b.Y), Z: max(l.a.Z, l.b.Z)}
	found, _ = m.tree.AppendOverlaps(found, nil, growBox([2]r3.Vec{at.Add(lo), at.Add(hi)}, l.radius))
	m.spend(rimCornerWork + len(found))
	return found
}

// meetPlaces lists the places, by their index in reads, of the creases of operand side among the facets near the corner. A
// facet of the other operand has none with a crease when planes keep its face clear of a face of that crease.
func meetPlaces(pair [2]*cornerMesh, side int, at r3.Vec, reads *placeReads) []int {
	places := reads.found[:0]
	for _, n := range reads.numbers[side] {
		edges := reads.edges[side][n]
		for k := range edges {
			edge := &edges[k]
			for len(edge.places) < len(reads.number[1-side]) {
				edge.places = append(edge.places, 0)
			}
			for i, z := range reads.numbers[1-side] {
				if edge.places[z] == 0 {
					edge.places[z] = -1
					key := placeKey{side, [3]int{edge.facets[0], edge.facets[1], reads.facets[1-side][i]}}
					if l, ok := readPlace(pair, key, edge.verts, at); ok {
						reads.places = append(reads.places, l)
						edge.places[z] = len(reads.places)
					}
				}
				if place := edge.places[z]; place > 0 {
					places = append(places, place-1)
				}
			}
		}
	}
	reads.found = places
	pair[side].spend(rimCornerWork + len(places))
	return places
}

// readPlace reads the place of the crease edge verts with the facet of the other operand that key names, about at.
func readPlace(pair [2]*cornerMesh, key placeKey, verts [2]int, at r3.Vec) (meetPlace, bool) {
	by := decidedReading
	side, f, t, z := key.side, key.facets[0], key.facets[1], key.facets[2]
	m, other := pair[side], pair[1-side]
	isClear := func(f int) bool {
		facets := [2]int{f, z}
		if side == 1 {
			facets = [2]int{z, f}
		}
		known, ok := pair[0].apart[facets]
		if !ok {
			known = meetClear(m, []int{f}, other, []int{z})
			if pair[0].apart == nil {
				pair[0].apart = map[[2]int]bool{}
			}
			pair[0].apart[facets] = known
		}
		return known
	}
	a, b := m.bm.Verts[verts[0]], m.bm.Verts[verts[1]]
	edge := growBox([2]r3.Vec{{X: min(a.X, b.X), Y: min(a.Y, b.Y), Z: min(a.Z, b.Z)}, {X: max(a.X, b.X), Y: max(a.Y, b.Y), Z: max(a.Z, b.Z)}},
		max(by.vert(m.bm, verts[0]), by.vert(m.bm, verts[1])))
	if !touches(edge, other.bm.Boxes[z], by.facet(other.bm, z)) {
		return meetPlace{}, false
	}
	l, ok := meetPlaceOf(pair, side, key.facets, verts, at, by)
	if !ok || isClear(f) || isClear(t) || capsKeepOff(pair, side, key.facets, by) {
		return meetPlace{}, false
	}
	l.off, l.along = alongWall(pair, l, by)
	l.beside = l.along
	if off := min(flush(pair, l, 0, at, by), flush(pair, l, 1, at, by)); !math.IsInf(off, 1) {
		l.along, l.beside, l.off = true, false, off
	} else if off := min(flushRims(pair, l, 0, at, by), flushRims(pair, l, 1, at, by)); !math.IsInf(off, 1) {
		l.along, l.beside, l.off = true, false, off
	}
	if capsMeetAtEnd(pair, side, l.facets) {
		l.along, l.beside, l.off = true, false, max(by.vert(m.bm, l.verts[0]), by.vert(m.bm, l.verts[1]))
	}
	return l, true
}

// belowFacet reports whether v lies strictly behind the plane of facet f.
func (bm *BoolMesh) belowFacet(f int, v r3.Vec) bool {
	t := TriCorners(bm, f)
	plane, ok := slabPlaneThrough(t[0], t[1], t[2])
	return ok && plane.along(v).Sign() < 0
}

// keepsSome reports that the operation keeps some and removes some of the material about the crease of l, whose two faces
// leave the wall on one side, the side its normal points to when above is set. The rim then runs along the crease however
// far off the wall it lies. Otherwise a crease that dips through the wall leaves a fin or a gap where the held solids have
// none.
func keepsSome(pair [2]*cornerMesh, l meetPlace, above bool) bool {
	m := pair[l.side].bm
	n, u := m.Norms[l.facets[0]].Vec(), m.Norms[l.facets[1]].Vec()
	if n.Cross(u).Len() < minCrossing*n.Len()*u.Len() {
		return false
	}
	sharp := false
	for _, v := range m.Tris[l.facets[0]] {
		if v != l.verts[0] && v != l.verts[1] {
			sharp = m.belowFacet(l.facets[1], m.Verts[v])
		}
	}
	// The wall and the two faces part the surroundings in three: past the wall, between the faces, and the rest.
	solid := [3]bool{!sharp, sharp, !sharp}
	wall := [3]bool{above, !above, !above}
	first, second := solid, wall
	if l.side == 1 {
		first, second = wall, solid
	}
	kept := 0
	for i := range 3 {
		in := first[i] && !second[i]
		switch pair[0].op {
		case OpUnion:
			in = first[i] || second[i]
		case OpIntersect:
			in = first[i] && second[i]
		case OpCut:
		}
		if in {
			kept++
		}
	}
	return kept == 1 || kept == 2
}

// alongWall reports that the crease of l runs along the facet of the other operand and the rim with it, and returns how
// far the true rim runs from the true crease. The held crease stays within the bounds of the facet's plane from end to
// end, so nothing says where the true one passes through. Across the crease its two faces leave the wall on opposite
// sides, or on one side with keepsSome.
// In every cut across the crease the wall then parts the two faces close to the crease, whichever way the crease lies off
// it, so the result has its rim there and no fin or gap runs along the crease. A face that leaves the wall at a sine s is
// clear of it past e/s, for e the crease's distance from the wall. One that leaves at a tangent and bends away with the
// curvature c is clear past √(2e/c).
func alongWall(pair [2]*cornerMesh, l meetPlace, by meetReading) (float64, bool) {
	m, wall := pair[l.side].bm, pair[1-l.side].bm
	a, b := m.Verts[l.verts[0]], m.Verts[l.verts[1]]
	e, ok := b.Sub(a).Normalize()
	n, okN := wall.Norms[l.facets[2]].Vec().Normalize()
	if !ok || !okN {
		return 0, false
	}
	w := l.tube
	corner := TriCorners(wall, l.facets[2])[0]
	slack := 4 * cornerSlack * (largestCoordinate(a) + largestCoordinate(b) + largestCoordinate(corner))
	near := proofbound.AbsSumUpper(w, by.slab(wall, l.facets[2]), slack)
	for _, v := range [2]r3.Vec{a, b} {
		if math.Abs(n.Dot(v.Sub(corner))) > near {
			return 0, false
		}
	}
	at := a.Add(b).Scale(0.5)
	faces := [3]section{pair[l.side].sectionOf(l.facets[0], at, e, by.slab(m, l.facets[0]), slack),
		pair[l.side].sectionOf(l.facets[1], at, e, by.slab(m, l.facets[1]), slack), pair[1-l.side].sectionOf(l.facets[2], at, e, near, slack)}
	if faces[0].ruled && faces[1].ruled && faces[2].ruled {
		// The surfaces and their common line all run along e, so the distance at the two ends bounds it in between.
		off := 0.0
		for _, v := range [2]r3.Vec{a, b} {
			off = max(off, creaseOffWall(pair[l.side], pair[1-l.side], l, v, proofbound.AbsSumUpper(w, slack)))
		}
		near = min(near, off)
	}
	far, sides := 0.0, [2]float64{}
	for i, f := range faces[:2] {
		third := m.Tris[l.facets[i]]
		var from r3.Vec
		for _, v := range third {
			if v != l.verts[0] && v != l.verts[1] {
				from = m.Verts[v].Sub(a)
			}
		}
		across, ok := f.normal.Cross(e).Normalize()
		if !ok {
			return 0, false
		}
		if across.Dot(from) < 0 {
			across = across.Scale(-1)
		}
		width := from.Sub(e.Scale(from.Dot(e))).Len() - 4*cornerSlack*from.Len()
		sin, turn := faces[2].normal.Dot(across), f.turn+faces[2].turn+cornerSlack
		past := 0.0
		if least := math.Abs(sin) - turn; least >= minCrossing {
			sides[i] = sin
			past = proofbound.DivUpper(near, least)
			// The faces' bends eat into the sine on the way.
			if least -= past * proofbound.AbsSumUpper(f.toward.Len(), faces[2].toward.Len()); least < minCrossing/2 {
				return 0, false
			}
			past = proofbound.DivUpper(near, least)
			if past > width {
				if past, ok = pair[l.side].clearAcross(l, i, e, faces[2], near, slack, by); !ok {
					return 0, false
				}
				far = max(far, past)
				continue
			}
		} else {
			bend := 0.0
			if past, bend, ok = f.leavesAtTangent(faces[2], sin, near); !ok {
				return 0, false
			}
			sides[i] = bend
		}
		if past > width {
			return 0, false
		}
		far = max(far, past)
	}
	off := proofbound.AbsSumUpper(far, near, w)
	if sides[0]*sides[1] < 0 {
		return off, true
	}
	return off, keepsSome(pair, l, sides[0] > 0)
}

// section is how a face looks in a cut across a crease along e.
type section struct {
	normal r3.Vec
	// toward points to the center the face bends about, with the length of its curvature. It is 0 for a plane.
	toward r3.Vec
	// turn is how far the true normal may lie from normal, as a sine.
	turn float64
	// ruled reports an exact plane or cylinder that holds a line along e.
	ruled bool
}

// leavesAtTangent returns how far along face f it takes to be clear of a wall that lies within near of it where the sine
// between the two is as good as 0, and how fast the two bend apart there.
func (f section) leavesAtTangent(wall section, sin, near float64) (past, bend float64, ok bool) {
	// The height over the wall s along the face is s·sin + s²·bend/2, up to terms the factor 2 covers within the
	// quarter radius checked below.
	bend = wall.normal.Dot(f.toward) - wall.normal.Dot(wall.toward)
	if !f.ruled || !wall.ruled || math.Abs(sin) > 0x1p-30 || f.turn+wall.turn+cornerSlack > 0x1p-30 || math.Abs(bend) < 0x1p-20 {
		return 0, 0, false
	}
	past = proofbound.AbsSumUpper(math.Sqrt(proofbound.DivUpper(4*near, math.Abs(bend))), 0x1p-27/math.Abs(bend))
	return past, bend, past*4*max(f.toward.Len(), wall.toward.Len()) <= 1
}

// maxAcross bounds the facets clearAcross walks over.
const maxAcross = 64

// clearAcross is alongWall's clear distance where face i of the crease of l ends sooner: how far from the crease the
// chain of faces that starts with it is clear of the wall. Every face up to there must run along the crease's direction e
// and leave the wall to the side the first one does. The height over the wall then only grows along the chain, by the
// sine of each face times its width, so the wall crosses the chain at most once. The chain may stop at an edge across e
// near an end of the crease, and the distance adds how far from that end it does.
func (m *cornerMesh) clearAcross(l meetPlace, i int, e r3.Vec, wall section, near, slack float64, by meetReading) (float64, bool) {
	// A step is a facet, the point its face was entered at, the direction it leaves that in, and the height there.
	type step struct {
		f            int
		from, across r3.Vec
		height       float64
	}
	bm := m.bm
	a := bm.Verts[l.verts[0]]
	long := bm.Verts[l.verts[1]].Sub(a).Dot(e)
	off := func(v r3.Vec) r3.Vec { d := v.Sub(a); return d.Sub(e.Scale(d.Dot(e))) }
	// leave is the direction in which facet f leaves the edge that starts at p.
	leave := func(f int, p r3.Vec) (r3.Vec, bool) {
		sec := m.sectionOf(f, p, e, by.slab(bm, f), slack)
		across, ok := sec.normal.Cross(e).Normalize()
		if !ok || !sec.ruled {
			return r3.Vec{}, false
		}
		for _, v := range TriCorners(bm, f) {
			if d := across.Dot(v.Sub(p)); math.Abs(d) > slack {
				return across.Scale(math.Copysign(1, d)), true
			}
		}
		return r3.Vec{}, false
	}
	first, ok := leave(l.facets[i], a)
	if !ok || !wall.ruled {
		return 0, false
	}
	side, far := wall.normal.Dot(first), 0.0
	// The faces' bends eat into the sines by the way walked, so the walk starts over until that no longer grows.
	for {
		reach, ends := far, 0.0
		seen := map[int]bool{l.facets[i]: true}
		walk := []step{{f: l.facets[i], from: r3.Vec{}, across: first}}
		for k := 0; k < len(walk); k++ {
			if k >= maxAcross {
				return 0, false
			}
			at := walk[k]
			for _, v := range TriCorners(bm, at.f) {
				slack = max(slack, 4*cornerSlack*v.Sub(a).Len())
			}
			sec := m.sectionOf(at.f, a, e, by.slab(bm, at.f), slack)
			sin := wall.normal.Dot(at.across)
			least := math.Abs(sin) - sec.turn - wall.turn - cornerSlack - reach*proofbound.AbsSumUpper(sec.toward.Len(), wall.toward.Len())
			if !sec.ruled || sin*side <= 0 || least < minCrossing {
				return 0, false
			}
			// The face is clear of the wall past the width need.
			need := proofbound.AbsSumUpper(proofbound.DivUpper(near-at.height, least), slack)
			widest := 0.0
			tri := bm.Tris[at.f]
			for j := range 3 {
				p, q := bm.Verts[tri[j]], bm.Verts[tri[(j+1)%3]]
				op, oq := off(p), off(q)
				wp, wq := at.across.Dot(op.Sub(at.from)), at.across.Dot(oq.Sub(at.from))
				widest = max(widest, wp, wq)
				if max(wp, wq) <= slack || min(wp, wq) > need {
					continue
				}
				t, ok := m.twin(at.f, j)
				if !ok {
					return 0, false
				}
				if seen[t] {
					continue
				}
				if bm.trueFace(t) == bm.trueFace(at.f) {
					seen[t] = true
					walk = append(walk, step{t, at.from, at.across, at.height})
					continue
				}
				if op.Sub(oq).Len() > slack {
					// An edge across the direction ends the chain. Its part within need is what counts.
					u, v := p.Sub(a).Dot(e), q.Sub(a).Dot(e)
					if wp > need {
						u = v + (u-v)*(need-wq)/(wp-wq)
					} else if wq > need {
						v = u + (v-u)*(need-wp)/(wq-wp)
					}
					in := proofbound.AbsSumUpper(max(0, min(max(u, v), long-min(u, v))), slack)
					if in > long/4 {
						return 0, false
					}
					ends = max(ends, in)
					continue
				}
				across, ok := leave(t, p)
				if !ok {
					return 0, false
				}
				seen[t] = true
				walk = append(walk, step{t, op, across, at.height + math.Max(0, least*(min(wp, wq)-slack))*(1-0x1p-40)})
			}
			far = max(far, proofbound.AbsSumUpper(at.from.Len(), min(need, widest), slack))
		}
		if m.spend(rimCornerWork * len(walk)); far <= reach {
			return proofbound.AbsSumUpper(far, ends), true
		}
	}
}

// sectionOf returns the section at a point of facet f. A face with no exact surface along e keeps its facet's normal, from
// which a curved face turns by up to 4·slab over the facet's width.
func (m *cornerMesh) sectionOf(f int, at, e r3.Vec, slab, slack float64) section {
	return m.surfaceSection(m.surfaceOf(f), f, at, e, slab, slack)
}

// surfaceSection is sectionOf where the face lies on surface s near at.
func (m *cornerMesh) surfaceSection(s TrueSurface, f int, at, e r3.Vec, slab, slack float64) section {
	bm := m.bm
	held, _ := bm.Norms[f].Vec().Normalize()
	t := TriCorners(bm, f)
	longest := max(t[1].Sub(t[0]).Len(), t[2].Sub(t[1]).Len(), t[0].Sub(t[2]).Len())
	// The rounded cross product overstates the width of a thin facet by the rounding of its length.
	width := t[1].Sub(t[0]).Cross(t[2].Sub(t[0])).Len()/longest - cornerSlack*longest
	turn := func(off float64) float64 {
		if off == 0 {
			return 0
		}
		return proofbound.DivUpper(off, width)
	}
	switch {
	case s.Plane != nil:
		n, ok := s.Plane.normal()
		if ok && math.Abs(n.Dot(e)) <= 0x1p-30 {
			return section{normal: n.Scale(math.Copysign(1, n.Dot(held))), turn: turn(4 * s.Plane.delta), ruled: true}
		}
	case s.Cylinder != nil:
		axis, ok := s.Cylinder.Axis.Normalize()
		out := at.Sub(s.Cylinder.Origin)
		size := largestCoordinate(at) + largestCoordinate(s.Cylinder.Origin) + out.Len()
		out = out.Sub(axis.Scale(out.Dot(axis)))
		n, okN := out.Normalize()
		if ok && okN && axis.Cross(e).Len() <= 0x1p-30 {
			return section{normal: n.Scale(math.Copysign(1, n.Dot(held))), toward: n.Scale(-1 / s.Cylinder.Radius),
				turn: proofbound.AbsSumUpper(turn(4*s.Cylinder.Delta), proofbound.DivUpper(cornerSlack*size, out.Len())), ruled: true}
		}
	}
	return section{normal: held, turn: turn(proofbound.AbsSumUpper(4*slab, slack))}
}

// creaseOffWall is how far the line that the exact surfaces of the crease of l share lies from the wall's, near the held
// point at, which it passes within w of. It is +Inf where the two meet at too small an angle to say.
func creaseOffWall(m, wall *cornerMesh, l meetPlace, at r3.Vec, w float64) float64 {
	var s [3]slab
	for k, mesh := range [3]*cornerMesh{m, m, wall} {
		exact, ok := mesh.surfaceOf(l.facets[k]).near(at)
		if !ok {
			return math.Inf(1)
		}
		if s[k], ok = exact(r3.Vec{}, 2*w); !ok {
			return math.Inf(1)
		}
	}
	if s[0].normal.Cross(s[1].normal).Len() < 0x1p-10 {
		return math.Inf(1)
	}
	// The wall's slab stands for the third plane, and the line of the other two has no bearing on it.
	foot, _, tube, ok := slabLine([3]slab{s[0], s[1], s[0]})
	if !ok || foot.Len() > 2*w {
		return math.Inf(1)
	}
	return proofbound.AbsSumUpper(s[2].normal.Dot(foot)-s[2].height, s[2].half, tube)
}

// flush is how far the true rim runs from the crease of l where face i of the crease and the wall, facets[2], lie on one plane
// or cylinder. Two that differ by the rounding of their records also count where the operation leaves no film between them: a
// union or an intersection of solids on the same side of the two, or a cut of one from the other side. It is 0 for one
// surface and infinity for no claim. at is the corner.
func flush(pair [2]*cornerMesh, l meetPlace, i int, at r3.Vec, by meetReading) float64 {
	m, other := pair[l.side], pair[1-l.side]
	return crossingGap(pair, l, i, other.surfaceOf(l.facets[2]), m.wallGap(l.facets[i], other, l.facets[2]), at, by)
}

// wallGap is how far a point of the true face of facet f may lie from the surface of facet z where flush counts the two as
// one, and infinity where it does not.
func (m *cornerMesh) wallGap(f int, other *cornerMesh, z int) float64 {
	key := [2]int{m.bm.Src[f], other.bm.Src[z]}
	gap, ok := m.wallGaps[key]
	if !ok {
		m.spend(rimCornerWork)
		s, t := m.surfaceOf(f), other.surfaceOf(z)
		gap = math.Inf(1)
		if s.same(t) {
			gap = 0
		} else if turned, near := s.nearly(t); near && m.bm.outward(f, s) == other.bm.outward(z, t) == turned != (m.op == OpCut) {
			gap = s.apart(t, m.extent())
		}
		if m.wallGaps == nil {
			m.wallGaps = map[[2]int]float64{}
		}
		m.wallGaps[key] = gap
	}
	return gap
}

// flushRims is how far the true rim runs from the crease of l where the crease's other face lies in a plane that the true
// pieces of face i and of the wall, facets[2], meet in one and the same curve, with their solids on sides that leave no film
// between them (flush). The edge then runs along the wall, though the walls themselves part. It is 0 for one curve and
// infinity for no claim. Two cylinders count as one where the gap tolerance moved an operand and the move alone can have
// parted them: a point of the edge inside the other solid then lies that close to its wall. at is the corner.
func flushRims(pair [2]*cornerMesh, l meetPlace, i int, at r3.Vec, by meetReading) float64 {
	m, other := pair[l.side], pair[1-l.side]
	off, found := 0.0, false
	for _, s := range m.curveGaps(l.facets[1-i], l.facets[i], other, l.facets[2]) {
		if m.edgeOff(l, s.curve, by) {
			continue
		}
		// The crease may lie on any curve left, so the claim must hold for each.
		found = true
		least := math.Inf(1)
		for _, t := range s.walls {
			least = min(least, crossingGap(pair, l, i, t.surface, t.gap, at, by))
		}
		off = max(off, least)
	}
	if !found {
		return math.Inf(1)
	}
	return off
}

// curveGap is a curve that a wall of the crease may meet the plane of its other face in, given as the surface that holds
// it (curvesIn), with the surfaces of the other operand's wall that count as one with it and how far it lies from each.
type curveGap struct {
	curve TrueSurface
	walls []surfaceGap
}

type surfaceGap struct {
	surface TrueSurface
	gap     float64
}

// curveGaps lists the curves of facet wall of m in the plane of facet end, for flushRims against facet z of other.
func (m *cornerMesh) curveGaps(end, wall int, other *cornerMesh, z int) []curveGap {
	key := [3]int{m.bm.Src[end], m.bm.Src[wall], other.bm.Src[z]}
	gaps, ok := m.flushCurves[key]
	if !ok {
		m.spend(rimCornerWork)
		plane := m.surfaceOf(end)
		walls := other.surfaceOf(z).curvesIn(plane)
		for _, s := range m.surfaceOf(wall).curvesIn(plane) {
			g := curveGap{curve: s}
			for _, t := range walls {
				apart := s.apart(t, m.extent())
				turned, near := s.nearly(t)
				if !near && s.Cylinder != nil && t.Cylinder != nil {
					turned = true
					near = apart <= max(m.bm.shiftOf(wall), other.bm.shiftOf(z))
				}
				if near && m.bm.outward(wall, s) == other.bm.outward(z, t) == turned != (m.op == OpCut) {
					g.walls = append(g.walls, surfaceGap{t, apart})
				}
			}
			gaps = append(gaps, g)
		}
		if m.flushCurves == nil {
			m.flushCurves = map[[3]int][]curveGap{}
		}
		m.flushCurves[key] = gaps
	}
	return gaps
}

// edgeOff reports that an end of the crease edge of l lies farther from cylinder s than its bound, so the true crease does
// not run on s.
func (m *cornerMesh) edgeOff(l meetPlace, s TrueSurface, by meetReading) bool {
	if s.Cylinder == nil {
		return false
	}
	axis, ok := s.Cylinder.Axis.Normalize()
	if !ok {
		return false
	}
	for _, v := range l.verts {
		from := m.bm.Verts[v].Sub(s.Cylinder.Origin)
		size := largestCoordinate(m.bm.Verts[v]) + largestCoordinate(s.Cylinder.Origin) + from.Len() + s.Cylinder.Radius
		if math.Abs(axis.Cross(from).Len()-s.Cylinder.Radius) > proofbound.AbsSumUpper(by.vert(m.bm, v), s.Cylinder.Delta, 4*cornerSlack*size) {
			return true
		}
	}
	return false
}

// maxCreaseCuts is how often crossingGap halves the crease.
const maxCreaseCuts = 6

// crossingGap bounds how far a point of the true crease of l lies from the curve in which the crease's face 1-i meets wall,
// a plane or cylinder. Face i lies within gap of wall, but a face that meets both at a small angle meets them far apart.
//
// Walk from the point along face 1-i straight up the distance from wall, or down it. That distance changes by at least the
// sine between the two surfaces for each unit of the way, so the walk meets wall within gap over the least sine it finds.
// The normals are read over all places the walk can come to: it may take twice what the sine on the crease alone asks for,
// and the claim holds only where it needs no more. Where a stretch of the crease has no such sine, its halves may. A face
// that leaves the wall at a tangent is clear of it as alongWall reads it (leavesAtTangent), and no rim runs past there.
//
// There is no claim for a face with no exact surface, whose held facet does not limit the slope of its true piece, nor for
// a distance past the end of the face, where the next face may follow the wall and never meet it.
func crossingGap(pair [2]*cornerMesh, l meetPlace, i int, wall TrueSurface, gap float64, at r3.Vec, by meetReading) float64 {
	if gap == 0 || math.IsInf(gap, 1) {
		return gap
	}
	m, f := pair[l.side], l.facets[1-i]
	face := m.surfaceOf(f)
	if _, named := face.near(at); !named {
		return math.Inf(1)
	}
	delta := face.delta()
	need := proofbound.AbsSumUpper(gap, 2*delta)
	e, ok := m.bm.Verts[l.verts[1]].Sub(m.bm.Verts[l.verts[0]]).Normalize()
	if !ok {
		return math.Inf(1)
	}
	// sine is the least between the two surfaces within room of the crease between a and b.
	sine := func(a, b r3.Vec, room float64) float64 {
		around := proofbound.AbsSumUpper(l.radius, room)
		u, okU := wall.facing(a, b, around)
		v, okV := face.facing(a, b, around)
		if !okU || !okV {
			return 0
		}
		return u.leastSine(v)
	}
	var over func(a, b r3.Vec, cuts int) float64
	over = func(a, b r3.Vec, cuts int) float64 {
		m.spend(rimCornerWork)
		if first := sine(a, b, 0); first > 0 {
			room := proofbound.DivUpper(2*need, first)
			if least := sine(a, b, room); least >= first/2 {
				return proofbound.AbsSumUpper(proofbound.DivUpper(need, least), 2*delta)
			}
		}
		if cuts == 0 || a == b {
			return math.Inf(1)
		}
		mid := a.Add(b).Scale(0.5)
		off := over(a, mid, cuts-1)
		if math.IsInf(off, 1) {
			return off
		}
		return max(off, over(mid, b, cuts-1))
	}
	if off := over(at.Add(l.a), at.Add(l.b), maxCreaseCuts); !math.IsInf(off, 1) {
		return m.rimPast(f, l, off, at, by)
	}
	mid := m.bm.Verts[l.verts[0]].Add(m.bm.Verts[l.verts[1]]).Scale(0.5)
	slack := 4 * cornerSlack * largestCoordinate(mid)
	z := l.facets[2]
	along := m.sectionOf(f, mid, e, by.slab(m.bm, f), slack)
	across := pair[1-l.side].surfaceSection(wall, z, mid, e, by.slab(pair[1-l.side].bm, z), slack)
	past, bend, ok := along.leavesAtTangent(across, along.normal.Cross(across.normal).Len(), need)
	// The true crease lies aside of the held one by its bound at most, where the sine is that times the two bends.
	aside := proofbound.ProductUpper(2*max(by.vert(m.bm, l.verts[0]), by.vert(m.bm, l.verts[1])), along.toward.Len()+across.toward.Len())
	past = proofbound.AbsSumUpper(past, proofbound.DivUpper(aside, math.Abs(bend)), 2*delta)
	if !ok {
		return math.Inf(1)
	}
	return m.rimPast(f, l, past, at, by)
}

// maxReach bounds the facets rimPast walks over. A flat face cut into a fan holds many thin ones beside one edge.
const maxReach = 1024

// rimPast bounds how far from the point q of the crease edge of l nearest the corner at the rim runs, where a walk from any
// point of the true crease on the true face of facet f, no longer than off, comes to the rim unless the face ends first. It is
// infinite for no claim (agent-docs/faceted-vertex-bounds-design.md §3.2.1, "Along").
//
// It looks for the point x of the held crease nearest q that stands clear of every end of the face, by the length of the walk
// and the bounds of both edges. The walk from the true crease beside x then stays on the face whatever way it takes, and the
// claim adds the way from q to there. An end is any edge to another face, wherever it lies and however it slants. Only the
// next edge of the same crease is none, for a walk that comes to it is still at the crease.
func (m *cornerMesh) rimPast(f int, l meetPlace, off float64, at r3.Vec, by meetReading) float64 {
	bm := m.bm
	a, b := bm.Verts[l.verts[0]], bm.Verts[l.verts[1]]
	bound := max(by.vert(bm, l.verts[0]), by.vert(bm, l.verts[1]))
	// slack covers the rounding of x. The distances from it are exact.
	slack := 0x1p-50 * (largestCoordinate(a) + largestCoordinate(b))
	need := proofbound.AbsSumUpper(off, bound, slack)
	other := bm.trueFace(l.facets[0] + l.facets[1] - f)
	type end struct {
		edge [2]r3.Vec
		room float64
	}
	var ends []end
	first := 0.0
	seen := map[int]bool{f: true}
	walk := []int{f}
	for k := 0; k < len(walk); k++ {
		if k >= maxReach {
			return math.Inf(1)
		}
		tri := bm.Tris[walk[k]]
		for j := range 3 {
			v, w := tri[j], tri[(j+1)%3]
			e := end{[2]r3.Vec{bm.Verts[v], bm.Verts[w]}, proofbound.AbsSumUpper(need, max(by.vert(bm, v), by.vert(bm, w)))}
			if segSegDistanceExceeds([2]r3.Vec{a, b}, e.edge, e.room) {
				continue
			}
			t, ok := m.twin(walk[k], j)
			if ok && bm.trueFace(t) == bm.trueFace(f) {
				if !seen[t] {
					seen[t] = true
					walk = append(walk, t)
				}
				continue
			}
			if v == l.verts[0] && w == l.verts[1] || v == l.verts[1] && w == l.verts[0] ||
				ok && bm.trueFace(t) == other && (slices.Contains(l.verts[:], v) || slices.Contains(l.verts[:], w)) {
				continue
			}
			ends = append(ends, e)
			first = max(first, e.room*(1+0x1p-10))
		}
	}
	m.spend(rimCornerWork * len(walk))
	way := b.Sub(a)
	long := way.Len()
	near := min(1, max(0, at.Sub(a).Dot(way)/(long*long)))
	for step := 0.0; step <= long; step = max(1.25*step, first) {
		for _, sense := range [2]float64{1, -1} {
			share := near + sense*step/long
			if share < 0 || share > 1 {
				continue
			}
			x := a.Add(way.Scale(share))
			if slices.ContainsFunc(ends, func(e end) bool { return !segSegDistanceExceeds([2]r3.Vec{x, x}, e.edge, e.room) }) {
				continue
			}
			aside := proofbound.AbsSumUpper(step, bound)
			if min(share, 1-share)*long*(1-cornerSlack) > bound {
				// The true crease runs from one end to the other within its bound, so it crosses the plane through x square to the edge.
				aside = math.Hypot(step, bound) * (1 + cornerSlack)
			}
			return proofbound.AbsSumUpper(aside, off, slack)
		}
		if first == 0 {
			break
		}
	}
	return math.Inf(1)
}

// shiftOf is how far the gap tolerance moved facet f, at most: what the stated bound charges past the decided one.
func (bm *BoolMesh) shiftOf(f int) float64 {
	if bm.DecidedBound == nil {
		return 0
	}
	return bm.FacetBound[f] - bm.decidedFacetBound(f)
}

// capsKeepOff reports that the crease between facets[0] and facets[1] of operand side need not be read against
// facets[2] of the other because the operands meet in one plane only, in their two caps (separatedCaps). Two faces
// that are no caps then meet on the rims of the caps at most, and the creases that are those rims have places of their
// own. Where the two rims cross, each has a place against the other's wall, and the one against the looser wall is left
// out.
func capsKeepOff(pair [2]*cornerMesh, side int, facets [3]int, by meetReading) bool {
	m, other := pair[side], pair[1-side]
	caps, ok := separatedCaps(pair)
	if !ok || other.bm.Src[facets[2]] == caps[1-side] {
		return false
	}
	wall := facets[0]
	switch caps[side] {
	case m.bm.Src[facets[0]]:
		wall = facets[1]
	case m.bm.Src[facets[1]]:
	default:
		return true
	}
	return by.slab(other.bm, facets[2]) > by.slab(m.bm, wall)
}

// capsMeetAtEnd reports that facets[2] is a cap of separatedCaps and the crease one between two walls of the other
// operand. The crease then meets the cap at its own end on the other cap's rim at most, which stays within its bound.
func capsMeetAtEnd(pair [2]*cornerMesh, side int, facets [3]int) bool {
	caps, ok := separatedCaps(pair)
	src := pair[side].bm.Src
	return ok && pair[1-side].bm.Src[facets[2]] == caps[1-side] && src[facets[0]] != caps[side] && src[facets[1]] != caps[side]
}

// whole reports that the claim covers the whole solid and one face.
func (c *CapSide) whole() bool {
	return c.Face != nil && len(c.Peers) == 0 && len(c.Excluded) == 0 && c.Region == nil
}

// separatedCaps names the source faces of two caps in one plane whose operands lie on opposite sides of it (CapSide). The
// true solids then meet in those two faces only.
func separatedCaps(pair [2]*cornerMesh) (caps [2]int, ok bool) {
	ff := pair[0].bm.Flush
	if ff == nil || ff != pair[1].bm.Flush || ff.ops[0].bm != pair[0].bm {
		return caps, false
	}
	if pair[0].caps == nil {
		pair[0].caps = &capPair{}
		for _, a := range ff.sides[0] {
			for _, b := range ff.sides[1] {
				if a.whole() && b.whole() && ratIsZero(ratCross(a.N, b.N)) && ratDot(a.N, b.N).Sign() < 0 && ratDot(a.N, ratSub(a.O, b.O)).Sign() == 0 {
					s, okA := ff.ops[0].srcOf(a.Face)
					t, okB := ff.ops[1].srcOf(b.Face)
					*pair[0].caps = capPair{[2]int{s, t}, okA && okB}
				}
			}
		}
	}
	return pair[0].caps.src, pair[0].caps.ok
}

// touches reports whether box a and box b grown by d share a point.
func touches(a, b [2]r3.Vec, d float64) bool {
	return a[0].X <= b[1].X+d && b[0].X <= a[1].X+d && a[0].Y <= b[1].Y+d && b[0].Y <= a[1].Y+d && a[0].Z <= b[1].Z+d && b[0].Z <= a[1].Z+d
}

// openNear reports whether the mesh ends at an edge of facets that comes to the place l about at. A face may end there too.
func (m *cornerMesh) openNear(facets []int, at r3.Vec, l meetPlace) bool {
	slack := cornerSlack * largestCoordinate(at)
	for _, f := range facets {
		tri := m.bm.Tris[f]
		for k := range 3 {
			if _, ok := m.twin(f, k); ok {
				continue
			}
			a, b := m.bm.Verts[tri[k]], m.bm.Verts[tri[(k+1)%3]]
			if m.err != nil || !segSegDistanceExceeds([2]r3.Vec{at.Add(l.a), at.Add(l.b)}, [2]r3.Vec{a, b},
				proofbound.AbsSumUpper(l.radius, m.bm.FacetBound[f], slack)) {
				return true
			}
		}
	}
	return false
}

// meetClear reports that planes keep the facets fs of m clear of the facets gs of other, held and true.
func meetClear(m *cornerMesh, fs []int, other *cornerMesh, gs []int) bool {
	m.spend(rimCornerWork * (len(fs) + len(gs)))
	if m.err != nil {
		return false
	}
	apart, err := separatedSourcePlanes(proofbound.NewWorkBudget(m.ctx), m.bm, fs, other.bm, gs)
	if err != nil {
		m.err = err
	}
	return apart && err == nil
}

// meetPlaceOf is the place of the crease edge verts between facets[0] and facets[1] of operand side with facets[2] of the
// other. It reports false where the two cannot meet. The place starts as the whole edge with its ends' bound as radius,
// and keeps the stretch of it that comes near enough to the facet's plane, to the facet's box, and to the point the three
// planes share where floats can place that point.
func meetPlaceOf(pair [2]*cornerMesh, side int, facets [3]int, verts [2]int, at r3.Vec, by meetReading) (meetPlace, bool) {
	units := [3]*cornerMesh{pair[side], pair[side], pair[1-side]}
	bms := [3]*BoolMesh{pair[side].bm, pair[side].bm, pair[1-side].bm}
	slack := cornerSlack * largestCoordinate(at)
	a, b := bms[0].Verts[verts[0]].Sub(at), bms[0].Verts[verts[1]].Sub(at)
	slack = max(slack, cornerSlack*(a.Len()+b.Len()))
	l := meetPlace{a: a, b: b, side: side, facets: facets, verts: verts,
		radius: proofbound.AbsSumUpper(max(by.vert(bms[0], verts[0]), by.vert(bms[0], verts[1])), slack)}
	var n [3]r3.Vec
	var h, d [3]float64
	for k, f := range facets {
		unit := units[k].unitNormal(f)
		if unit == (r3.Vec{}) {
			return l, false
		}
		// The height is rounded relative to the way to the facet's corner, which may lie far off.
		corner := TriCorners(bms[k], f)[0].Sub(at)
		n[k], h[k] = unit, unit.Dot(corner)
		d[k] = proofbound.AbsSumUpper(by.slab(bms[k], f), 4*slack, 4*cornerSlack*corner.Len())
	}
	if foot, dir, tube, ok := slabLine([3]slab{{n[0], h[0], d[0]}, {n[1], h[1], d[1]}, {n[0], h[0], d[0]}}); ok && tube < l.radius {
		// The crease is known better by the line its two faces share, which it leaves its ends' bound past the held ends.
		from, to := dir.Dot(a), dir.Dot(b)
		over := math.Copysign(l.radius, to-from)
		a, b = foot.Add(dir.Scale(from-over)), foot.Add(dir.Scale(to+over))
		l.a, l.b, l.radius = a, b, proofbound.AbsSumUpper(tube, slack)
	}
	l.tube = l.radius
	// lo and hi bound the stretch as shares of the edge.
	along := b.Sub(a)
	lo, hi := 0.0, 1.0
	keep := func(from, rate, low, high float64) bool {
		if rate == 0 {
			return from >= low && from <= high
		}
		x, y := (low-from)/rate, (high-from)/rate
		lo, hi = max(lo, min(x, y)-cornerSlack), min(hi, max(x, y)+cornerSlack)
		return lo <= hi
	}
	near := proofbound.AbsSumUpper(l.radius, d[2])
	if !keep(n[2].Dot(a)-h[2], n[2].Dot(along), -near, near) {
		return l, false
	}
	tri := TriCorners(bms[2], facets[2])
	grow := proofbound.AbsSumUpper(l.radius, by.facet(bms[2], facets[2]), 4*slack)
	for _, c := range [3]func(r3.Vec) float64{
		func(v r3.Vec) float64 { return v.X }, func(v r3.Vec) float64 { return v.Y }, func(v r3.Vec) float64 { return v.Z },
	} {
		x, y, z := c(tri[0])-c(at), c(tri[1])-c(at), c(tri[2])-c(at)
		if !keep(c(a), c(along), min(x, y, z)-grow, max(x, y, z)+grow) {
			return l, false
		}
	}
	if center, radius, ok := planesMeet(n, h, d); ok {
		if length := along.Len(); length > 0 {
			t := along.Dot(center.Sub(a)) / (length * length)
			off := proofbound.AbsSumUpper(radius, l.radius, slack) / length
			if !keep(0, 1, t-off, t+off) {
				return l, false
			}
		}
		if radius < l.radius {
			// The point the planes share is known better than the edge.
			l.a, l.b, l.radius = center, center, radius
			return l, !pointTriDistanceExceeds(at.Add(center), tri, proofbound.AbsSumUpper(radius, by.facet(bms[2], facets[2]), slack))
		}
	}
	l.a, l.b = a.Add(along.Scale(max(lo, 0))), a.Add(along.Scale(min(hi, 1)))
	mid, half := l.a.Add(l.b).Scale(0.5), l.b.Sub(l.a).Len()/2
	return l, !pointTriDistanceExceeds(at.Add(mid), tri, proofbound.AbsSumUpper(half, grow))
}

// unitNormal is the unit normal of facet f, or the zero vector where it has none.
func (m *cornerMesh) unitNormal(f int) r3.Vec {
	n, ok := m.normals[f]
	if !ok {
		n, _ = m.bm.Norms[f].Vec().Normalize()
		if m.normals == nil {
			m.normals = map[int]r3.Vec{}
		}
		m.normals[f] = n
	}
	return n
}

// planesMeet returns a ball that holds every point within d of three planes, each with unit normal n at height h.
func planesMeet(n [3]r3.Vec, h, d [3]float64) (center r3.Vec, radius float64, ok bool) {
	cross := [3]r3.Vec{n[1].Cross(n[2]), n[2].Cross(n[0]), n[0].Cross(n[1])}
	signed := n[0].Dot(cross[0])
	det := math.Abs(signed) - cornerSlack
	if det <= minMeetDet {
		return r3.Vec{}, 0, false
	}
	sum, size := 0.0, 0.0
	for k := range 3 {
		center = center.Add(cross[k].Scale(h[k] / signed))
		cross[k] = cross[k].Scale(d[k])
		sum, size = proofbound.AbsSumUpper(sum, d[k]), proofbound.AbsSumUpper(size, math.Abs(h[k]))
	}
	// The farthest corner of the parallelepiped: its opposite corners lie equally far, so one sign stays fixed.
	far := 0.0
	for _, y := range [2]float64{1, -1} {
		for _, z := range [2]float64{1, -1} {
			far = max(far, cross[0].Add(cross[1].Scale(y)).Add(cross[2].Scale(z)).Len())
		}
	}
	// Rounding of the heights and normals moves the center by up to cornerSlack times their size over det, twice.
	far = proofbound.AbsSumUpper(far, proofbound.ProductUpper(cornerSlack, sum),
		proofbound.DivUpper(proofbound.ProductUpper(4*cornerSlack, size), det))
	return center, proofbound.DivUpper(far, det), true
}

// meetBall is a part of a place still open: every point the three true pieces share there lies in a ball. far is the most
// any point of it lies from the corner.
type meetBall struct {
	place       int
	center      r3.Vec
	radius, far float64
	// size is what trueParts takes the balls in order of.
	size float64
}

// meetBalls is a heap of balls with the largest size first. It orders them as container/heap does, without an allocation for
// each ball.
type meetBalls []meetBall

func (q *meetBalls) push(b meetBall) {
	h := append(*q, b)
	*q = h
	for j := len(h) - 1; j > 0; {
		i := (j - 1) / 2
		if !(h[j].size > h[i].size) {
			break
		}
		h[i], h[j] = h[j], h[i]
		j = i
	}
}

// pop removes the first ball.
func (q *meetBalls) pop() {
	h := *q
	n := len(h) - 1
	h[0] = h[n]
	h = h[:n]
	*q = h
	for i := 0; ; {
		j := 2*i + 1
		if j >= n {
			return
		}
		if j+1 < n && h[j+1].size > h[j].size {
			j++
		}
		if !(h[j].size > h[i].size) {
			return
		}
		h[i], h[j] = h[j], h[i]
		i = j
	}
}

// trueReach is how far from the corner the true pieces of the three facets of a place can meet: how far the farthest part
// trueParts leaves reaches. charged also allows for the move of an operand the gap tolerance moved.
func trueReach(pair [2]*cornerMesh, places []meetPlace, p *rimPoint, charged bool) float64 {
	slack := 4 * cornerSlack * largestCoordinate(p.at)
	left, _ := trueParts(pair, places, p, charged, func(b meetBall) float64 { return b.far }, func(top meetBall) bool {
		return top.far <= p.rim || top.radius <= max(top.far*0x1p-20, 4*slack)
	})
	if len(left) == 0 {
		return p.rim
	}
	return left[0].far
}

// trueParts returns balls that hold every point where the true pieces of the three facets of a place can meet. Near a
// point the pieces lie in thin slabs about the tangent planes of their true surfaces (TrueSurface.near). The ball of the largest
// size is taken first. It is dropped where a slab misses it, shrunk to the box its slabs cut out, or divided along the line
// two of the slabs share, until enough accepts it or its slabs say no more about it. It is also dropped where it lies past
// the end of the crease (pastEnd). The balls left hold every point at each step, the first of them the largest by size, and
// done reports that enough accepted it or that none is left.
func trueParts(pair [2]*cornerMesh, places []meetPlace, p *rimPoint, charged bool, size func(meetBall) float64,
	enough func(top meetBall) bool) (left []meetBall, done bool) {
	by := decidedReading
	if charged {
		by = chargedReading
	}
	type facetKey struct {
		side, facet int
		surface     TrueSurface
	}
	known := map[facetKey]func(r3.Vec, float64) slab{}
	slack := 4 * cornerSlack * largestCoordinate(p.at)
	read := func(side, f int, planes [2]TrueSurface) func(r3.Vec, float64) slab {
		surface := pair[side].surfaceOf(f)
		for _, plane := range planes {
			// The three pieces meet in the plane of one, so this one lies on its curve there.
			if curve, stated := surface.inPlane(plane); stated && curve != surface {
				surface = curve
				break
			}
		}
		key := facetKey{side, f, surface}
		if s, ok := known[key]; ok {
			return s
		}
		bm := pair[side].bm
		unit, _ := bm.Norms[f].Vec().Normalize()
		corner := TriCorners(bm, f)[0].Sub(p.at)
		half := proofbound.AbsSumUpper(by.slab(bm, f), slack, 4*cornerSlack*corner.Len())
		exact, ok := surface.near(p.at)
		move := 0.0
		if charged {
			move = bm.moveOf(f)
		}
		s := func(center r3.Vec, reach float64) slab {
			held := slab{normal: unit, height: unit.Dot(corner.Sub(center)), half: half}
			if !ok {
				return held
			}
			thin, ok := exact(center, proofbound.AbsSumUpper(reach, move))
			if thin.half = proofbound.AbsSumUpper(thin.half, move); ok && thin.half < held.half {
				return thin
			}
			return held
		}
		known[key] = s
		return s
	}
	ends := make([][]creaseEnd, len(places))
	for i, l := range places {
		ends[i] = pair[l.side].creaseEnds(l, p.at)
	}
	var queue meetBalls
	push := func(place int, center r3.Vec, radius float64) {
		far := proofbound.AbsSumUpper(center.Len()*(1+cornerSlack), radius)
		ball := meetBall{place: place, center: center, radius: radius, far: min(far, places[place].reach())}
		ball.size = size(ball)
		queue.push(ball)
	}
	surfaces := make([][3]func(r3.Vec, float64) slab, len(places))
	for i, l := range places {
		sides := [3]int{l.side, l.side, 1 - l.side}
		for k, f := range l.facets {
			o, q := (k+1)%3, (k+2)%3
			surfaces[i][k] = read(sides[k], f, [2]TrueSurface{pair[sides[o]].surfaceOf(l.facets[o]), pair[sides[q]].surfaceOf(l.facets[q])})
		}
		push(i, l.a.Add(l.b).Scale(0.5), proofbound.AbsSumUpper(l.b.Sub(l.a).Len()/2*(1+cornerSlack), l.radius, slack))
	}
	step := 0
	for ; len(queue) > 0; step++ {
		top := queue[0]
		if step >= maxMeetSteps {
			break
		}
		queue.pop()
		var s [3]slab
		missed := false
		for k, surface := range surfaces[top.place] {
			s[k] = surface(top.center, top.radius)
			missed = missed || math.Abs(s[k].height) > proofbound.AbsSumUpper(s[k].half, top.radius)*(1+cornerSlack)
		}
		if missed || pastEnd(ends[top.place], s, top) {
			continue
		}
		if enough(top) {
			queue.push(top)
			done = true
			break
		}
		center, radius, ok := planesMeet([3]r3.Vec{s[0].normal, s[1].normal, s[2].normal},
			[3]float64{s[0].height, s[1].height, s[2].height}, [3]float64{s[0].half, s[1].half, s[2].half})
		if ok && center.Len() > proofbound.AbsSumUpper(radius, top.radius)*(1+cornerSlack) {
			continue
		}
		if ok && radius <= top.radius/2 {
			push(top.place, top.center.Add(center), radius)
			continue
		}
		foot, along, tube, ok := slabLine(s)
		half := top.radius / 2 * (1 + cornerSlack)
		part := proofbound.UpRound(math.Hypot(half, tube) * (1 + cornerSlack))
		if !ok || part > 0.75*top.radius || foot.Len() > proofbound.AbsSumUpper(top.radius, tube) {
			// The slabs say no more about this ball.
			queue.push(top)
			break
		}
		// The points in the ball and near the line lie within the radius of the line's point nearest the ball's center.
		for _, way := range [2]float64{-half, half} {
			push(top.place, top.center.Add(foot).Add(along.Scale(way)), part)
		}
	}
	pair[0].spend(step)
	return queue, done || len(queue) == 0
}

// slabLine returns the line that the two of the slabs that cross best share: its point nearest the origin, its
// direction, and how far from it a point in both slabs lies at most.
func slabLine(s [3]slab) (foot, along r3.Vec, tube float64, ok bool) {
	best, a, b := 0.0, 0, 0
	for _, k := range [3][2]int{{0, 1}, {1, 2}, {0, 2}} {
		if sin := s[k[0]].normal.Cross(s[k[1]].normal).Len(); sin > best {
			best, a, b = sin, k[0], k[1]
		}
	}
	if best <= minMeetDet {
		return foot, along, 0, false
	}
	u, v := s[a], s[b]
	along = u.normal.Cross(v.normal).Scale(1 / best)
	x, y := v.normal.Cross(along).Scale(1/best), along.Cross(u.normal).Scale(1/best)
	foot = x.Scale(u.height).Add(y.Scale(v.height))
	tube = proofbound.DivUpper(proofbound.AbsSumUpper(u.half, v.half, cornerSlack*(math.Abs(u.height)+math.Abs(v.height))), best*(1-0x1p-20))
	return foot, along, tube, true
}

// moveOf is how much of facet f's bound is the move the gap tolerance gave the operand, or more.
func (bm *BoolMesh) moveOf(f int) float64 {
	if bm.DecidedBound == nil {
		return 0
	}
	return bm.FacetBound[f]
}

// minEndSine is the least sine at which a crease must leave the face that ends it for pastEnd to read that end.
const minEndSine = 0x1p-4

// creaseEnd is an end of a held crease edge where one more face of the same operand, on an exact surface, ends the crease.
type creaseEnd struct {
	at r3.Vec
	// into points from the end along the edge, and surface is the face's slab.
	into    r3.Vec
	surface func(r3.Vec, float64) (slab, bool)
}

// creaseEnds lists the ends of the crease edge of l that one more face closes. at is the corner.
func (m *cornerMesh) creaseEnds(l meetPlace, at r3.Vec) []creaseEnd {
	bm := m.bm
	var ends []creaseEnd
	for k, v := range l.verts {
		into, ok := bm.Verts[l.verts[1-k]].Sub(bm.Verts[v]).Normalize()
		if !ok {
			continue
		}
		end, faces := -1, []int{bm.trueFace(l.facets[0]), bm.trueFace(l.facets[1])}
		f := l.facets[0]
		for range maxAcross {
			// The next facet around v is the one across the edge that starts or ends there.
			next, found := 0, false
			for j := range 3 {
				if bm.Tris[f][j] == v {
					next, found = m.twin(f, j)
				}
			}
			if !found {
				end = -1
				break
			}
			f = next
			if f == l.facets[0] {
				break
			}
			if g := bm.trueFace(f); !slices.Contains(faces, g) {
				faces, end = append(faces, g), f
			}
		}
		if end < 0 || f != l.facets[0] || len(faces) != 3 {
			continue
		}
		if surface, ok := m.surfaceOf(end).near(at); ok {
			ends = append(ends, creaseEnd{at: bm.Verts[v].Sub(at), into: into, surface: surface})
		}
	}
	return ends
}

// pastEnd reports that no point of the ball b lies on the true crease, because the face that ends the crease keeps it on
// its other side. s are the slabs of the crease's two faces, and of the wall, about the ball.
func pastEnd(ends []creaseEnd, s [3]slab, b meetBall) bool {
	along, ok := s[0].normal.Cross(s[1].normal).Normalize()
	if !ok {
		return false
	}
	for _, e := range ends {
		g, ok := e.surface(b.center, b.radius)
		if !ok {
			continue
		}
		sin := g.normal.Dot(e.into)
		if math.Abs(sin) < minEndSine || math.Abs(g.normal.Dot(along)) < minEndSine {
			continue
		}
		if -g.height*math.Copysign(1, sin) < -proofbound.AbsSumUpper(g.half, b.radius)*(1+cornerSlack) {
			return true
		}
	}
	return false
}
