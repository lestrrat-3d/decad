package meshbool

import (
	"cmp"
	"iter"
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
	// minCrossing is the least sine between two facets whose shared line creaseTube reads from their planes.
	minCrossing = 0x1p-6
	// maxAcross bounds the facets creaseEnds walks over.
	maxAcross = 64
)

// meetPlace holds every point where the true piece of one held crease edge can meet the true piece of one facet of the
// other operand: the points within radius of the segment a-b, all relative to the corner.
type meetPlace struct {
	a, b   r3.Vec
	radius float64
	// whole is how far the true crease lies from the segment span at most, all along it: the held edge with its ends'
	// bound, or the line the crease's two slabs share, reaching the ends' bound past the held ends, with the tube around
	// it. The two go together: the tube says nothing past the held ends without the longer segment. Neither depends on
	// facets[2].
	whole float64
	span  [2]r3.Vec
	// side is the operand the crease belongs to, facets the crease's two facets and the other operand's one.
	side   int
	facets [3]int
	verts  [2]int
	// along marks a crease that stays within the bounds of the facet from end to end (staysAlong).
	along bool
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
// of faces and creases, but has no bound where a crease runs along the other operand and no single point is singled out.
//
// Take the held faces to the true ones along straight ways. All the while a crease edge stays within its ends' bound of
// the held edge and within the slabs of its two facets, and a facet of the other operand within its slab and its bound.
// So a point where a crease meets the other operand is always in some place. It moves without a jump, also where it
// passes from one crease to the next, so the one that starts at p stays in the places that hang together with p, or
// meets another there and both vanish. At the end it also lies on the true surfaces, so trueReach leaves out the parts
// of the places those surfaces do not pass through.
func meetBound(pair [2]*cornerMesh, p *rimPoint) (cornerBound, bool) {
	set, ok := joinedPlaces(pair, p)
	if !ok || set.along || len(set.places) == 0 {
		return cornerBound{}, false
	}
	joined := set.places
	slack := 4 * cornerSlack * largestCoordinate(p.at)
	bound := cornerBound{decided: trueReach(pair, joined, p, false)}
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
	left, _, _ := trueParts(pair, places, p, false, nil, func(b meetBall) float64 { return b.radius }, p.pinned)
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
			creases := m.creaseEdges(f)
			for i := range creases {
				edge := &creases[i]
				if !slices.Contains(facets[side], edge.facets[1]) {
					continue
				}
				for _, z := range facets[1-side] {
					if !edge.touches(pair[1-side].bm, z) {
						continue
					}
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
	left, _, _ := trueParts(pair, places, p, false, nil, func(b meetBall) float64 { return b.radius }, p.pinned)
	p.own = &ownRead{keys, left}
	return left
}

// pinned reports that b is small enough to stand for one point beside the bounds of the segments at p.
func (p *rimPoint) pinned(b meetBall) bool { return b.radius <= p.rim*0x1p-10 }

// placeSet is what joinedPlaces found around a corner.
type placeSet struct {
	places []meetPlace
	// along reports a crease that runs along a facet, with no single point where it passes through.
	along bool
}

// joinedPlaces lists the places that hang together with p. It reports false where it cannot tell.
//
// A crease that runs along a wall says nothing about where it leaves it. Where the exact surfaces meet in single points
// there, the corner is one of them, and the crease has places like any other. Otherwise the set is marked along, also
// where it reports false.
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
		pair[0].reads = &placeReads{number: [2]map[int]int{{}, {}}}
	}
	reads := pair[0].reads
	reads.reset()
	set, beside, alone, ok := followPlaces(pair, p, false, reads)
	if !ok || len(beside) == 0 || !pinnedParts(pair, beside, alone, p) {
		return set, ok
	}
	if full, _, alone, ok := followPlaces(pair, p, true, reads); ok && pinnedParts(pair, full.places, alone, p) {
		return full, true
	}
	return set, true
}

// placeSearch is what trueParts found for one place alone, searched until a ball is pinned.
type placeSearch struct {
	// steps is how many balls it went through, larger how many of them were not pinned, and left how many it left.
	steps, larger, left int
	done                bool
}

// placeTally adds up the searches of several places, each alone. first is the search of the first.
type placeTally struct {
	first              placeSearch
	places, steps, all int
	left, stuck        bool
}

func (t *placeTally) add(s placeSearch) {
	if t.places == 0 {
		t.first = s
	}
	t.places++
	t.steps += s.steps
	t.all += s.steps + s.left
	t.left = t.left || s.left > 0
	t.stuck = t.stuck || !s.done
}

// pinnedParts reports whether the exact surfaces leave single points of the tallied places, at least one. It reports false
// for known where only a search over all of them tells.
//
// That search takes the largest ball first, and a ball it shrinks or divides gives smaller ones only. So it goes through
// every ball that is not pinned, of every place, before it accepts a pinned one. A place that alone is stuck at such a ball
// stops it there. Without one it accepts a pinned ball as soon as a place has one, in all cases within the balls the
// searches alone went through and left. Balls of one size may come in another order than alone, so those left count too.
func (t *placeTally) pinnedParts() (pinned, known bool) {
	switch {
	case t.places == 1, !t.first.done:
		return t.first.done && t.first.left > 0, true
	case t.stuck:
		return false, t.steps < maxMeetSteps
	}
	return t.left, t.all < maxMeetSteps
}

// pinnedParts reports that the exact surfaces leave single points of places, at least one. alone tallies the search of each
// place alone. A metered pass always searches, for its charge to stay the same.
func pinnedParts(pair [2]*cornerMesh, places []meetPlace, alone placeTally, p *rimPoint) bool {
	if !pair[0].metered {
		if pinned, known := alone.pinnedParts(); known {
			return pinned
		}
	}
	read := func(places []meetPlace) ([]meetBall, bool) {
		left, _, done := trueParts(pair, places, p, false, nil, func(b meetBall) float64 { return b.radius }, p.pinned)
		return left, done
	}
	if pair[0].metered && len(places) > 1 {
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
type creaseEdge struct {
	facets, verts [2]int
	// box holds the edge, grown by its ends' decided bound.
	box [2]r3.Vec
}

// touches reports whether the edge comes near enough to facet z of other for the two to have a place.
func (e *creaseEdge) touches(other *BoolMesh, z int) bool {
	return touches(&e.box, &other.Boxes[z], decidedReading.facet(other, z))
}

// edgeReads is a crease edge with what readPlace found for each facet of the other operand, by its number in placeReads: 0
// where it was not read, -1 for no place, and else one more than the index of the place.
type edgeReads struct {
	*creaseEdge
	places []int
}

// placeReads remembers what was read around one corner. A place depends on the corner and its facets alone, and followPlaces
// comes by the same facets from every place it follows. The next corner takes over the storage.
type placeReads struct {
	// number counts the facets of each operand in the order they were met, and edges lists the crease edges of each.
	number [2]map[int]int
	edges  [2][][]edgeReads
	places []meetPlace
	// searches holds what followPlaces found for each place alone, nil where it was not searched.
	searches []*placeSearch
	// first holds for each place the first one with the same placeKey: two facets may share more than one crease edge.
	first []int
	// facets, numbers, found and seen are the working space of followPlaces. seen marks places it came by, by first.
	facets, numbers [2][]int
	found           []int
	seen            []bool
}

// reset forgets the last corner.
func (r *placeReads) reset() {
	for side := range r.number {
		clear(r.number[side])
		r.edges[side] = r.edges[side][:0]
	}
	r.places, r.first, r.searches = r.places[:0], r.first[:0], r.searches[:0]
}

// firstLike returns the index of the first place read for a crease edge in edges between facets with facet number z of
// the other operand, and none when there is no such place.
func (r *placeReads) firstLike(edges []edgeReads, facets [2]int, z, none int) int {
	for i := range edges {
		if e := &edges[i]; e.facets == facets && z < len(e.places) && e.places[z] > 0 {
			return r.first[e.places[z]-1]
		}
	}
	return none
}

// unseen reports that followPlaces has not come by place n, or one with the same placeKey.
func (r *placeReads) unseen(n int) bool { return r.first[n] >= len(r.seen) || !r.seen[r.first[n]] }

// see records that followPlaces came by place n.
func (r *placeReads) see(n int) {
	for len(r.seen) <= r.first[n] {
		r.seen = append(r.seen, false)
	}
	r.seen[r.first[n]] = true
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
			creases := m.creaseEdges(f)
			for i := range creases {
				edges = extend(edges)
				last := &edges[len(edges)-1]
				last.creaseEdge, last.places = &creases[i], last.places[:0]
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
			i, j := m.bm.Tris[f][k], m.bm.Tris[f][(k+1)%3]
			a, b := m.bm.Verts[i], m.bm.Verts[j]
			edges = append(edges, creaseEdge{facets: [2]int{f, t}, verts: [2]int{i, j}, box: growBox([2]r3.Vec{
				{X: min(a.X, b.X), Y: min(a.Y, b.Y), Z: min(a.Z, b.Z)}, {X: max(a.X, b.X), Y: max(a.Y, b.Y), Z: max(a.Z, b.Z)},
			}, max(decidedReading.vert(m.bm, i), decidedReading.vert(m.bm, j)))})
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
		// SourcePlaneOf fills a table as it goes, so workers take turns.
		if m.gate != nil {
			m.gate.Lock()
			defer m.gate.Unlock()
		}
		m.loadSurfaces()
		s = m.bm.surfaceOf(f)
		if m.surfaces == nil {
			m.surfaces = map[int]TrueSurface{}
		}
		m.surfaces[f] = s
	}
	return s
}

// loadSurfaces runs the operand's LoadSurfaces before its first surface is read, metered and cancellable. A metered
// pass charges its own meter. A live pass has none, so the read takes a strict budget of its own; a read that budget
// refuses leaves the facets as held, since the surfaces are optional evidence.
func (m *cornerMesh) loadSurfaces() {
	if m.loaded || m.bm.LoadSurfaces == nil || m.err != nil {
		return
	}
	m.loaded = true
	charge := m.charge
	if !m.metered {
		budget := proofbound.NewStrictReplayBudget()
		charge = func(n int) error { return budget.SpendWork(m.ctx, uint64(n)) }
	}
	err := m.bm.LoadSurfaces(func(n int) error {
		if err := m.ctx.Err(); err != nil {
			return err
		}
		return charge(n)
	})
	if err != nil && !m.metered {
		err = m.ctx.Err()
	}
	m.err = cmp.Or(m.err, err)
}

// followPlaces is joinedPlaces for one reading of the creases that run along a wall: as places, or, where through is not
// set, listed in beside and not followed. It reports false as soon as pinnedParts is sure to fail for the places it reads,
// and tallies their searches in alone.
func followPlaces(pair [2]*cornerMesh, p *rimPoint, through bool, reads *placeReads) (set placeSet, beside []meetPlace, alone placeTally, ok bool) {
	slack := 4 * cornerSlack * largestCoordinate(p.at)
	reads.seen = reads.seen[:0]
	// asked lists the places whose searches count, each with what its search found, nil where it is put off, and how far the
	// operands were read when it was asked for. steps adds up the balls that were not pinned, and owed how many more the
	// searches put off go through at least. hopeless reports that these are more than pinnedParts takes, which then fails
	// whatever else is found.
	type askedPlace struct {
		n     int
		found *placeSearch
		reach [2]float64
	}
	var asked []askedPlace
	steps, owed, hopeless := 0, 0, false
	// search searches place n alone, after others that went through sum balls that were not pinned, until there are too many.
	// It takes the largest ball first, so to end with a pinned one it must go through every larger ball, and a search over
	// several places through those of each.
	search := func(n, sum int) (found *placeSearch, all int) {
		if known := reads.searches[n]; known != nil {
			return known, sum + known.larger
		}
		larger := 0
		left, taken, done := trueParts(pair, []meetPlace{reads.places[n]}, p, false, nil, func(b meetBall) float64 { return b.radius }, func(top meetBall) bool {
			if p.pinned(top) {
				return true
			}
			larger++
			return sum+larger > maxMeetSteps
		})
		found = &placeSearch{steps: taken, larger: larger, left: len(left), done: done}
		if !pair[0].metered && sum+larger <= maxMeetSteps {
			reads.searches[n] = found
		}
		return found, sum + larger
	}
	// tooMany reports that the searches so far went through too many balls. It puts the search of place n off where
	// sharedSteps tells a part of them: the next place may settle it.
	tooMany := func(n int) bool {
		a := askedPlace{n: n, reach: [2]float64{pair[0].reach, pair[1].reach}}
		if !hopeless {
			least := 0
			if reads.searches[n] == nil && !pair[0].metered {
				least = sharedSteps(pair, reads.places[n], p, maxMeetSteps-steps-owed)
			}
			if owed += least; least == 0 {
				var all int
				a.found, all = search(n, steps+owed)
				steps = all - owed
			}
			if hopeless = steps+owed > maxMeetSteps; hopeless {
				a.found = nil
			}
		}
		asked = append(asked, a)
		return hopeless && owed == 0
	}
	// stopped reports whether the searches of the places asked for before the reach became next went through too many balls,
	// none put off. A search ends after maxMeetSteps balls, also one that sharedSteps finds longer, so a hopeless corner is
	// not always stopped. Where it is, how far the operands were read goes back to the place where that happened: it bounds
	// what a corner without places depends on.
	stopped := func(next [2]float64) bool {
		sum := 0
		for i := range asked {
			a := &asked[i]
			if a.reach == next {
				return false
			}
			found := a.found
			if found == nil {
				found, sum = search(a.n, sum)
			} else {
				sum += found.larger
			}
			if sum > maxMeetSteps {
				pair[0].reach, pair[1].reach = a.reach[0], a.reach[1]
				return true
			}
			a.found = found
		}
		return false
	}
	// fail ends the reading without places.
	fail := func() (placeSet, []meetPlace, placeTally, bool) {
		if !pair[0].metered {
			stopped([2]float64{pair[0].reach, pair[1].reach})
		}
		return placeSet{along: set.along}, nil, alone, false
	}
	joined := []meetPlace{{}}
	for i := 0; i < len(joined); i++ {
		from := joined[i]
		if next := [2]float64{max(pair[0].reach, from.radius), max(pair[1].reach, from.radius)}; hopeless &&
			next != [2]float64{pair[0].reach, pair[1].reach} && stopped(next) {
			return placeSet{along: set.along}, nil, alone, false
		}
		facets, numbers := &reads.facets, &reads.numbers
		for k, m := range pair {
			facets[k] = m.nearPlace(facets[k][:0], p.at, from)
			if m.err != nil || m.openNear(facets[k], p.at, from) {
				return fail()
			}
		}
		for k, m := range pair {
			numbers[k] = reads.numbered(m, k, facets[k], numbers[k][:0])
		}
		for side := range pair {
			for n := range meetPlaces(pair, side, p.at, reads) {
				l := &reads.places[n]
				if !reads.unseen(n) ||
					segSegDistanceExceeds([2]r3.Vec{l.a, l.b}, [2]r3.Vec{from.a, from.b}, proofbound.AbsSumUpper(l.radius, from.radius, slack)) {
					continue
				}
				reads.see(n)
				if l.along && !through {
					set.along = true
					beside = append(beside, *l)
					if tooMany(n) {
						return fail()
					}
					continue
				}
				if len(joined) >= maxMeetPlaces {
					return fail()
				}
				if through && tooMany(n) {
					return fail()
				}
				joined = append(joined, *l)
			}
		}
		if pair[0].err != nil || pair[1].err != nil {
			return fail()
		}
	}
	if hopeless {
		return fail()
	}
	for i := range asked {
		a := &asked[i]
		if a.found == nil {
			var found *placeSearch
			if found, steps = search(a.n, steps); steps > maxMeetSteps {
				return fail()
			}
			a.found = found
		}
		alone.add(*a.found)
	}
	set.places = joined[1:]
	return set, beside, alone, true
}

// nearPlace appends to found the facets whose boxes, grown by their own bound, come to the place l about at.
func (m *cornerMesh) nearPlace(found []int, at r3.Vec, l meetPlace) []int {
	m.reach = max(m.reach, l.radius)
	lo := r3.Vec{X: min(l.a.X, l.b.X), Y: min(l.a.Y, l.b.Y), Z: min(l.a.Z, l.b.Z)}
	hi := r3.Vec{X: max(l.a.X, l.b.X), Y: max(l.a.Y, l.b.Y), Z: max(l.a.Z, l.b.Z)}
	return m.overlaps(found, growBox([2]r3.Vec{at.Add(lo), at.Add(hi)}, l.radius))
}

// meetPlaces lists the places, by their index in reads, of the creases of operand side among the facets near the corner. A
// facet of the other operand has none with a crease when planes keep its face clear of a face of that crease. A metered pass
// reads them all before the first, for its charge not to depend on where the caller stops.
func meetPlaces(pair [2]*cornerMesh, side int, at r3.Vec, reads *placeReads) iter.Seq[int] {
	if !pair[side].metered {
		return func(yield func(int) bool) { readPlaces(pair, side, at, reads, yield) }
	}
	places := reads.found[:0]
	readPlaces(pair, side, at, reads, func(n int) bool {
		places = append(places, n)
		return true
	})
	reads.found = places
	pair[side].spend(rimCornerWork + len(places))
	return slices.Values(places)
}

// readPlaces hands visit the places meetPlaces lists, reading each when it comes to it, until visit reports false.
func readPlaces(pair [2]*cornerMesh, side int, at r3.Vec, reads *placeReads, visit func(n int) bool) {
	other := pair[1-side].bm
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
					facet := reads.facets[1-side][i]
					// Most facets near a corner lie away from the edge.
					if !edge.touches(other, facet) {
						continue
					}
					key := placeKey{side, [3]int{edge.facets[0], edge.facets[1], facet}}
					if l, ok := readPlace(pair, key, edge.verts, at); ok {
						reads.first = append(reads.first, reads.firstLike(edges[:k], edge.facets, z, len(reads.places)))
						reads.places, reads.searches = append(reads.places, l), append(reads.searches, nil)
						edge.places[z] = len(reads.places)
					}
				}
				if place := edge.places[z]; place > 0 && !visit(place-1) {
					return
				}
			}
		}
	}
}

// readPlace reads the place of the crease edge verts with the facet of the other operand that key names, about at. The edge
// must touch the facet (creaseEdge.touches).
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
	l, ok := meetPlaceOf(pair, side, key.facets, verts, at, by)
	if !ok || isClear(f) || isClear(t) || capsKeepOff(pair, side, key.facets, by) {
		return meetPlace{}, false
	}
	l.along = staysAlong(pair, l, by)
	return l, true
}

// staysAlong reports that the held crease of l lies within the bounds of the wall facets[2] from end to end, so the bounds
// alone do not tell where the true one passes through.
func staysAlong(pair [2]*cornerMesh, l meetPlace, by meetReading) bool {
	m, wall := pair[l.side].bm, pair[1-l.side].bm
	a, b := m.Verts[l.verts[0]], m.Verts[l.verts[1]]
	n, ok := wall.Norms[l.facets[2]].Vec().Normalize()
	corner := TriCorners(wall, l.facets[2])[0]
	slack := 4 * cornerSlack * (largestCoordinate(a) + largestCoordinate(b) + largestCoordinate(corner))
	near := proofbound.AbsSumUpper(max(by.vert(m, l.verts[0]), by.vert(m, l.verts[1])), by.slab(wall, l.facets[2]), slack)
	return ok && math.Abs(n.Dot(a.Sub(corner))) <= near && math.Abs(n.Dot(b.Sub(corner))) <= near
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
func touches(a, b *[2]r3.Vec, d float64) bool {
	return a[0].X <= b[1].X+d && b[0].X <= a[1].X+d && a[0].Y <= b[1].Y+d && b[0].Y <= a[1].Y+d && a[0].Z <= b[1].Z+d && b[0].Z <= a[1].Z+d
}

// openNear reports whether the mesh ends at an edge of facets that comes to the place l about at. A face may end there too.
func (m *cornerMesh) openNear(facets []int, at r3.Vec, l meetPlace) bool {
	slack := cornerSlack * largestCoordinate(at)
	if m.closed == nil && !m.metered && m.bm.Owner != nil {
		m.closed = make([]bool, len(m.bm.Tris))
	}
	for _, f := range facets {
		if m.closed != nil && m.closed[f] {
			continue
		}
		tri, twins := m.bm.Tris[f], 0
		for k := range 3 {
			if _, ok := m.twin(f, k); ok {
				twins++
				continue
			}
			a, b := m.bm.Verts[tri[k]], m.bm.Verts[tri[(k+1)%3]]
			if m.err != nil || !segSegDistanceExceeds([2]r3.Vec{at.Add(l.a), at.Add(l.b)}, [2]r3.Vec{a, b},
				proofbound.AbsSumUpper(l.radius, m.bm.FacetBound[f], slack)) {
				return true
			}
		}
		if m.closed != nil {
			m.closed[f] = twins == 3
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
	l.whole, l.span = l.radius, [2]r3.Vec{a, b}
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
	// depth is how many balls it was made from, one from the other.
	depth int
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
	left, _, _ := trueParts(pair, places, p, charged, nil, func(b meetBall) float64 { return b.far }, func(top meetBall) bool {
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
// done reports that enough accepted it or that none is left, and steps is how many balls were taken before. With
// shared it goes on only until that has its count.
func trueParts(pair [2]*cornerMesh, places []meetPlace, p *rimPoint, charged bool, shared *sharedCurve, size func(meetBall) float64,
	enough func(top meetBall) bool) (left []meetBall, steps int, done bool) {
	by := decidedReading
	if charged {
		by = chargedReading
	}
	type facetKey struct {
		side, facet int
		surface     TrueSurface
	}
	known := map[facetKey]pieceSlab{}
	slack := 4 * cornerSlack * largestCoordinate(p.at)
	read := func(side, f int, planes [2]TrueSurface) pieceSlab {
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
		heldAt := func(center r3.Vec) slab { return slab{normal: unit, height: unit.Dot(corner.Sub(center)), half: half} }
		s := func(center r3.Vec, reach float64) slab {
			held := heldAt(center)
			if !ok {
				return held
			}
			thin, ok := exact(center, proofbound.AbsSumUpper(reach, move))
			if thin.half = proofbound.AbsSumUpper(thin.half, move); ok && thin.half < held.half {
				return thin
			}
			return held
		}
		piece := pieceSlab{at: s, held: heldAt, surface: surface, half: half, exact: exact}
		known[key] = piece
		return piece
	}
	ends := make([][]creaseEnd, len(places))
	for i, l := range places {
		ends[i] = pair[l.side].creaseEnds(l, p.at)
	}
	reaches := make([]float64, len(places))
	for i, l := range places {
		reaches[i] = l.reach()
	}
	var queue meetBalls
	push := func(place, depth int, center r3.Vec, radius float64) {
		far := proofbound.AbsSumUpper(center.Len()*(1+cornerSlack), radius)
		ball := meetBall{place: place, center: center, radius: radius, far: min(far, reaches[place]), depth: depth}
		ball.size = size(ball)
		queue.push(ball)
	}
	surfaces := make([][3]pieceSlab, len(places))
	for i, l := range places {
		sides := [3]int{l.side, l.side, 1 - l.side}
		for k, f := range l.facets {
			o, q := (k+1)%3, (k+2)%3
			surfaces[i][k] = read(sides[k], f, [2]TrueSurface{pair[sides[o]].surfaceOf(l.facets[o]), pair[sides[q]].surfaceOf(l.facets[q])})
		}
		push(i, 0, l.a.Add(l.b).Scale(0.5), proofbound.AbsSumUpper(l.b.Sub(l.a).Len()/2*(1+cornerSlack), l.radius, slack))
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
			s[k] = surface.at(top.center, top.radius)
			if missed = math.Abs(s[k].height) > proofbound.AbsSumUpper(s[k].half, top.radius)*(1+cornerSlack); missed {
				break
			}
		}
		if missed || pastEnd(ends[top.place], s, top) {
			continue
		}
		if enough(top) {
			queue.push(top)
			done = true
			break
		}
		if shared != nil && shared.add(surfaces[top.place], ends[top.place], top) {
			queue.push(top)
			break
		}
		center, radius, ok := planesMeet([3]r3.Vec{s[0].normal, s[1].normal, s[2].normal},
			[3]float64{s[0].height, s[1].height, s[2].height}, [3]float64{s[0].half, s[1].half, s[2].half})
		if ok && center.Len() > proofbound.AbsSumUpper(radius, top.radius)*(1+cornerSlack) {
			continue
		}
		if ok && radius <= top.radius/2 {
			push(top.place, top.depth+1, top.center.Add(center), radius)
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
			push(top.place, top.depth+1, top.center.Add(foot).Add(along.Scale(way)), part)
		}
	}
	pair[0].spend(step)
	return queue, step, done || len(queue) == 0
}

// pieceSlab gives the slab a facet's true piece lies in near a point: at, the thinner of the slab held, of half width half,
// and the one of the surface (TrueSurface.near), which exact gives where a surface is known.
type pieceSlab struct {
	at      func(center r3.Vec, reach float64) slab
	held    func(center r3.Vec) slab
	surface TrueSurface
	half    float64
	exact   func(center r3.Vec, reach float64) (slab, bool)
}

// steady reports that the held slab stays the same about every ball that holds a point of b, but for a rounding of its height
// below an eighth of its half width. The center of such a ball lies within 2 radii of b's, and the slab's half width holds
// 4·cornerSlack times the way to the facet's corner already.
func (s *pieceSlab) steady(b meetBall) bool {
	return 0x1p-48*(b.center.Len()+2*b.radius) <= s.half/8
}

// sharedCurve counts how many balls that are not pinned the search of one place goes through at least, taking the largest
// ball first until one is pinned. It tells where the wall lies on the same surface as a face of the crease, for the three
// pieces then share a stretch of a curve, and the search can only divide it.
//
// Take a ball b of radius r and the line its slabs of the crease's two surfaces share, and let T be how far b holds a tube
// of the line's width around it to either side of its middle. In each plane square to the line within T, one surface lies on
// opposite sides of the two faces of its own slab, and so does the other, so the two meet there, by the theorem of Poincaré
// and Miranda. Keep one such point for each of those planes. least checks that no later step drops a kept point x:
//
//   - A later ball b' that holds x has a radius r' ≤ 3r/4, so its center lies within r + r' ≤ 7r/4 of b's. It need not lie
//     in b.
//   - The exact slab of a cylinder is at most r/16 thick at b, so ρ − 2r ≥ 8r there, and at b' ρ' − 2r' ≥ ρ − r − 3r' is
//     more than 6r. So the surface still has a slab, and its part for the bend is less than at b. The parts for rounding
//     grow with the way to the center alone: the whole slab grows less than 4 times. At b it is at most a quarter of the held
//     slab, so at b' the exact slab is still the thinner one, and the held slab is not read.
//   - The held slab of a plane may be read, but it is the same about every ball (steady), and the exact plane lies in its
//     middle half all over b. So x lies in both.
//   - x lies on the crease's two surfaces, so in their exact slabs. The wall is the same cylinder as one of them, or a plane
//     that lies within cornerSlack times p's largest coordinate of it all over b. x lies as near to the wall then, and the
//     slab of a plane is at least 4 times that thick, wherever its center is. The two planes need not share a curve.
//   - The balls that shrinking and dividing give hold all points their ball and the three slabs share, so x.
//   - All of b lies before the faces that end the crease, x too. Their normals turn by less than 1/3 on the way to b', so
//     pastEnd reads the same side and keeps b'.
//
// So the pinned balls that come of b hold every kept point. Each covers at most twice the pinned radius of the line, so T
// over that radius is the least number of them, and a ball is divided in two, so one less is the least number of balls that
// are not pinned. Balls of one depth do not come of one another, and their numbers add up.
//
// A straight line all three pieces share, such as where a round face runs into a flat one along its axis, needs less
// (onLine). It is one line for every ball: it lies in the held slabs, which do not change, and nearer to the exact surfaces
// than half their slabs' least width at any center. So no step drops a point of it that lies
// before the faces that end the crease, however round a surface is, and all its points in b before those faces are kept.
type sharedCurve struct {
	// at is the corner.
	at            r3.Vec
	pinned, slack float64
	// taken counts the balls at each depth, and sure adds up the least numbers of those at that depth.
	taken, sure [maxSharedDepth + 1]int
	// steps is the count, and enough the one add stops at.
	steps, enough int
}

// sharedSteps is how many balls that are not pinned the search of l alone goes through at least, or 0 where it cannot tell.
// It stops counting at more than enough.
func sharedSteps(pair [2]*cornerMesh, l meetPlace, p *rimPoint, enough int) int {
	c := &sharedCurve{at: p.at, pinned: p.rim * 0x1p-10, slack: cornerSlack * largestCoordinate(p.at), enough: enough}
	trueParts(pair, []meetPlace{l}, p, false, c, func(b meetBall) float64 { return b.radius }, p.pinned)
	return c.steps
}

// maxSharedDepth is how deep sharedCurve reads balls. Past a few divisions the numbers hardly grow.
const maxSharedDepth = 5

// add takes the ball b, which is not pinned, and reports that the count is done.
func (c *sharedCurve) add(pieces [3]pieceSlab, ends []creaseEnd, b meetBall) bool {
	if b.depth > maxSharedDepth || b.depth == 0 && !mayShare(pieces) {
		return true
	}
	c.taken[b.depth]++
	if least := c.least(pieces, ends, b); least > 0 {
		c.sure[b.depth] += least
		total := c.sure[b.depth]
		for _, n := range c.taken[:b.depth] {
			total += n
		}
		c.steps = max(c.steps, total)
	}
	return c.steps > c.enough
}

// mayShare reports whether the three pieces can share a stretch least counts: the wall is one surface with a face of the
// crease, or two of the three are planes.
func mayShare(pieces [3]pieceSlab) bool {
	planes := 0
	for _, piece := range pieces {
		switch {
		case piece.surface.Plane != nil:
			planes++
		case piece.surface.Cylinder == nil:
			return false
		}
	}
	return planes >= 2 || pieces[0].surface.same(pieces[2].surface) || pieces[1].surface.same(pieces[2].surface)
}

// least is the least number of balls that are not pinned the search goes through from b on, b among them, or 0.
func (c *sharedCurve) least(pieces [3]pieceSlab, ends []creaseEnd, b meetBall) int {
	if !(b.radius > c.pinned) || !(c.pinned > 0) {
		return 0
	}
	if half := c.onLine(pieces, ends, b); half > 0 {
		return c.balls(half)
	}
	// The surfaces must be so flat about b that their own slabs, not the held ones, are read about every later ball too.
	flat := b.radius / 16
	var s [3]slab
	for k, piece := range pieces {
		if piece.surface.Plane == nil && piece.surface.Cylinder == nil || piece.exact == nil {
			return 0
		}
		var ok bool
		if s[k], ok = piece.exact(b.center, b.radius); !ok || s[k].half > flat {
			return 0
		}
		if piece.surface.Plane != nil {
			if planeGap(s[k], piece.held(b.center), b.radius) > piece.half/2 || !piece.steady(b) {
				return 0
			}
		} else if s[k].half > piece.half/4 {
			return 0
		}
	}
	onWall := func(k int) bool {
		if pieces[k].surface.Cylinder != nil {
			return pieces[k].surface.same(pieces[2].surface)
		}
		if pieces[2].surface.Plane == nil {
			return false
		}
		// Planes that differ by less than the slack of their slabs count as one.
		return planeGap(s[k], s[2], b.radius) <= c.slack
	}
	if !onWall(0) && !onWall(1) {
		return 0
	}
	for _, e := range ends {
		// All of b must lie before the end, which must cross the crease steeply enough to do so about every smaller ball.
		g, ok := e.surface(b.center, b.radius)
		sin := g.normal.Dot(e.into)
		if !ok || !e.simple || g.half > flat || math.Abs(sin) < 0.5 || -g.height*math.Copysign(1, sin) < proofbound.AbsSumUpper(g.half, b.radius) {
			return 0
		}
	}
	foot, _, tube, ok := slabLine([3]slab{s[0], s[1], s[0]})
	// As a share of the radius no square overflows.
	off := proofbound.DivUpper(proofbound.AbsSumUpper(foot.Len()*(1+cornerSlack), tube), b.radius)
	if !ok || !(off < 1) {
		return 0
	}
	return c.balls(b.radius * math.Sqrt((1-off)*(1+off)))
}

// balls is the least number of balls that are not pinned a ball comes to that holds kept points along 2·half of a line.
func (c *sharedCurve) balls(half float64) int {
	return max(int(min(math.Ceil(half*(1-0x1p-20)/(c.pinned*(1+0x1p-20))), 1<<30))-1, 0)
}

// minLineSine is the least sine between two planes for onLine to read the line they share.
const minLineSine = 0x1p-4

// onLine returns half the length of the stretch in b of a straight line that all three pieces share, or 0. The line is
// where two exact planes among them cross. It must lie within slack of each exact surface and in the middle half of each
// held slab all along the stretch, and before the ends, which must be planes.
func (c *sharedCurve) onLine(pieces [3]pieceSlab, ends []creaseEnd, b meetBall) float64 {
	var planes []slab
	for _, piece := range pieces {
		if piece.surface.Plane == nil {
			continue
		}
		s, ok := piece.exact(b.center, b.radius)
		if !ok {
			return 0
		}
		planes = append(planes, s)
	}
	if len(planes) < 2 {
		return 0
	}
	last := planes[len(planes)-1]
	foot, along, _, ok := slabLine([3]slab{planes[0], last, planes[0]})
	off := foot.Len() / b.radius
	if !ok || planes[0].normal.Cross(last.normal).Len() < minLineSine || !(off < 1) {
		return 0
	}
	to := b.radius * math.Sqrt((1-off)*(1+off)) * (1 - 0x1p-20)
	from := -to
	for _, e := range ends {
		if e.plane == nil {
			return 0
		}
		s, ok := e.surface(b.center, b.radius)
		if !ok {
			return 0
		}
		// The points before the end have side·(normal·x − height) ≥ half, more than they need.
		side := math.Copysign(1, s.normal.Dot(e.into))
		at, rate := side*(s.normal.Dot(foot)-s.height)-s.half, side*s.normal.Dot(along)
		switch cut := -at / rate; {
		case math.Abs(rate) < minEndSine:
			return 0
		case rate > 0:
			from = max(from, cut)
		default:
			to = min(to, cut)
		}
	}
	if !(from < to) {
		return 0
	}
	x, y := foot.Add(along.Scale(from)), foot.Add(along.Scale(to))
	// A plane is farthest from the stretch at one of its ends.
	within := func(s slab, by float64) bool {
		return math.Abs(s.normal.Dot(x)-s.height) <= by && math.Abs(s.normal.Dot(y)-s.height) <= by
	}
	for _, piece := range pieces {
		if !within(piece.held(b.center), piece.half/2) || !piece.steady(b) || !piece.surface.holdsLine(c.at.Add(b.center), x, y) {
			return 0
		}
	}
	for _, s := range planes {
		if !within(s, c.slack) {
			return 0
		}
	}
	return (to - from) / 2
}

// holdsLine reports whether the stretch from x to y, relative to at, lies on the cylinder s, as near as its slab tells at any
// center. It holds for any plane, which onLine reads itself, and for no other surface.
func (s TrueSurface) holdsLine(at, x, y r3.Vec) bool {
	if s.Cylinder == nil {
		return s.Plane != nil
	}
	axis, ok := s.Cylinder.Axis.Normalize()
	// Wherever it is read, the slab is at least 8·cornerSlack·size thick to either side. The rounding here is less than
	// cornerSlack·size/8 for a stretch that does not lie much farther off than size.
	size := largestCoordinate(s.Cylinder.Origin) + s.Cylinder.Radius
	if !ok || !(largestCoordinate(at)+x.Len()+y.Len() <= 4*size) {
		return false
	}
	away := func(v r3.Vec) r3.Vec {
		from := at.Add(v).Sub(s.Cylinder.Origin)
		return from.Sub(axis.Scale(from.Dot(axis)))
	}
	p, q, slack := away(x), away(y), cornerSlack*size
	// Between its ends the stretch comes nearer to the axis by at most the square of half its lean over the radius.
	return math.Abs(p.Len()-s.Cylinder.Radius) <= slack && math.Abs(q.Len()-s.Cylinder.Radius) <= slack &&
		q.Sub(p).Len() <= math.Sqrt(slack)*math.Sqrt(s.Cylinder.Radius)
}

// planeGap is how far a point of the middle plane of s within reach of the origin can lie from the middle plane of t.
func planeGap(s, t slab, reach float64) float64 {
	side := math.Copysign(1, s.normal.Dot(t.normal))
	return math.Abs(s.height-side*t.height) + s.normal.Sub(t.normal.Scale(side)).Len()*reach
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
	// simple reports a plane or a cylinder, and plane is the plane.
	simple bool
	plane  *SourcePlane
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
		s := m.surfaceOf(end)
		if surface, ok := s.near(at); ok {
			ends = append(ends, creaseEnd{at: bm.Verts[v].Sub(at), into: into, surface: surface, simple: s.Plane != nil || s.Cylinder != nil, plane: s.Plane})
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
