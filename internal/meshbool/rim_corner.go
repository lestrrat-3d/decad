package meshbool

import (
	"cmp"
	"context"
	"math"
	"slices"
	"sync"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// rimSegment is one contact segment that cuts a facet pair: its ends with their
// exact keys, the facet of each operand, and the bound of its own crossing line.
// fixed marks a segment whose ends a source record bounds.
type rimSegment struct {
	p     [2]proof.Xpt
	key   [2]string
	facet [2]int
	rim   float64
	// near is the smaller bound lowerClearRims states for the ends, rim where there is none.
	near  float64
	fixed bool
	// inside[k][e] marks end e as strictly inside facet[k], on none of its edges.
	inside [2][2]bool
}

// insideFacets reads rimSegment.inside from the exact classification of a segment that crosses both facets.
func insideFacets(c TriContact) [2][2]bool {
	return [2][2]bool{{!c.P0OnA, !c.P1OnA}, {!c.P0OnB, !c.P1OnB}}
}

// rimPoint is a point where rim segments end, with the bound it takes.
type rimPoint struct {
	// near is rim with the segments' near bounds in place of their own.
	near   float64
	key    string
	at     r3.Vec
	segs   []int
	rim    float64
	corner bool
	// moved is how far a corner lies at most from the true one: rim without the bound of its segments' lines.
	moved float64
	// pierced is the optional tighter distance to the true corner. Only an admitted raise may use it.
	pierced float64
	// decided is how far a corner lies at most from the one of the solid the result states: rim without the move the gap
	// tolerance gave an operand.
	decided float64
	// runs holds what pierceBound proved on each crease through a corner it decided, and nothing where meetBound decided
	// it or a crease has no proof.
	runs []pierceRun
	// joined remembers what joinedPlaces found, and own what ownParts did.
	joined *joinedSet
	own    *ownRead
}

// runsAlong reports that joinedPlaces met a crease that runs along a facet of the other operand.
func (p *rimPoint) runsAlong() bool { return p.joined != nil && p.joined.set.along }

// cornerBound is a corner's bound, as stated and as decided (rimPoint).
type cornerBound struct{ rim, decided float64 }

// pierceRun is pierceBound's proof on one crease: the true corner lies within w of a point of the held crease a length at
// most t from the held one, along edges with the directions dirs. t and w are the decided ones.
type pierceRun struct {
	t, w float64
	dirs []r3.Vec
}

// reachOf is how far the true corner of p lies at most from the held one along the unit way e, either way. turn is how far
// e may be off. A crease's run is shorter along e than its length where its edges turn away from e; the larger of the
// creases' figures counts, and never more than the decided bound, which is the answer where p has no proof.
func (p *rimPoint) reachOf(e r3.Vec, turn, slack float64, charge func(n int) error) (float64, error) {
	if len(p.runs) == 0 {
		return p.decided, nil
	}
	reach := 0.0
	for _, run := range p.runs {
		if err := charge(len(run.dirs)); err != nil {
			return 0, err
		}
		along := 0.0
		for _, u := range run.dirs {
			along = max(along, math.Abs(e.Dot(u)))
		}
		along = min(1, proofbound.AbsSumUpper(along, turn, cornerSlack))
		reach = max(reach, proofbound.AbsSumUpper(proofbound.ProductUpper(run.t, along), run.w, slack))
	}
	return min(reach, p.decided), nil
}

// cornerSlack covers the rounding of the float directions and distances
// pierceBound reads, relative to 1 and to the largest coordinate.
const cornerSlack = 0x1p-44

// looseCorner is how many times its segments' own bound a pierced corner may state before its places are read too.
const looseCorner = 2

// vagueCorner is the part of the smaller operand's size past which a corner's bound counts as no bound.
const vagueCorner = 0.125

// rimCornerWork is what a bounded pass charges for one segment's exact edge
// tests, and for one round of a crease's reading.
const rimCornerWork = 64

// settleRimCorners bounds the points where the rim turns from one source face
// to another (agent-docs/faceted-vertex-bounds-design.md §3.2.1). A segment's own
// bound is the distance to its crossing line and says nothing about movement along
// it. It calls raise with each point's bound, and reports whether a corner has
// none it can prove, or one too large to use (vagueCorner): such a corner keeps its segments' bound, and the result is
// left to Verify. A corner on a crease that runs along a facet keeps that bound too but is not reported. Points in settled hold a bound of their own. charge, when set,
// meters a bounded pass's work and storage before each is used. It states ma.Corners.Bound (surfaceNear).
func settleRimCorners(ctx context.Context, ma, mb *BoolMesh, segs []rimSegment, settled map[string]float64, op OperationKind,
	raise func(key string, rim float64) error, charge func(n int) error) (bool, error) {
	worst := 0.0
	for _, s := range segs {
		worst = max(worst, s.rim)
	}
	metered := charge != nil
	if worst == 0 {
		if !metered {
			ma.Corners.late = newLateRim([2]*cornerMesh{{bm: ma, op: op}, {bm: mb, op: op}}, nil, nil, 0, 0)
		}
		return false, nil
	}
	if !metered {
		charge = func(int) error { return nil }
	}
	if err := charge(rimCornerWork * len(segs)); err != nil {
		return false, err
	}
	points := rimPoints(segs, settled)
	var along []AlongPoint
	pair := [2]*cornerMesh{{ctx: ctx, bm: ma, charge: charge, metered: metered, op: op}, {ctx: ctx, bm: mb, charge: charge, metered: metered, op: op}}
	corners, unproven, misses, vague := false, false, 0, vagueCorner*min(ma.diagonal(), mb.diagonal())
	for i := range points {
		p := &points[i]
		if p.rim == 0 {
			// The point lies on the exact planes of all its facets.
			continue
		}
		var faces [2][]int
		fixed := true
		for _, s := range p.segs {
			fixed = fixed && segs[s].fixed
			for k, m := range pair {
				faces[k] = m.appendFacesAt(faces[k], &segs[s], k, p)
			}
		}
		if fixed || len(faces[0]) == 1 && len(faces[1]) == 1 {
			ma.SkippedCorner = ma.SkippedCorner || fixed
			continue
		}
		most := [2]float64{pair[0].reach, pair[1].reach}
		pair[0].reach, pair[1].reach = 0, 0
		// Every crease through the point must pierce the other operand.
		bound, ok := cornerBound{}, len(faces[0]) <= 2 && len(faces[1]) <= 2
		var runs []pierceRun
		for k := range pair {
			if ok && len(faces[k]) == 2 {
				var b cornerBound
				var run pierceRun
				b, run, ok = pierceBound(pair[k], pair[1-k], segs, p, k)
				runs = append(runs, run)
				bound = cornerBound{max(bound.rim, b.rim), max(bound.decided, b.decided)}
			}
		}
		// The places also give the smaller bound where the pierce rule divides by a small angle.
		off := nearPatch(pair, p, p.rim)
		if off {
			ok = false
		}
		if !off && (!ok || bound.rim > looseCorner*p.rim) && misses < maxMeetMisses {
			met, found := meetBound(pair, p)
			if !found && !p.runsAlong() {
				misses++
			}
			if found && (!ok || met.rim < bound.rim) {
				bound, ok, runs = met, true, nil
			}
			if ok && bound.rim > vague && !p.runsAlong() {
				misses++
			}
		}
		rests := !off && (!ok || bound.rim > vague) && p.runsAlong() && restsOn(pair, segs, p, faces)
		if !off && nearPatch(pair, p, max(pair[0].reach, pair[1].reach, bound.rim)) {
			off, ok, rests = true, false, false
		}
		if reach := max(pair[0].reach, pair[1].reach, bound.rim); reach > 0 {
			ma.Corners.reaches = append(ma.Corners.reaches, CornerReach{p.at, reach})
		}
		pair[0].reach, pair[1].reach = max(most[0], pair[0].reach), max(most[1], pair[1].reach)
		if err := cmp.Or(pair[0].err, pair[1].err); err != nil {
			return false, err
		}
		if !ok || bound.rim > vague {
			p.near = p.rim
			// No place is stated for a corner on a crease that runs along a facet, unless the crease rests on the other's
			// surface: the corner then keeps its segments' bound. Ma.Along bounds how far apart the surfaces lie there
			// when that is first read (AlongRead).
			if off || p.runsAlong() {
				along = append(along, AlongPoint{At: p.at, Rim: p.rim, Rests: rests})
			} else {
				unproven = true
			}
			continue
		}
		if !metered && len(runs) == 1 && bound.rim > 0 {
			if tight := pierceSurfaceBound(pair, p.at, bound.rim); tight < bound.rim {
				p.pierced = tight
			}
		}
		p.near = max(p.near, bound.rim)
		p.rim, p.moved, p.decided, p.corner, corners = max(p.rim, bound.rim), bound.rim, bound.decided, true, true
		p.runs = runs
	}
	exact := func(bm *BoolMesh) bool {
		return !slices.ContainsFunc(bm.FacetBound, func(b float64) bool { return b != 0 })
	}
	if exact(ma) && exact(mb) {
		along = nil // The held solids are the true ones, so their corners are too.
	}
	if len(along) > 0 {
		var err error
		if ma.Along, err = lateAlongRead(ctx, ma, mb, op, along); err != nil {
			return false, err
		}
	}
	if !corners {
		if !metered {
			ma.Corners.late = newLateRim(pair, segs, points, worst, 0)
		}
		if ma.Corners.near != nil {
			for _, p := range points {
				ma.Corners.near[p.key] = p.near
			}
		}
		return unproven, nil
	}
	coarse, err := raisePassed(pair, points, segs, raise, charge)
	if err != nil {
		return false, err
	}
	ma.Corners.Bound = surfaceNear(pair, points, worst, coarse)
	if !metered {
		ma.Corners.late = newLateRim(pair, segs, points, worst, coarse)
	}
	return unproven, cmp.Or(pair[0].err, pair[1].err)
}

// diagonal is the length of the diagonal of the box around the mesh.
func (bm *BoolMesh) diagonal() float64 {
	if len(bm.Boxes) == 0 {
		return 0
	}
	lo, hi := bm.Boxes[0][0], bm.Boxes[0][1]
	for _, b := range bm.Boxes {
		lo = r3.Vec{X: min(lo.X, b[0].X), Y: min(lo.Y, b[0].Y), Z: min(lo.Z, b[0].Z)}
		hi = r3.Vec{X: max(hi.X, b[1].X), Y: max(hi.Y, b[1].Y), Z: max(hi.Z, b[1].Z)}
	}
	return hi.Sub(lo).Len()
}

// rimPoints groups the segments' ends by point, in key order.
func rimPoints(segs []rimSegment, settled map[string]float64) []rimPoint {
	// The segments of closed rims have as many points as segments, and two of them meet at each point.
	index := make(map[string]int, len(segs))
	points := make([]rimPoint, 0, len(segs))
	pairs := make([]int, 2*len(segs))
	for s, seg := range segs {
		for e, key := range seg.key {
			if _, ok := settled[key]; ok {
				continue
			}
			k, ok := index[key]
			if !ok {
				k = len(points)
				index[key] = k
				point := rimPoint{key: key, at: seg.p[e].Vec()}
				if len(pairs) > 0 {
					point.segs, pairs = pairs[:0:2], pairs[2:]
				}
				points = append(points, point)
			}
			points[k].segs = append(points[k].segs, s)
			points[k].rim = max(points[k].rim, seg.rim)
			points[k].near = max(points[k].near, seg.near)
		}
	}
	slices.SortFunc(points, func(a, b rimPoint) int { return cmp.Compare(a.key, b.key) })
	return points
}

// raisePassed records every point's bound. A corner that moved may have passed
// the points near it, and the rim or corner they stood for is then the moved
// corner. Such a point takes its distance to the corner plus the corner's bound,
// or less where alongRim can follow the rim past it or trueCorner places the corner.
// It returns the largest bound before the optional pierce tightening for the surface proof's fallback.
// charge meters each point a corner's window reads, since the windows can overlap.
func raisePassed(pair [2]*cornerMesh, points []rimPoint, segs []rimSegment, raise func(key string, rim float64) error, charge func(n int) error) (float64, error) {
	slices.SortFunc(points, func(a, b rimPoint) int { return cmp.Or(cmp.Compare(a.at.X, b.at.X), cmp.Compare(a.key, b.key)) })
	largest := 0.0
	for _, p := range points {
		largest = max(largest, p.rim)
	}
	// passed lists for each point the corners that may have passed it farther than its own bound reaches.
	type pass struct {
		corner int
		near   float64
		apart  bool
	}
	passed := make([][]pass, len(points))
	index := make(map[string]int, len(points))
	for i, p := range points {
		index[p.key] = i
	}
	for i, c := range points {
		if !c.corner {
			continue
		}
		slack := cornerSlack * largestCoordinate(c.at)
		window := proofbound.AbsSumUpper(c.moved, largest, slack)
		for _, step := range [2]int{-1, 1} {
			for k := i + step; k >= 0 && k < len(points) && math.Abs(points[k].at.X-c.at.X) <= window; k += step {
				if err := charge(1); err != nil {
					return 0, err
				}
				slack := max(slack, cornerSlack*largestCoordinate(points[k].at))
				away := points[k].at.Sub(c.at).Len() + slack
				if points[k].corner {
					apart, err := cornersApart(&points[i], &points[k], away, slack, charge)
					if err != nil {
						return 0, err
					}
					if apart {
						// Each corner of the stated solid keeps to its own side of the gap, so neither passed the other.
						continue
					}
				}
				if away <= proofbound.AbsSumUpper(c.moved, points[k].rim, 2*slack) {
					along, err := alongRim(points, index, segs, i, k, charge)
					if err != nil {
						return 0, err
					}
					near := min(along, proofbound.AbsSumUpper(away, c.moved))
					// Passes past a point's near bound count toward the figure lowerClearRims states; those within its
					// bound change nothing else.
					if near > points[k].rim || pair[0].bm.Corners.near != nil && near > points[k].near {
						passed[k] = append(passed[k], pass{corner: i, near: near})
					}
				}
			}
		}
	}
	type ball struct {
		at     r3.Vec
		within float64
		found  bool
	}
	corners := map[int]ball{}
	raises := make([]struct {
		before, after float64
		maySlide      bool
	}, len(points))
	for k, passes := range passed {
		p := &points[k]
		for i := range passes {
			ps := &passes[i]
			ps.apart = piercedPassApart(&points[ps.corner], p)
			raises[k].maySlide = raises[k].maySlide || !ps.apart && ps.near > p.rim
		}
		raised, before := 0.0, 0.0
		// A corner is placed only while what it can raise the point to is more than the others did.
		slices.SortStableFunc(passes, func(a, b pass) int { return cmp.Compare(b.near, a.near) })
		for _, ps := range passes {
			if ps.near <= raised {
				break
			}
			c := &points[ps.corner]
			off := p.at.Sub(c.at)
			slack := cornerSlack * max(largestCoordinate(c.at), largestCoordinate(p.at))
			near := ps.near
			placed, read := corners[ps.corner]
			// A pass beneath the old maximum can still contribute after tightening. It needs no new place read.
			if near > before && !read && !leftFarOff(ownParts(pair, segs, c), off, near) {
				placed.at, placed.within, placed.found = trueCorner(pair, c)
				if err := cmp.Or(pair[0].err, pair[1].err); err != nil {
					return 0, err
				}
				corners[ps.corner] = placed
			}
			if placed.found {
				near = min(near, proofbound.AbsSumUpper(off.Sub(placed.at).Len()+slack, placed.within))
			}
			before = max(before, near)
			if ps.apart {
				continue
			}
			if c.pierced > 0 {
				// This pass already uses the true corner as a witness. Its distance from this point is at most
				// the distance to the held corner plus the tighter enclosure's radius about that corner.
				near = min(near, proofbound.AbsSumUpper(off.Len(), slack, c.pierced))
			}
			raised = max(raised, near)
		}
		raises[k].before, raises[k].after = before, raised
	}
	coarse := 0.0
	for k, p := range points {
		r := raises[k]
		if stated := pair[0].bm.Corners.near; stated != nil {
			stated[p.key] = max(p.near, r.after)
		}
		// A possible pass still enters the slab read even where its tighter raise reaches only the point's floor.
		if p.corner || r.maySlide && r.before > p.rim {
			pair[0].bm.Corners.slide(p.at, p.corner)
		}
		if rim := max(p.rim, r.after); rim > 0 {
			if err := raise(p.key, rim); err != nil {
				return 0, err
			}
		}
		coarse = max(coarse, p.rim, r.before)
	}
	return coarse, nil
}

// piercedPassApart keeps the true corner outside the neighboring point's original ball.
func piercedPassApart(c, p *rimPoint) bool {
	if c.pierced <= 0 || proofbound.IsNonFinite(c.pierced) {
		return false
	}
	distance := p.at.Sub(c.at).Len()
	slack := cornerSlack * max(largestCoordinate(c.at), largestCoordinate(p.at))
	lower := math.Nextafter(distance-slack, math.Inf(-1))
	upper := proofbound.AbsSumUpper(c.pierced, p.rim)
	return !proofbound.IsNonFinite(lower) && !proofbound.IsNonFinite(upper) && lower > upper
}

// cornersApart reports that a plane across the way from corner c to corner k keeps their true places apart: away, the
// distance between the held points rounded up, is more than what the two reach along that way (reachOf). Balls that are
// apart prove it without reading a crease.
func cornersApart(c, k *rimPoint, away, slack float64, charge func(n int) error) (bool, error) {
	if away > proofbound.AbsSumUpper(c.decided, k.decided, 4*slack) {
		return true, nil
	}
	way := k.at.Sub(c.at)
	e, ok := way.Normalize()
	if !ok {
		return false, nil
	}
	turn := proofbound.DivUpper(slack, way.Len())
	from, err := c.reachOf(e, turn, slack, charge)
	if err != nil {
		return false, err
	}
	to, err := k.reachOf(e, turn, slack, charge)
	if err != nil {
		return false, err
	}
	return away > proofbound.AbsSumUpper(from, to, 4*slack), nil
}

// leftFarOff reports that one of balls, about a corner, reaches as far as near from the point at off beside the corner.
// trueCorner's ball holds the balls ownParts left, so it then reaches as far and leaves near as it is.
func leftFarOff(balls []meetBall, off r3.Vec, near float64) bool {
	return slices.ContainsFunc(balls, func(b meetBall) bool { return (off.Sub(b.center).Len()+b.radius)*(1-cornerSlack) >= near })
}

// alongRim follows at least minRimWalk segments from a corner before it gives up, and goes on until it has walked
// rimWalkReach times the distance that decides the bound.
const (
	minRimWalk   = 64
	rimWalkReach = 2
)

// alongRim bounds how far the true rim passes from point k, which the corner c may have passed, or returns +Inf. Let e
// point from c to k. The true corner lies within c's bound R of c. Where it lies as far along e as k does, it is at most
// R from k too. Where it lies short of k, the true rim runs from it past k: alongRim follows the segments from c through
// k to a point surely beyond k, and the true rim crosses the plane through k across e on the faces of one of them. That
// crossing is within the segment's bound of its line, so at most the distance from k to the line plus the bound, over the
// cosine of the angle between the line and e (agent-docs/faceted-vertex-bounds-design.md §3.2.1).
func alongRim(points []rimPoint, index map[string]int, segs []rimSegment, c, k int, charge func(n int) error) (float64, error) {
	none := math.Inf(1)
	corner, at := points[c], points[k].at
	e, ok := at.Sub(corner.at).Normalize()
	if points[k].corner || !ok {
		return none, nil
	}
	slack := cornerSlack * largestCoordinate(corner.at)
	// The walk ends once it passes k, which takes about k's distance from the corner, k's bound and the corner's. The
	// limit is a length, so it does not depend on how finely the rim is divided.
	reach := rimWalkReach * proofbound.AbsSumUpper(at.Sub(corner.at).Len(), points[k].rim, corner.moved, slack)
	for _, s := range corner.segs {
		node, passed, worst := c, false, proofbound.AbsSumUpper(corner.moved, slack)
		for steps, walked := 0, 0.0; steps < minRimWalk || walked <= reach; steps++ {
			if err := charge(1); err != nil {
				return none, err
			}
			seg := segs[s]
			start, finish := seg.p[0].Vec(), seg.p[1].Vec()
			walked += finish.Sub(start).Len()
			line, ok := finish.Sub(start).Normalize()
			// Rounding the ends moves the line by slack there, and turns it by that over its length.
			slack := max(slack, cornerSlack*max(largestCoordinate(start), largestCoordinate(finish), largestCoordinate(at)))
			turn := proofbound.DivUpper(slack, finish.Sub(start).Len())
			cos := math.Abs(line.Dot(e)) - cornerSlack - turn
			if !ok || cos <= 0.5 {
				break
			}
			away := at.Sub(start)
			off := away.Cross(line).Len() + slack + away.Len()*(turn+cornerSlack)
			worst = max(worst, proofbound.DivUpper(proofbound.AbsSumUpper(off, seg.rim), cos))
			end := 0
			if seg.key[0] == points[node].key {
				end = 1
			}
			next, known := index[seg.key[end]]
			if !known || next == c {
				break
			}
			node = next
			q := points[node]
			passed = passed || node == k
			// c may have passed q as well, unless their bounds keep them apart.
			if passed && q.at.Sub(at).Dot(e) > proofbound.AbsSumUpper(q.rim, 2*slack, cornerSlack*q.at.Sub(at).Len()) &&
				q.at.Sub(corner.at).Len() > proofbound.AbsSumUpper(corner.moved, q.rim, 2*slack) {
				return worst, nil
			}
			if len(q.segs) != 2 {
				break
			}
			s = q.segs[0] + q.segs[1] - s
		}
	}
	return none, nil
}

func largestCoordinate(v r3.Vec) float64 { return max(math.Abs(v.X), math.Abs(v.Y), math.Abs(v.Z)) }

// appendFacesAt appends to faces the source faces of operand side that an end of
// segment s touches: its facet's own, and the neighbour's across every edge of
// the facet the end lies on. The end is the one at p.
func (m *cornerMesh) appendFacesAt(faces []int, s *rimSegment, side int, p *rimPoint) []int {
	bm, f, end := m.bm, s.facet[side], 0
	if p.key == s.key[1] {
		end = 1
	}
	if !slices.Contains(faces, bm.trueFace(f)) {
		faces = append(faces, bm.trueFace(f))
	}
	if s.inside[side][end] {
		return faces
	}
	for k := range 3 {
		// Most edges run inside a source face and add nothing, so the lookup comes before the exact test.
		t, ok := m.twin(f, k)
		if ok && !slices.Contains(faces, bm.trueFace(t)) && !bm.clearOfEdgeLine(f, k, p.at) && bm.onEdgeLine(f, k, s.p[end]) {
			faces = append(faces, bm.trueFace(t))
		}
	}
	return faces
}

// trueFace numbers the true face that facet t is a part of (TrueFace).
func (bm *BoolMesh) trueFace(t int) int { return bm.faceOf(bm.Src[t]) }

// faceOf is the true face that source face src is part of.
func (bm *BoolMesh) faceOf(src int) int {
	if f, ok := bm.TrueFace[src]; ok {
		return f
	}
	return src
}

// clearOfEdgeLine reports whether at, an exact point rounded to floats, is proven off the line of facet f's edge k, which
// spares onEdgeLine. at and the edge's vertices lie within 2⁻⁵³ of their exact values relative to the largest coordinate
// size, so a component of the float cross product of the edge u and the offset v is off by less than
// 2⁻⁴⁹·size·(|u| + |v|). The slack doubles that and adds a term for underflow; a non-finite value proves nothing.
func (bm *BoolMesh) clearOfEdgeLine(f, k int, at r3.Vec) bool {
	tri := bm.Tris[f]
	a, b := bm.Verts[tri[k]], bm.Verts[tri[(k+1)%3]]
	u, v := b.Sub(a), at.Sub(a)
	size := max(largestCoordinate(a), largestCoordinate(b), largestCoordinate(at))
	return largestCoordinate(u.Cross(v)) > 0x1p-48*size*(largestCoordinate(u)+largestCoordinate(v))+0x1p-1000
}

// onEdgeLine reports whether x, a point of facet f, lies on the line of its edge k.
func (bm *BoolMesh) onEdgeLine(f, k int, x proof.Xpt) bool {
	tri := bm.Tris[f]
	a, b := bm.Xverts[tri[k]], bm.Xverts[tri[(k+1)%3]]
	c := proof.Xcross(proof.Xsub(b, a), proof.Xsub(x, a))
	return c.X.Sign() == 0 && c.Y.Sign() == 0 && c.Z.Sign() == 0
}

// capPair is what separatedCaps found: the two caps' source faces, one of each operand.
type capPair struct {
	src [2]int
	ok  bool
}

// cornerMesh is one operand with the tree of its facet boxes, each grown by the
// facet's own bound, and its creases, both built on first use.
type cornerMesh struct {
	// distance is offPlane's run of facet pair distance tests.
	distance DistanceRun
	ctx      context.Context //nolint:containedctx // the replay edge table meters its reads against it
	bm       *BoolMesh
	tree     *BoxTree
	// split stands for tree on an unmetered mesh that has only searched it (branch).
	split   *splitTree
	creases map[creaseVertex][]int
	op      OperationKind
	// normals remembers unitNormal by facet, surfaces surfaceOf, and edges creaseEdges.
	normals  map[int]r3.Vec
	surfaces map[int]TrueSurface
	edges    map[int][]creaseEdge
	// loaded says loadSurfaces has run.
	loaded bool
	// closed marks the facets openNear found twins for on all three edges. A metered pass has none marked: it
	// would have to charge the storage, and each read of a replayed operand.
	closed []bool
	// reads is the first operand's scratch space of joinedPlaces.
	reads *placeReads
	// apart is the first operand's record of meetClear by a facet of each operand.
	apart  map[[2]int]bool
	charge func(n int) error
	// metered says charge can refuse, so every pass must charge the same work.
	metered bool
	// late, on the first operand, lets segmentWithin use disjointBelow, which only a late reading may.
	late bool
	// caps is the first operand's record of separatedCaps.
	caps *capPair
	// err is the first refusal of charge or of the replay edge table. The mesh
	// reads as having no twin facets after it, and settleRimCorners returns it.
	err error
	// gate guards the parity mesh and the surface tables, which fill as they are read, where workers share the operands.
	gate *sync.Mutex
	// edgeOn, when set, has contains ask the tree instead of the parity index (treeParity), for an operand of which
	// indexesAll holds.
	edgeOn *[3]edgeOnLines
	// twins, when set, stands for the operand's metered edge table (ownTwins).
	twins map[[2]int]int
	// reach is the largest reach near and nearPlace were asked for.
	reach float64
	// size is the operand's diagonal and coarsest its largest facet bound, once measured is set (measure).
	size, coarsest float64
	measured       bool
	// whole holds the whole-face bounds for nearWhole, and wholeExtra the largest excess over the facet bounds.
	whole      []float64
	wholeExtra float64
	// beside is what nearSegment last found.
	beside segFacets
	// part, when set, stands for the tree of all facets (readNear), window is the one of its windows last read, and anchors
	// serves containsNear.
	part    *nearFacets
	window  int
	anchors sideAnchors
}

func (m *cornerMesh) spend(n int) {
	if m.err == nil {
		m.err = m.charge(n)
	}
}

// twin is TwinFacet through whichever edge table the operand carries.
func (m *cornerMesh) twin(f, k int) (int, bool) {
	if m.err != nil {
		return 0, false
	}
	if m.bm.Owner != nil {
		return m.bm.TwinFacet(f, k)
	}
	if m.twins != nil {
		tri := m.bm.Tris[f]
		t, ok := m.twins[[2]int{tri[(k+1)%3], tri[k]}]
		return t, ok && t != f
	}
	t, ok, err := m.bm.twinFacetReplay(m.ctx, f, k)
	m.err = err
	return t, ok && err == nil
}

// overlaps appends to dst the facets whose boxes, grown by their own bound, meet box. After a refused charge it finds none,
// builds nothing and visits nothing. In a pass that can be replayed the first charge also pays for as many nodes.
func (m *cornerMesh) overlaps(dst []int, box [2]r3.Vec) []int { return m.overlapsWithin(dst, box, nil) }

// overlapsWithin is overlaps that leaves out the facets whose grown boxes within misses, where it is not nil.
func (m *cornerMesh) overlapsWithin(dst []int, box [2]r3.Vec, within *slabBox) []int {
	if m.part != nil {
		return m.partOverlaps(dst, box, within)
	}
	// A metered pass may be replayed, so it builds the whole tree at once.
	if m.tree == nil && !m.metered {
		m.branch()
	} else {
		m.plant()
	}
	if m.err != nil {
		return dst
	}
	paid := 0
	if m.metered {
		paid = rimCornerWork
	}
	if m.spend(rimCornerWork); m.err != nil {
		return dst
	}
	if m.tree == nil {
		dst, m.err = m.split.appendWithin(dst, box, within, paid, m.charge)
		return dst
	}
	dst, m.err = m.tree.appendWithinPaid(dst, box, within, paid, m.charge)
	return dst
}

// branch readies split, or tree where an earlier pass left a whole one over the same boxes, for a first search of an
// unmetered mesh. It charges what plant charges.
func (m *cornerMesh) branch() {
	if m.split != nil {
		return
	}
	if m.spend(16 * len(m.bm.Tris)); m.err != nil {
		return
	}
	boxes := m.bm.grownBoxes()
	switch {
	case m.bm.cornerTree != nil && slices.Equal(m.bm.cornerTree.tree.boxes, boxes):
		m.tree = m.bm.cornerTree
	case m.bm.cornerSplit != nil && slices.Equal(m.bm.cornerSplit.tree.boxes, boxes):
		m.split = m.bm.cornerSplit
	default:
		if m.ctx != nil {
			if m.err = m.ctx.Err(); m.err != nil {
				return
			}
		}
		m.split = newSplitTree(boxes)
		m.bm.cornerSplit = m.split
	}
}

// searched is tree, whole, or nil where m has neither built nor searched one.
func (m *cornerMesh) searched() *BoxTree {
	if m.split != nil {
		m.plant()
	}
	return m.tree
}

// measure fills size and coarsest on first use, or nothing where its charge is refused.
func (m *cornerMesh) measure() {
	if m.measured {
		return
	}
	if m.spend(2 * len(m.bm.Tris)); m.err != nil {
		return
	}
	m.size, m.measured = m.bm.diagonal(), true
	for _, by := range m.bm.FacetBound {
		m.coarsest = max(m.coarsest, by)
	}
}

// plant builds the tree on first use, or nothing where its charge is refused. An unmetered pass takes the one an
// earlier pass left on the operand when that indexes the same boxes.
func (m *cornerMesh) plant() {
	if m.tree != nil {
		return
	}
	if m.split != nil {
		m.finish(m.split) // branch has charged for the tree.
		return
	}
	if m.spend(16 * len(m.bm.Tris)); m.err != nil {
		return
	}
	boxes := m.bm.grownBoxes()
	if !m.metered && m.bm.cornerTree != nil && slices.Equal(m.bm.cornerTree.tree.boxes, boxes) {
		m.tree = m.bm.cornerTree
		return
	}
	if !m.metered && m.bm.cornerSplit != nil && slices.Equal(m.bm.cornerSplit.tree.boxes, boxes) {
		m.finish(m.bm.cornerSplit)
		return
	}
	if m.ctx == nil {
		tree := NewBoxTree(boxes)
		m.tree = &tree
	} else {
		// The build is paid for above, and stops with the caller.
		tree, err := newBoxTreeContext(m.ctx, boxes)
		if err != nil {
			m.err = err
			return
		}
		m.tree = &tree
	}
	if !m.metered {
		m.bm.cornerTree = m.tree
	}
}

// finish makes split's tree whole and takes it.
func (m *cornerMesh) finish(split *splitTree) {
	if m.ctx == nil {
		tree := NewBoxTree(split.tree.boxes) // No caller to stop for, so the whole build is the same tree.
		m.tree, m.bm.cornerTree = &tree, &tree
		return
	}
	tree, err := split.whole(m.ctx)
	if err != nil {
		m.err = err
		return
	}
	m.tree, m.bm.cornerTree = tree, tree
}

// grownBoxes is the box of each facet, grown by the facet's bound.
func (bm *BoolMesh) grownBoxes() [][2]r3.Vec {
	boxes := make([][2]r3.Vec, len(bm.Boxes))
	for t, b := range bm.Boxes {
		boxes[t] = growBox(b, bm.FacetBound[t])
	}
	return boxes
}

// near lists the facets that come within reach plus their own bound of at.
func (m *cornerMesh) near(at r3.Vec, reach float64) []int {
	return slices.DeleteFunc(m.boxesNear(at, reach), func(t int) bool { return !m.comesNear(t, at, reach) })
}

// nearWhole includes a planar face's trim even when it can reach beyond the facet bound.
func (m *cornerMesh) nearWhole(at r3.Vec, reach float64) ([]int, bool) {
	if m.bm.PlanarFull == nil && m.bm.SourceBound == nil {
		return m.near(at, reach), true
	}
	if m.whole == nil {
		m.whole = make([]float64, len(m.bm.Tris))
		for t, facet := range m.bm.FacetBound {
			whole := max(facet, m.bm.wholeBound(t))
			if m.bm.PlanarFull != nil {
				whole = max(whole, m.bm.PlanarFull[t])
			}
			if proofbound.IsNonFinite(whole) {
				m.wholeExtra = math.Inf(1)
				break
			}
			m.whole[t] = whole
			if whole > facet {
				m.wholeExtra = max(m.wholeExtra, proofbound.UpRound(whole-facet))
			}
		}
	}
	if proofbound.IsNonFinite(m.wholeExtra) {
		return nil, false
	}
	// The tree's boxes are grown by the facet bounds. A query grown by the largest missing reach finds every
	// additional candidate, and the per-facet whole bound excludes it only at the exact distance test.
	found := m.overlaps(nil, growBox([2]r3.Vec{at, at}, proofbound.AbsSumUpper(reach, m.wholeExtra)))
	return slices.DeleteFunc(found, func(t int) bool {
		return !m.comesNearBy(t, at, reach, m.whole[t])
	}), true
}

// boxesNear lists, among others, every facet near lists.
func (m *cornerMesh) boxesNear(at r3.Vec, reach float64) []int {
	m.reach = max(m.reach, reach)
	return m.overlaps(nil, growBox([2]r3.Vec{at, at}, reach))
}

// comesNear reports whether near lists facet t, one that boxesNear lists.
func (m *cornerMesh) comesNear(t int, at r3.Vec, reach float64) bool {
	return m.comesNearBy(t, at, reach, m.bm.FacetBound[t])
}

func (m *cornerMesh) comesNearBy(t int, at r3.Vec, reach, bound float64) bool {
	tri := TriCorners(m.bm, t)
	by := proofbound.AbsSumUpper(reach, bound, cornerSlack*largestCoordinate(at))
	return cornerWithin(at, tri, by) || !pointTriDistanceExceeds(at, tri, by)
}

// cornerWithin reports that a corner of tri lies closer to p than by. The float distance is within a few roundings of the
// true one, which the margin covers, and by is large enough for no square to underflow.
func cornerWithin(p r3.Vec, tri [3]r3.Vec, by float64) bool {
	if !(by > 0x1p-500) {
		return false
	}
	by *= 1 - 0x1p-40
	for _, c := range tri {
		if way := c.Sub(p); way.Dot(way) < by*by {
			return true
		}
	}
	return false
}

func growBox(b [2]r3.Vec, by float64) [2]r3.Vec {
	by += cornerSlack * (largestCoordinate(b[0]) + largestCoordinate(b[1]) + by)
	d := r3.Vec{X: by, Y: by, Z: by}
	return [2]r3.Vec{b[0].Sub(d), b[1].Add(d)}
}

// offCrease is how far from p a point lies that is within w of a crease through p, nearest to it at most t from p. The
// way from there to the point is square to the crease, up to the angle φ its edge directions dirs turn through: with one
// φ between the edges that meet there and one along the way from p, the two ways meet at a cosine of at most 2·sin φ.
func offCrease(t, w, slack float64, dirs []r3.Vec) float64 {
	turn := 0.0
	for i, e := range dirs {
		for _, u := range dirs[:i] {
			if e.Dot(u) <= 0 {
				return proofbound.AbsSumUpper(t, w, slack)
			}
			turn = max(turn, e.Cross(u).Len())
		}
	}
	cos := min(1, 2*turn+cornerSlack)
	return proofbound.AbsSumUpper(math.Sqrt(t*t+w*w+2*cos*t*w)*(1+0x1p-50), slack)
}

// pierceBound bounds the corner at p where a held crease of m, the edges between
// two of its source faces, pierces one face of other. side is m's index in a
// segment's facets.
//
// Let w be the largest bound of the crease's vertices near p, n the normals of
// the held facets of other near p, d their largest bound, and s the least n·e
// over those normals and the crease's edge directions e, all of one sign. The
// true crease runs within w of the held one, and the other's true face lies
// within d of its facets. Take the point q of the held crease a length t along it
// from p, and suppose a near facet has a point y with |y − q| < t·s. Then
//
//	(y − p)·n = (q − p)·n + (y − q)·n ≥ t·s − |y − q| > 0
//
// for every near normal n. The straight way from p to y leaves the solid at p and
// could reach its boundary again only against a normal, so there is no such y.
// Past t = (w + d)/s the true crease is therefore clear of the other's true
// boundary, on opposite sides at the two ends, and it crosses in between. The
// nearest point q of the held crease to the corner is then within t of p, and the way from q to the corner is square to
// the crease there, so the corner lies within √(t² + w²) of p where the crease is straight (offCrease).
//
// An operand the gap tolerance moved is decided against the moved solid, whose
// bounds leave out the move, and the bound stated takes the charged w and d.
func pierceBound(m, other *cornerMesh, segs []rimSegment, p *rimPoint, side int) (cornerBound, pierceRun, bool) {
	c, ok := m.creaseAt(segs, p, side)
	if !ok {
		return cornerBound{}, pierceRun{}, false
	}
	slack := cornerSlack * largestCoordinate(p.at)
	facets := make([]int, 0, len(p.segs))
	for _, s := range p.segs {
		facets = append(facets, segs[s].facet[1-side])
	}
	sense, ok := other.senseOf(facets, m.bm.Verts[c.b].Sub(m.bm.Verts[c.a]))
	if !ok {
		return cornerBound{}, pierceRun{}, false
	}
	// Each round reads the facets and the length of crease the last one's reach
	// takes in, until neither grows.
	was, reach, flat := -1.0, 0.0, true
	// After the first round facets holds what boxesNear lists, and within is the reach a facet must come to.
	within := 0.0
	for range 6 {
		run, ok := m.creaseAlong(p.at, c, reach)
		if !ok {
			return cornerBound{}, pierceRun{}, false
		}
		dirs := run.dirs
		if was >= 0 {
			// One near facet that the crease does not pass through the right way refuses the corner, so those are looked for
			// first: a reach that takes in much of the mesh always meets one.
			ahead := facets[:0]
			for _, f := range facets {
				if other.piercedBy(f, sense, dirs) {
					ahead = append(ahead, f)
				} else if other.comesNear(f, p.at, within) {
					return cornerBound{}, pierceRun{}, false
				}
			}
			facets = slices.DeleteFunc(ahead, func(f int) bool { return !other.comesNear(f, p.at, within) })
		}
		sin, d, charged := math.Inf(1), 0.0, 0.0
		for _, f := range facets {
			n, ok := other.bm.Norms[f].Vec().Normalize()
			if !ok {
				return cornerBound{}, pierceRun{}, false
			}
			least := math.Inf(1)
			for _, e := range dirs {
				least = min(least, sense*n.Dot(e))
			}
			sin = min(sin, least-cornerSlack)
			if sin <= 0 {
				return cornerBound{}, pierceRun{}, false
			}
			// A facet whose plane holds p stays within its slab about that plane.
			own := other.bm.FacetBound[f]
			if other.bm.planeHolds(f, p.at, n, slack) {
				own = other.bm.Slab(f)
			} else {
				flat = false
			}
			d, charged = max(d, min(own, other.bm.decidedFacetBound(f))), max(charged, own)
		}
		if tube, ok := m.creaseTube(p.at, c, run, reach, proofbound.AbsSumUpper(charged, slack), sin); ok {
			run.w, run.decided = min(run.w, tube), min(run.decided, tube)
		}
		reach = max(reach, proofbound.DivUpper(proofbound.AbsSumUpper(run.decided, d, slack), sin))
		if reach == was {
			stated := func(w, d float64) float64 {
				if flat && straight(dirs) {
					return flatPierce(sin, w, proofbound.AbsSumUpper(d, slack))
				}
				return offCrease(proofbound.DivUpper(proofbound.AbsSumUpper(w, d, slack), sin), w, slack, dirs)
			}
			proved := pierceRun{t: proofbound.DivUpper(proofbound.AbsSumUpper(run.decided, d, slack), sin), w: run.decided, dirs: dirs}
			return cornerBound{rim: stated(run.w, charged), decided: stated(run.decided, d)}, proved, true
		}
		if proofbound.IsNonFinite(reach) {
			return cornerBound{}, pierceRun{}, false
		}
		was = reach
		flat = true
		within = proofbound.AbsSumUpper(reach, run.decided, d, slack)
		facets = other.boxesNear(p.at, within)
	}
	return cornerBound{}, pierceRun{}, false
}

// piercedBy reports that pierceBound does not refuse facet f for its normal: every direction of dirs passes through it in
// the given sense.
func (m *cornerMesh) piercedBy(f int, sense float64, dirs []r3.Vec) bool {
	n, ok := m.bm.Norms[f].Vec().Normalize()
	if !ok {
		return false
	}
	least := math.Inf(1)
	for _, e := range dirs {
		least = min(least, sense*n.Dot(e))
	}
	return !(least-cornerSlack <= 0)
}

// planeHolds reports whether at is proven within by of the plane of facet f, whose unit normal rounds to n. A float height
// is off by the rounding of the way to the facet, so it decides only where that cannot change the answer.
func (bm *BoolMesh) planeHolds(f int, at, n r3.Vec, by float64) bool {
	t := TriCorners(bm, f)
	way := t[0].Sub(at)
	height, rounding := math.Abs(way.Dot(n)), cornerSlack*way.Len()
	if height > by+rounding {
		return false
	}
	if height+rounding <= by {
		return true
	}
	plane, ok := slabPlaneThrough(t[0], t[1], t[2])
	return ok && plane.farthestOf([3]r3.Vec{at, at, at}) <= by
}

// senseOf is the sign of dir against the normals of the facets at the corner, all of which the crease must pierce.
func (m *cornerMesh) senseOf(facets []int, dir r3.Vec) (float64, bool) {
	sense := 0.0
	for _, f := range facets {
		dot := m.bm.Norms[f].Vec().Dot(dir)
		if dot == 0 || dot*sense < 0 {
			return 0, false
		}
		sense = math.Copysign(1, dot)
	}
	return sense, true
}

// decidedVertexBound is VertexBound[v] without the move the gap tolerance gave the operand (DecidedBound).
func (bm *BoolMesh) decidedVertexBound(v int) float64 {
	if bm.DecidedBound == nil {
		return bm.VertexBound[v]
	}
	return min(bm.VertexBound[v], bm.DecidedBound[v])
}

// decidedFacetBound is FacetBound[f] over decidedVertexBound.
func (bm *BoolMesh) decidedFacetBound(f int) float64 {
	if bm.DecidedBound == nil {
		return bm.FacetBound[f]
	}
	t := bm.Tris[f]
	return min(bm.FacetBound[f], max(bm.decidedVertexBound(t[0]), bm.decidedVertexBound(t[1]), bm.decidedVertexBound(t[2])))
}

// straight reports whether the directions of a crease's edges agree to rounding.
func straight(dirs []r3.Vec) bool {
	return !slices.ContainsFunc(dirs, func(e r3.Vec) bool { return !(e.Sub(dirs[0]).Len() <= cornerSlack) })
}

// flatPierce is how far from p a point lies at most that is within w of a straight line through p and within d of a
// plane through p, where the sine of the angle between the two is at least sin.
func flatPierce(sin, w, d float64) float64 {
	cos := proofbound.UpRound(math.Sqrt(proofbound.UpRound(1 - sin*sin)))
	along := proofbound.DivUpper(proofbound.AbsSumUpper(proofbound.ProductUpper(d, cos), w), sin)
	return proofbound.UpRound(math.Hypot(d, along) * (1 + cornerSlack))
}

// creaseAt returns an edge through p, as its two vertices, and the two source
// faces it runs between.
func (m *cornerMesh) creaseAt(segs []rimSegment, p *rimPoint, side int) (crease, bool) {
	bm := m.bm
	for _, s := range p.segs {
		f := segs[s].facet[side]
		x := segs[s].p[0]
		if segs[s].key[1] == p.key {
			x = segs[s].p[1]
		}
		for k := range 3 {
			if t, ok := m.twin(f, k); ok && bm.trueFace(t) != bm.trueFace(f) && !bm.clearOfEdgeLine(f, k, p.at) && bm.onEdgeLine(f, k, x) {
				return crease{a: bm.Tris[f][k], b: bm.Tris[f][(k+1)%3],
					faces: facePair(bm.trueFace(f), bm.trueFace(t)), facets: [2]int{f, t}}, true
			}
		}
	}
	return crease{}, false
}

// crease is one edge a→b of an operand's mesh between two true faces, with a facet of each.
type crease struct {
	a, b          int
	faces, facets [2]int
}

func facePair(a, b int) [2]int { return [2]int{min(a, b), max(a, b)} }

// creaseVertex is a vertex on the crease between two source faces.
type creaseVertex struct {
	faces  [2]int
	vertex int
}

// creaseRun is a stretch of a crease: the directions of its edges, all in one sense, and its vertices' largest
// bound, as charged and without the operand's own move.
type creaseRun struct {
	dirs       []r3.Vec
	w, decided float64
	// edges counts the edges.
	edges int
}

// creaseTube bounds how far the true crease of run lies from its held edge near at, where run is one edge, or reports
// false. Its ends' bounds also count how far they slid along the crease, which moves no point of it off its line: every
// point between the true ends lies in the true pieces of both facets of the edge, so within their slabs, and two slabs
// that cross at a sine keep within a tube around the line their planes share. Where the walls
// meet at a small angle, rulingTube can bound it instead. The true ends lie within their bounds of the held ones. The tube
// therefore serves pierceBound where both held ends lie farther from at than their own bound and the
// reach the rule needs, for a wall bound of d and a least sine sin.
func (m *cornerMesh) creaseTube(at r3.Vec, c crease, run creaseRun, reach, d, sin float64) (float64, bool) {
	bm := m.bm
	if run.edges != 1 || bm.DecidedBound != nil {
		return 0, false
	}
	n, okN := bm.Norms[c.facets[0]].Vec().Normalize()
	u, okU := bm.Norms[c.facets[1]].Vec().Normalize()
	across := n.Cross(u).Len() - cornerSlack
	if !okN || !okU {
		return 0, false
	}
	size := max(largestCoordinate(at), largestCoordinate(bm.Verts[c.a]), largestCoordinate(bm.Verts[c.b]))
	tube := m.rulingTube(c, size)
	if across >= minCrossing {
		g, h := proofbound.AbsSumUpper(bm.rimSlab(c.facets[0]), cornerSlack*size), proofbound.AbsSumUpper(bm.rimSlab(c.facets[1]), cornerSlack*size)
		// The farthest point of the section, a parallelogram, is one of its corners.
		cos := min(1, math.Abs(n.Dot(u))+cornerSlack)
		tube = min(tube, proofbound.DivUpper(math.Sqrt(g*g+h*h+2*g*h*cos)*(1+cornerSlack), across))
	}
	if math.IsInf(tube, 1) {
		return 0, false
	}
	need := max(reach, proofbound.DivUpper(proofbound.AbsSumUpper(tube, d), sin))
	for _, v := range [2]int{c.a, c.b} {
		if away := bm.Verts[v].Sub(at).Len() * (1 - cornerSlack); !(away > proofbound.AbsSumUpper(need, bm.VertexBound[v], tube)) {
			return 0, false
		}
	}
	return tube, true
}

// rulingTube bounds how far the true crease lies from its held edge c where both walls run along one axis, two cylinders or a
// cylinder and a plane, and is infinite elsewhere. Seen along the axis, the points within the bounds of both surfaces make
// one patch at a tangency and two apart otherwise, and the connected crease keeps to one. Each of its points is then no
// farther sideways from its true end than the patch is wide, and the end no farther from the held one than its bound. The
// closer end counts, with how far the edge leans from the axis.
func (m *cornerMesh) rulingTube(c crease, size float64) float64 {
	bm := m.bm
	other, wall := m.surfaceOf(c.facets[0]), m.surfaceOf(c.facets[1])
	if wall.Cylinder == nil {
		other, wall = wall, other
	}
	if wall.Cylinder == nil {
		return math.Inf(1)
	}
	cyl := wall.Cylinder
	axis, ok := cyl.Axis.Normalize()
	if !ok {
		return math.Inf(1)
	}
	size = proofbound.AbsSumUpper(size, largestCoordinate(cyl.Origin), cyl.Radius)
	// The common points lie within half of height from the axis, measured along one way across it.
	var height, half float64
	switch {
	case other.Plane != nil:
		n, ok := other.Plane.normal()
		if !ok {
			return math.Inf(1)
		}
		o := dyadicVec(other.Plane.plane.o)
		size = proofbound.AbsSumUpper(size, largestCoordinate(o))
		height = math.Abs(n.Dot(cyl.Origin.Sub(o)))
		half = proofbound.AbsSumUpper(other.Plane.delta, 4*size*(math.Abs(n.Dot(axis))+cornerSlack))
	case other.Cylinder != nil:
		d := other.Cylinder
		turn, ok := d.Axis.Normalize()
		if !ok {
			return math.Inf(1)
		}
		size = proofbound.AbsSumUpper(size, largestCoordinate(d.Origin), d.Radius)
		way := d.Origin.Sub(cyl.Origin)
		apart := way.Cross(axis).Len()
		off := 4 * size * (turn.Cross(axis).Len() + cornerSlack)
		if !(apart > 2*off) {
			return math.Inf(1)
		}
		// Distances r and q from two axes a apart meet (r² − q² + a²)/2a along the way between them.
		height = math.Abs((cyl.Radius-d.Radius)*(cyl.Radius+d.Radius)/apart+apart) / 2
		r, q := proofbound.AbsSumUpper(cyl.Delta, off), proofbound.AbsSumUpper(d.Delta, off)
		moved := proofbound.AbsSumUpper(r*(2*cyl.Radius+r), q*(2*d.Radius+q), off*(2*apart+off))
		half = proofbound.AbsSumUpper(proofbound.DivUpper(moved, 2*(apart-off)), height*off/(apart-off)*2, off)
	default:
		return math.Inf(1)
	}
	slack := cornerSlack * size
	outer, inner := proofbound.AbsSumUpper(cyl.Radius, cyl.Delta, slack), max(0, cyl.Radius-cyl.Delta-slack)
	near, far := max(0, height-half), height+half
	most := (outer - near) * (outer + near) * (1 + cornerSlack)
	if !(most >= 0) {
		return math.Inf(1)
	}
	wide := 2 * math.Sqrt(most)
	if least := (inner - far) * (inner + far); least > 0 {
		wide = math.Sqrt(most) - math.Sqrt(least*(1-cornerSlack))
	}
	lean := bm.Verts[c.b].Sub(bm.Verts[c.a]).Cross(axis).Len() * (1 + cornerSlack)
	return proofbound.AbsSumUpper(min(bm.VertexBound[c.a], bm.VertexBound[c.b]), wide*(1+cornerSlack), 2*half, lean, 4*slack)
}

// creaseAlong follows the crease between faces through its edge a–b for at least
// reach past at both ways. It reports false where the crease ends or branches
// first.
func (m *cornerMesh) creaseAlong(at r3.Vec, c crease, reach float64) (creaseRun, bool) {
	bm := m.bm
	a, b := c.a, c.b
	first, ok := bm.Verts[b].Sub(bm.Verts[a]).Normalize()
	if !ok {
		return creaseRun{}, false
	}
	run, verts := creaseRun{dirs: []r3.Vec{first}, edges: 1}, []int{a, b}
	for _, way := range [2]struct {
		from, to int
		sense    float64
	}{{a, b, 1}, {b, a, -1}} {
		from, to := way.from, way.to
		for length := bm.Verts[to].Sub(at).Len(); length*(1-cornerSlack) <= reach; {
			next, ok := m.nextOnCrease(c.faces, from, to)
			if !ok {
				return creaseRun{}, false
			}
			from, to = to, next
			step := bm.Verts[to].Sub(bm.Verts[from])
			e, ok := step.Normalize()
			if !ok || to == way.from {
				return creaseRun{}, false
			}
			run.dirs, verts, run.edges = append(run.dirs, e.Scale(way.sense)), append(verts, to), run.edges+1
			length += step.Len()
		}
	}
	for _, v := range verts {
		run.w, run.decided = max(run.w, bm.VertexBound[v]), max(run.decided, bm.decidedVertexBound(v))
	}
	return run, true
}

func (m *cornerMesh) nextOnCrease(faces [2]int, from, at int) (int, bool) {
	if m.creases == nil {
		m.creases = map[creaseVertex][]int{}
		m.spend(3 * len(m.bm.Tris))
		for f, tri := range m.bm.Tris {
			for k := range 3 {
				t, ok := m.twin(f, k)
				if !ok || t < f || m.bm.trueFace(t) == m.bm.trueFace(f) {
					continue
				}
				u, v, pair := tri[k], tri[(k+1)%3], facePair(m.bm.trueFace(f), m.bm.trueFace(t))
				m.creases[creaseVertex{pair, u}] = append(m.creases[creaseVertex{pair, u}], v)
				m.creases[creaseVertex{pair, v}] = append(m.creases[creaseVertex{pair, v}], u)
			}
		}
	}
	ends := m.creases[creaseVertex{faces, at}]
	if len(ends) != 2 {
		return 0, false
	}
	if ends[0] == from {
		return ends[1], true
	}
	return ends[0], true
}
