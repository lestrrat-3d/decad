package meshbool

import (
	"context"
	"math"
	"sync"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// LateSurface is a bound on how far apart a held mesh and its true boundary lie that is read only when somebody asks for
// it (agent-docs/faceted-vertex-bounds-design.md §3.2.6). The answer depends on the operation alone, never on who asks.
type LateSurface struct {
	mu    sync.Mutex
	read  func(ctx context.Context) (float64, int, error) // nil once bound and work hold the answer
	bound float64
	// work is what the reading took, with that of the operands' own bounds it asked for.
	work int
	// capped says that the reading may take maxNearWork at most.
	capped bool
}

// Bound is the bound, or +Inf where there is none. Its only error is that of ctx, and the next call then reads again.
func (l *LateSurface) Bound(ctx context.Context) (float64, error) {
	bound, _, err := l.answer(ctx)
	return bound, err
}

func (l *LateSurface) answer(ctx context.Context) (float64, int, error) {
	l.mu.Lock()
	defer l.mu.Unlock()
	if l.read != nil {
		bound, work, err := l.read(ctx)
		if err == nil {
			// A stopped reading may hold what it gave up with, so nothing is kept and the next call reads again.
			err = ctx.Err()
		}
		if err != nil {
			return 0, 0, err
		}
		l.bound, l.work, l.read = bound, work, nil
	}
	return l.bound, l.work, nil
}

// Capped reports that the bound takes little work to read, whatever the operation that gave it.
func (l *LateSurface) Capped() bool { return l != nil && l.capped }

// Moved is l after a map that stretches a length by at most stretch and moves the surfaces apart by at most by.
func (l *LateSurface) Moved(stretch, by float64) *LateSurface {
	if l == nil {
		return nil
	}
	return &LateSurface{capped: l.capped, read: func(ctx context.Context) (float64, int, error) {
		bound, work, err := l.answer(ctx)
		return proofbound.AbsSumUpper(proofbound.ProductUpper(bound, stretch), by), work, err
	}}
}

// lateRim is what the late reading needs of one operation's rim.
type lateRim struct {
	op            OperationKind
	worst, raised float64 // as surfaceNear takes them
	rest          float64 // the largest bound of a segment that is not shallow
	segs          []lateSegment
	corners       []lateCorner
	// capped says that the bound may be read under maxNearWork only (lateSurface).
	capped bool
}

// lateSegment is a segment whose crossing line can lie much farther off than the two surfaces: thin is the sum of its
// facets' bounds.
type lateSegment struct {
	s         [2]r3.Vec
	rim, thin float64
}

// lateCorner is a corner that moved at most moved, with the segments that end there.
type lateCorner struct {
	at    r3.Vec
	moved float64
	segs  []lateSegment
}

// stub is the part of segment s of the corner that the reading of the corner takes.
func (c *lateCorner) stub(s lateSegment) [2]r3.Vec {
	return [2]r3.Vec{c.at, c.at.Add(s.s[0].Add(s.s[1]).Scale(0.5).Sub(c.at).Scale(0.25))}
}

// newLateRim keeps the rim for the late reading, or returns nil where it cannot lower a bound: no operand has a late
// bound of its own, and the segment with the largest bound is not shallow.
func newLateRim(pair [2]*cornerMesh, segs []rimSegment, points []rimPoint, worst, raised float64) *lateRim {
	thin := func(s *rimSegment) float64 {
		return proofbound.AbsSumUpper(pair[0].bm.FacetBound[s.facet[0]], pair[1].bm.FacetBound[s.facet[1]])
	}
	shallow := false
	for i := range segs {
		shallow = shallow || segs[i].rim == worst && !segs[i].fixed && worst > 2*thin(&segs[i])
	}
	late := [2]*LateSurface{pair[0].bm.Late, pair[1].bm.Late}
	if !shallow && late == [2]*LateSurface{} {
		return nil
	}
	l := &lateRim{op: pair[0].op, worst: worst, raised: raised}
	// Two unmoved operands of which one gives the bound itself, or has one that is not capped, are read without the cap.
	l.capped = pair[0].bm.DecidedBound != nil || pair[1].bm.DecidedBound != nil ||
		!shallow && (late[0] == nil || late[0].capped) && (late[1] == nil || late[1].capped)
	keep := func(s *rimSegment) lateSegment {
		return lateSegment{s: [2]r3.Vec{s.p[0].Vec(), s.p[1].Vec()}, rim: s.rim, thin: thin(s)}
	}
	for i := range segs {
		if s := &segs[i]; !s.fixed && s.rim > 2*thin(s) {
			l.segs = append(l.segs, keep(s))
		} else {
			l.rest = max(l.rest, s.rim)
		}
	}
	for i := range points {
		if p := &points[i]; p.corner {
			c := lateCorner{at: p.at, moved: p.moved}
			for _, s := range p.segs {
				c.segs = append(c.segs, keep(&segs[s]))
			}
			l.corners = append(l.corners, c)
		}
	}
	return l
}

// lateSurface is the late counterpart of surfaceBound, or nil where it could not say less. fixed is the largest bound of
// a rim point that no segment of the rim bounds. In a flush pair every rim point counts at its own published bound, since
// a point an in-plane contact placed holds a bound that no reading of the rim replaces.
func (bm *BoolMesh) lateSurface(other *BoolMesh, kept []KeptFacet, rims map[string]float64, fixed float64, flush bool) *LateSurface {
	l := bm.Corners.late
	if l == nil {
		return nil
	}
	rest, away := max(l.rest, fixed), [2]float64{}
	for i := range kept {
		f := &kept[i]
		side := side01([2]bool{!f.Second})
		away[side] = max(away[side], f.Delta)
		for k, beta := range f.Beta {
			// A corner that raises neither figure it could reach needs no look-up.
			if beta <= away[side] && (beta <= rest || !flush && f.Keys[k] != "") {
				continue
			}
			if _, rim := rims[f.Keys[k]]; f.Keys[k] == "" || rim && flush {
				rest = max(rest, beta)
			} else if !rim {
				away[side] = max(away[side], beta)
			}
		}
	}
	held, own := [2]*BoolMesh{bm.compact(), other.compact()}, [2]*LateSurface{bm.Late, other.Late}
	held[0].patches, held[1].patches = bm.patches, other.patches
	if l.capped || flush {
		return &LateSurface{capped: true, read: func(ctx context.Context) (float64, int, error) {
			return l.readNear(ctx, held, own, away, rest)
		}}
	}
	return &LateSurface{read: func(ctx context.Context) (float64, int, error) {
		if ok, err := outward(ctx, held); err != nil || !ok {
			return math.Inf(1), 0, err
		}
		bound, charge := rest, workLimit(ctx, maxReadWork)
		var pair [2]*cornerMesh
		for k := range held {
			w, err := held[k].whole(ctx)
			if err != nil {
				return math.Inf(1), 0, ctx.Err()
			}
			w.patches = held[k].patches // surfaceMost raises Surface to them.
			far := away[k]
			// A capped bound is not read here: this reading answers as if there were none.
			if own[k] != nil && !own[k].capped {
				late, err := own[k].Bound(ctx)
				if err != nil {
					return 0, 0, err
				}
				far = min(far, late)
			}
			if w.Surface > 0 {
				far = min(far, w.Surface)
			}
			bound = max(bound, far)
			pair[k] = &cornerMesh{ctx: ctx, bm: w, charge: charge, op: l.op, late: true}
			pair[k].spend(wholeWork * len(w.Tris))
			pair[k].measure()
		}
		bound = l.bound(pair, bound)
		if pair[0].err != nil || pair[1].err != nil {
			bound = math.Inf(1)
		}
		return bound, 0, ctx.Err()
	}}
}

// outward reports that both held meshes enclose a positive signed volume. The side test of a late reading takes each
// facet's normal to leave its operand, and no check proves that of a mesh with one closed shell: an inward one swaps inside
// and outside, which can give a bound that is too small. It reads the sign of the whole mesh only, so one inward shell
// among several is left to topobuild.RequireShellWinding (agent-docs/faceted-vertex-bounds-design.md §3.2.6). Its
// only error is that of ctx.
func outward(ctx context.Context, held [2]*BoolMesh) (bool, error) {
	for _, m := range held {
		if ok, err := facesOutward(ctx, m); err != nil || !ok {
			return false, err
		}
	}
	return true, nil
}

// maxNearWork bounds the work of one capped reading and of the operands' own capped readings below it. Past it there is no
// bound. The work is counted, not timed, so the answer is the same on every machine.
const maxNearWork = 2 << 20

// readNear is the capped reading. It takes in only the facets near the rim (cornerMesh.readNear), and asks no operand for a
// bound that is not capped.
func (l *lateRim) readNear(ctx context.Context, held [2]*BoolMesh, own [2]*LateSurface, away [2]float64, rest float64) (float64, int, error) {
	work := 0
	charge := func(n int) error {
		if work += n; work > maxNearWork {
			return errAlongWork
		}
		return ctx.Err()
	}
	// The sign of each operand's volume reads every facet, so it is charged first: past the cap it is not read.
	if charge(len(held[0].Tris)+len(held[1].Tris)) != nil {
		return math.Inf(1), work, ctx.Err()
	}
	if ok, err := outward(ctx, held); err != nil || !ok {
		return math.Inf(1), work, err
	}
	bound := rest
	for k, o := range own {
		far := away[k]
		if o.Capped() {
			late, took, err := o.answer(ctx)
			if err != nil {
				return 0, 0, err
			}
			if charge(took) != nil {
				return math.Inf(1), work, ctx.Err()
			}
			far = min(far, late)
		}
		if held[k].Surface > 0 {
			far = min(far, held[k].Surface)
		}
		bound = max(bound, far)
	}
	var pair [2]*cornerMesh
	for k, m := range held {
		pair[k] = &cornerMesh{ctx: ctx, bm: m, charge: charge, op: l.op, late: true}
	}
	if windows := l.windows(bound); len(windows) > 0 {
		for _, m := range pair {
			m.readNear(windows)
			m.measure()
		}
		if pair[0].err == nil && pair[1].err == nil {
			bound = l.bound(pair, bound)
		}
	}
	if pair[0].err != nil || pair[1].err != nil {
		bound = math.Inf(1)
	}
	return bound, work, ctx.Err()
}

// windows lists a box around each segment and corner that bound may read, large enough for most of its searches. It is empty
// where bound reads none.
func (l *lateRim) windows(least float64) [][2]r3.Vec {
	reach := func(around, thin float64) float64 { return 1.8 * (around + 17*thin) }
	var out [][2]r3.Vec
	for _, s := range l.segs {
		out = append(out, segmentBox(s.s, reach(s.rim, s.thin)))
	}
	for _, c := range l.corners {
		around := proofbound.AbsSumUpper(c.moved, l.worst, 2*cornerSlack*largestCoordinate(c.at))
		if min(l.raised, proofbound.AbsSumUpper(around, c.moved)) <= least {
			continue
		}
		for _, s := range c.segs {
			out = append(out, segmentBox(c.stub(s), reach(around, s.thin)))
		}
	}
	return out
}

// bound is the largest surface distance along the rim and at its corners, and at least least. It gives up with +Inf where a
// segment gains nothing, for the whole then gains nothing either.
func (l *lateRim) bound(pair [2]*cornerMesh, least float64) float64 {
	for _, s := range l.segs {
		// The kept parts of the two facets away from the rim lie within the facets' own bounds.
		near := max(s.thin, partBound(pair, s.s, s.rim, s.thin, lateHalves))
		if near >= s.rim && s.rim == l.worst {
			return math.Inf(1)
		}
		least = max(least, min(near, s.rim))
	}
	for _, c := range l.corners {
		around := proofbound.AbsSumUpper(c.moved, l.worst, 2*cornerSlack*largestCoordinate(c.at))
		near := min(l.raised, proofbound.AbsSumUpper(around, c.moved)) // As in surfaceNear.
		for _, s := range c.segs {
			if near <= least {
				break
			}
			// A window around any segment from the corner holds the corner's own.
			near = min(near, partBound(pair, c.stub(s), around, s.thin, 0))
		}
		least = max(least, near)
	}
	return least
}

// lateHalves is how often partBound halves a segment.
const lateHalves = 3

// partBound bounds how far apart the two surfaces lie within around of the segment s, by the readings of a crease
// (creaseReader) in windows a few times thin wide.
func partBound(pair [2]*cornerMesh, s [2]r3.Vec, around, thin float64, halves int) float64 {
	best, _ := segmentBound(pair, s, around, thin, true, 1.5*thin, 0)
	for _, room := range [4]float64{4, 2, 8, 16} {
		if best <= 2*thin || pair[0].err != nil || pair[1].err != nil {
			return best
		}
		best = min(best, cellBound(pair, s, around, room*thin))
	}
	if best <= 2*thin || halves == 0 {
		return best
	}
	mid := s[0].Add(s[1]).Scale(0.5)
	return min(best, max(partBound(pair, [2]r3.Vec{s[0], mid}, around, thin, halves-1),
		partBound(pair, [2]r3.Vec{mid, s[1]}, around, thin, halves-1)))
}

// disjointBelow reports that no point within wide of the segment's middle lies below a plane of a and one of b at once, held
// or true: the two planes face each other across a gap. A point below a plane of a set lies at most the plane's over above
// it, and a true one at most delta more, for delta the sum of both sets'. With n and m the two normals, h and k the heights
// and x such a point, (n+m)·x ≤ h + k + over + over + delta, while (n+m)·x ≥ −|n+m|·wide.
func disjointBelow(a, b []segPlane, delta, wide float64) bool {
	for _, x := range a {
		for _, y := range b {
			slack := 16 * cornerSlack * (math.Abs(x.height) + math.Abs(y.height) + wide)
			if x.height+y.height+x.over+y.over+delta+slack < -(x.normal.Add(y.normal).Len()+cornerSlack)*wide {
				return true
			}
		}
	}
	return false
}
