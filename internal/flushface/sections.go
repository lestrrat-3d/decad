package flushface

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// This file decides whether two outlines on one cone keep their arrangement (agent-docs/shared-cone-join-design.md
// §5). The outlines are read in the plane across the axis, where the projection along the axis maps the cone one to
// one and never lengthens a distance.

// SectionEdge is one held outline edge, projected, between vertices VA and VB. W bounds how far its true counterpart
// lies from it. Side names the neighbour face across the edge. Section states that this neighbour's true surface cuts
// the cone in a plane section, or in a circle about the axis, so the edge's true counterpart lies in one plane. RA and
// RB bound how far a corner's true point lies from A and B, or are +Inf where the outline itself has to say.
type SectionEdge struct {
	VA, VB  int
	A, B    [2]float64
	W       float64
	RA, RB  float64
	Side    int
	Section bool
}

// sectionPieces caps the pieces that the near parts of two outlines are split into.
const sectionPieces = 1 << 12

// sectionChain is a longest run of edges with one neighbour, in walk order. A closed one has no corner.
type sectionChain struct {
	edges   []int
	section bool
	w       float64
}

// sectionCorner is a held corner and the radius its true point lies within.
type sectionCorner struct {
	at     [2]float64
	radius float64
}

type sectionOutline struct {
	edges   []SectionEdge
	chainOf []int
	chains  []sectionChain
	corners []sectionCorner
}

// SectionsClear reports whether outlines a and b on one cone cross each other in the true model exactly as the held
// ones do, and do cross. It proves five things and answers false when one of them stays open:
//
//   - Every corner of one outline stays farther from the other than both bounds together.
//   - The parts that come within their bounds fall into zones, and each zone holds one chain of a and one of b. Both
//     chains are plane sections.
//   - Each zone holds at most one held crossing, and it is a proper one.
//   - Two chains that share a zone cross in one or two zones.
//   - At least one zone holds a crossing. Outlines that are nested or apart are left undecided.
//
// Moving the held chains to the true ones keeps the number of crossings in a zone odd or even, since no chain ends in
// a zone. Two planes meet in a line, and a line meets the cone in at most two points. So a pair of chains with one or
// two odd zones crosses once in each of them, and in no even zone. Two chains on one common curve would overlap up to
// an end of one of them, and that end is a corner on the other outline, which the first point excludes.
func SectionsClear(budget *proofbound.WorkBudget, a, b []SectionEdge) (bool, error) {
	scale := 0.0
	for _, o := range [2][]SectionEdge{a, b} {
		for _, e := range o {
			if !finiteBound(e.W) {
				return false, nil
			}
			scale = max(scale, math.Abs(e.A[0]), math.Abs(e.A[1]), math.Abs(e.B[0]), math.Abs(e.B[1]))
		}
	}
	// The float distances below err by a few units in the last place of the coordinates.
	slack := scale * 0x1p-40
	if !finiteBound(slack) {
		return false, nil
	}
	oa, ok := newSectionOutline(a, slack)
	if !ok {
		return false, nil
	}
	ob, ok := newSectionOutline(b, slack)
	if !ok {
		return false, nil
	}
	for _, p := range [2][2]*sectionOutline{{oa, ob}, {ob, oa}} {
		apart, err := cornersClear(budget, p[0], p[1], slack)
		if err != nil || !apart {
			return false, err
		}
	}
	return zonesClear(budget, oa, ob, slack)
}

// newSectionOutline walks the edges into chains. ok is false when a vertex does not join exactly two edges.
func newSectionOutline(edges []SectionEdge, slack float64) (*sectionOutline, bool) {
	from := make(map[int]int, len(edges))
	into := make(map[int]int, len(edges))
	for k, e := range edges {
		if _, twice := from[e.VA]; twice {
			return nil, false
		}
		if _, twice := into[e.VB]; twice {
			return nil, false
		}
		from[e.VA], into[e.VB] = k, k
	}
	o := &sectionOutline{edges: edges, chainOf: make([]int, len(edges))}
	for k := range o.chainOf {
		o.chainOf[k] = -1
	}
	walk := func(first int) bool {
		c := sectionChain{section: edges[first].Section}
		for k, ok := first, true; ok && o.chainOf[k] < 0 && edges[k].Side == edges[first].Side; k, ok = from[edges[k].VB] {
			o.chainOf[k] = len(o.chains)
			c.edges = append(c.edges, k)
			c.w = max(c.w, edges[k].W)
		}
		o.chains = append(o.chains, c)
		_, ok := from[edges[c.edges[len(c.edges)-1]].VB]
		return ok
	}
	// Chains that start at a corner come first. What is left is closed.
	for k, e := range edges {
		prev, ok := into[e.VA]
		if !ok {
			return nil, false
		}
		if edges[prev].Side != e.Side && !walk(k) {
			return nil, false
		}
	}
	for k := range edges {
		if o.chainOf[k] < 0 && !walk(k) {
			return nil, false
		}
	}
	for k, e := range edges {
		prev := into[e.VA]
		if edges[prev].Side == e.Side {
			continue
		}
		r := max(e.RA, edges[prev].RB)
		if math.IsInf(r, 1) {
			r = o.cornerRadius(o.chains[o.chainOf[prev]], o.chains[o.chainOf[k]], slack)
		}
		o.corners = append(o.corners, sectionCorner{at: e.A, radius: r})
	}
	return o, true
}

// cornerRadius bounds how far the true corner between chain in, which ends at the held corner, and chain out, which
// starts there, lies from it. The true corner lies on both true chains, so it lies within the two widths' sum of a
// point of each. Within the distance r of the corner that this returns, less a width, each chain leaves the other for
// good: the point where it first gets r away is farther than the sum from the other's stretch.
func (o *sectionOutline) cornerRadius(in, out sectionChain, slack float64) float64 {
	sum := proofbound.AbsSumUpper(in.w, out.w, slack)
	back := make([][2][2]float64, 0, len(in.edges))
	for _, k := range slices.Backward(in.edges) {
		e := o.edges[k]
		back = append(back, [2][2]float64{e.B, e.A})
	}
	fore := make([][2][2]float64, 0, len(out.edges))
	for _, k := range out.edges {
		fore = append(fore, [2][2]float64{o.edges[k].A, o.edges[k].B})
	}
	for r, n := sum, 0; n < 48; r, n = r*1.5, n+1 {
		p, okP := stretch(back, r)
		q, okQ := stretch(fore, r)
		if !okP || !okQ {
			return math.Inf(1)
		}
		if apartFrom(p[len(p)-1][1], q, sum) && apartFrom(q[len(q)-1][1], p, sum) {
			return proofbound.AbsSumUpper(r, sum)
		}
	}
	return math.Inf(1)
}

// stretch is the start of a path of segments up to where it first gets r away from its first point.
func stretch(path [][2][2]float64, r float64) ([][2][2]float64, bool) {
	c := path[0][0]
	for k, s := range path {
		if dist2(s[1], c) < r {
			continue
		}
		// The distance from c is convex along the segment, so it passes r once from inside.
		lo, hi := 0.0, 1.0
		for range 60 {
			mid := (lo + hi) / 2
			if dist2(lerp(s, mid), c) < r {
				lo = mid
			} else {
				hi = mid
			}
		}
		out := append([][2][2]float64(nil), path[:k]...)
		return append(out, [2][2]float64{s[0], lerp(s, hi)}), true
	}
	return nil, false
}

func apartFrom(p [2]float64, path [][2][2]float64, d float64) bool {
	for _, s := range path {
		if !(pointSeg(p, s) > d) {
			return false
		}
	}
	return true
}

// cornersClear reports whether every corner of x stays away from every edge and corner of y.
func cornersClear(budget *proofbound.WorkBudget, x, y *sectionOutline, slack float64) (bool, error) {
	for _, c := range x.corners {
		if !finiteBound(c.radius) {
			return false, nil
		}
		for _, e := range y.edges {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if !(pointSeg(c.at, [2][2]float64{e.A, e.B}) > proofbound.AbsSumUpper(c.radius, e.W, slack)) {
				return false, nil
			}
		}
		for _, d := range y.corners {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if !(dist2(c.at, d.at) > proofbound.AbsSumUpper(c.radius, d.radius, slack)) {
				return false, nil
			}
		}
	}
	return true, nil
}

// nearPiece is a small box that holds a part of an edge of each outline within their bounds of each other.
type nearPiece struct {
	lo, hi [2]float64
	chains [2]int
	zone   int
}

func (p nearPiece) meets(q nearPiece) bool {
	return p.lo[0] <= q.hi[0] && q.lo[0] <= p.hi[0] && p.lo[1] <= q.hi[1] && q.lo[1] <= p.hi[1]
}

func (p nearPiece) holds(v [2]float64) bool {
	return p.lo[0] <= v[0] && v[0] <= p.hi[0] && p.lo[1] <= v[1] && v[1] <= p.hi[1]
}

func zonesClear(budget *proofbound.WorkBudget, a, b *sectionOutline, slack float64) (bool, error) {
	var pieces []nearPiece
	type crossed struct {
		at     [2]float64
		chains [2]int
	}
	var hits []crossed
	for i, e := range a.edges {
		for j, f := range b.edges {
			if err := budget.Step(); err != nil {
				return false, err
			}
			pad := proofbound.AbsSumUpper(e.W, f.W, slack)
			s, t := [2][2]float64{e.A, e.B}, [2][2]float64{f.A, f.B}
			if !boxesNear(s, t, pad) || segSeg(s, t) > pad {
				continue
			}
			chains := [2]int{a.chainOf[i], b.chainOf[j]}
			if !a.chains[chains[0]].section || !b.chains[chains[1]].section {
				return false, nil
			}
			var ok bool
			if pieces, ok = splitNear(pieces, s, t, pad, chains); !ok {
				return false, nil
			}
			at, crosses, proper := heldCross(s, t)
			if !proper {
				return false, nil
			}
			if crosses {
				hits = append(hits, crossed{at: at, chains: chains})
			}
		}
	}
	zones, ok, err := clusterPieces(budget, pieces)
	if err != nil || !ok {
		return false, err
	}
	// A zone's crossings, and for each pair of chains its zones with one.
	count := make([]int, zones)
	for _, h := range hits {
		zone := -1
		for _, p := range pieces {
			if p.chains == h.chains && p.holds(h.at) {
				zone = p.zone
				break
			}
		}
		if zone < 0 {
			return false, nil
		}
		count[zone]++
	}
	odd := map[[2]int]int{}
	done := make([]bool, zones)
	for _, p := range pieces {
		if done[p.zone] {
			continue
		}
		done[p.zone] = true
		if count[p.zone] > 1 {
			return false, nil
		}
		odd[p.chains] += count[p.zone]
	}
	// Every pair of chains in odd has a crossing, or the loop below refuses it. With none, the outlines never cross.
	if len(odd) == 0 {
		return false, nil
	}
	for _, n := range odd {
		if n < 1 || n > 2 {
			return false, nil
		}
	}
	return true, nil
}

// splitNear appends boxes that cover the parts of s and t within pad of each other. ok is false when that takes more
// than sectionPieces boxes, as two long edges that run side by side do.
func splitNear(pieces []nearPiece, s, t [2][2]float64, pad float64, chains [2]int) ([]nearPiece, bool) {
	if segSeg(s, t) > pad {
		return pieces, true
	}
	ls, lt := dist2(s[0], s[1]), dist2(t[0], t[1])
	if max(ls, lt) <= 4*pad {
		if len(pieces) >= sectionPieces {
			return nil, false
		}
		p := nearPiece{chains: chains}
		for i := range 2 {
			p.lo[i] = min(s[0][i], s[1][i], t[0][i], t[1][i]) - pad
			p.hi[i] = max(s[0][i], s[1][i], t[0][i], t[1][i]) + pad
		}
		return append(pieces, p), true
	}
	halves := func(u [2][2]float64) [2][2][2]float64 {
		mid := lerp(u, 0.5)
		return [2][2][2]float64{{u[0], mid}, {mid, u[1]}}
	}
	var ok bool
	if ls >= lt {
		for _, h := range halves(s) {
			if pieces, ok = splitNear(pieces, h, t, pad, chains); !ok {
				return nil, false
			}
		}
		return pieces, true
	}
	for _, h := range halves(t) {
		if pieces, ok = splitNear(pieces, s, h, pad, chains); !ok {
			return nil, false
		}
	}
	return pieces, true
}

// clusterPieces gathers pieces whose boxes meet into zones and returns their number. ok is false when a zone holds
// more than one pair of chains.
func clusterPieces(budget *proofbound.WorkBudget, pieces []nearPiece) (int, bool, error) {
	for k := range pieces {
		pieces[k].zone = -1
	}
	zones := 0
	var queue []int
	for k := range pieces {
		if pieces[k].zone >= 0 {
			continue
		}
		pieces[k].zone = zones
		queue = append(queue[:0], k)
		for len(queue) > 0 {
			at := pieces[queue[len(queue)-1]]
			queue = queue[:len(queue)-1]
			if _, err := budget.StepN(uint64(len(pieces))); err != nil {
				return 0, false, err
			}
			for j := range pieces {
				if pieces[j].zone >= 0 || !at.meets(pieces[j]) {
					continue
				}
				if pieces[j].chains != at.chains {
					return 0, false, nil
				}
				pieces[j].zone = zones
				queue = append(queue, j)
			}
		}
		zones++
	}
	return zones, true, nil
}

// heldCross reads whether s and t cross, by exact orientations, and about where. proper is false when they touch.
func heldCross(s, t [2][2]float64) (at [2]float64, crosses, proper bool) {
	p := func(v [2]float64) rv { return rat2(r3.Vec{X: v[0], Y: v[1]}, 2) }
	a, b, c, d := p(s[0]), p(s[1]), p(t[0]), p(t[1])
	o1, o2 := orient(c, d, a), orient(c, d, b)
	o3, o4 := orient(a, b, c), orient(a, b, d)
	apart := o1.Sign()*o2.Sign() > 0 || o3.Sign()*o4.Sign() > 0
	if apart {
		return at, false, true
	}
	if o1.Sign() == 0 || o2.Sign() == 0 || o3.Sign() == 0 || o4.Sign() == 0 {
		return at, false, false
	}
	x, _ := o1.Float64()
	y, _ := o2.Float64()
	return lerp(s, x/(x-y)), true, true
}

func dist2(p, q [2]float64) float64 { return math.Hypot(p[0]-q[0], p[1]-q[1]) }

func lerp(s [2][2]float64, t float64) [2]float64 {
	return [2]float64{s[0][0] + t*(s[1][0]-s[0][0]), s[0][1] + t*(s[1][1]-s[0][1])}
}

func pointSeg(p [2]float64, s [2][2]float64) float64 {
	return segDistFloat(p[0], p[1], s[0][0], s[0][1], s[1][0], s[1][1])
}

// segSeg is the float distance between two segments, zero when they cross.
func segSeg(s, t [2][2]float64) float64 {
	side := func(u [2][2]float64, p [2]float64) float64 {
		return (u[1][0]-u[0][0])*(p[1]-u[0][1]) - (u[1][1]-u[0][1])*(p[0]-u[0][0])
	}
	if side(s, t[0])*side(s, t[1]) < 0 && side(t, s[0])*side(t, s[1]) < 0 {
		return 0
	}
	return min(pointSeg(s[0], t), pointSeg(s[1], t), pointSeg(t[0], s), pointSeg(t[1], s))
}

func boxesNear(s, t [2][2]float64, pad float64) bool {
	for i := range 2 {
		if min(s[0][i], s[1][i])-pad > max(t[0][i], t[1][i]) || min(t[0][i], t[1][i])-pad > max(s[0][i], s[1][i]) {
			return false
		}
	}
	return true
}
