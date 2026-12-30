package facetedrecord

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// SourceAreaWall returns the AreaWall of the group g that a mesh Boolean copies from the operand face f, g holding its
// tag already.
func SourceAreaWall(g Group, f *topo.Face) *topo.TrueWall {
	if wall := f.Truth().AreaWall; g.Retained && wall != nil && wall.Surface == g.Surface {
		return wall
	}
	return nil
}

// statedWall is the cylinder g's TrueWall or AreaWall states for its tag, nil where neither does.
func (g Group) statedWall() *topo.TrueWall {
	if _, ok := g.Surface.(surfacegeom.Cylinder); !ok || !g.Retained {
		return nil
	}
	for _, wall := range []*topo.TrueWall{g.TrueWall, g.AreaWall} {
		if wall != nil && wall.Surface == g.Surface {
			return wall
		}
	}
	return nil
}

// PlacedAreaWall returns the AreaWall of g after a placement that takes its tag to moved. departure is what the placement
// charges the tag's normal (PlacedTagDeparture). It is at least 2·(2·shift)/r, for r the radius and shift how far the true
// patch may come off the moved tag by it, so shift is at most a quarter of it times r. It is also at least 4e, for e the
// defect of the map, which makes no length longer than 1+e times itself: so the old distance grows by less than departure
// times itself.
func PlacedAreaWall(g Group, moved surfacegeom.Surface, departure float64) *topo.TrueWall {
	wall := g.statedWall()
	tag, ok := moved.(surfacegeom.Cylinder)
	if wall == nil || !ok {
		return nil
	}
	r, err := tag.Radius.In(units.Millimeter)
	if err != nil || !(r > 0) || !(departure < 1) {
		return nil
	}
	shift := proofbound.ProductUpper(proofbound.ProductUpper(departure, r), 0.25)
	return &topo.TrueWall{Surface: moved, Delta: proofbound.AbsSumUpper(wall.Delta, proofbound.ProductUpper(wall.Delta, departure), shift)}
}

// areaCylinder is the cylinder the true patch of g lies near, as the area bound reads it: within off of the surface, with a
// normal within turn of its own.
type areaCylinder struct {
	origin, axis r3.Vec
	radius       float64
	off, turn    float64
}

// areaCylinder returns the cylinder of g, and false where g states a departure that its wall does not cover.
func (g *Group) areaCylinder() (areaCylinder, bool) {
	wall := g.statedWall()
	if wall == nil || g.Denoted != nil || g.AxialDelta != 0 || g.ExtentDelta != 0 || g.TrueCylinder != nil {
		return areaCylinder{}, false
	}
	tag := wall.Surface.(surfacegeom.Cylinder) //nolint:forcetypeassert // statedWall answers for a Cylinder only
	r, err := tag.Radius.In(units.Millimeter)
	long := tag.Axis.Len()
	if err != nil || !(r > 0) || !(math.Abs(long-1) < 0x1p-20) {
		return areaCylinder{}, false
	}
	return areaCylinder{origin: tag.Origin, axis: tag.Axis.Scale(1 / long), radius: r, off: wall.Delta, turn: g.NormalBound}, true
}

// wallPoint is a held vertex as an areaCylinder reads it: x is its part square to the axis, z its place along the axis, and
// low and high bound the length of x.
type wallPoint struct {
	x         r3.Vec
	z         float64
	low, high float64
}

// wallRound is more than the relative rounding of a wallPoint, of a product with one, and of the few sums over them.
const wallRound = 0x1p-44

func (c areaCylinder) at(v r3.Vec) wallPoint {
	w := v.Sub(c.origin)
	z := w.Dot(c.axis)
	x := w.Sub(c.axis.Scale(z))
	slop := wallRound * w.Len()
	return wallPoint{x: x, z: z, low: x.Len() - slop, high: x.Len() + slop}
}

// wallTerms sets terms[f] for each loose face with an areaCylinder to a bound on how far its held area lies from that of its
// true patch, by the projection of both away from the axis onto the cylinder
// (agent-docs/faceted-vertex-bounds-design.md §4.2, "By its wall").
func (m borderMesh) wallTerms(budget *proofbound.WorkBudget, loose []bool, terms []float64) error {
	walls := make([]areaCylinder, len(terms))
	wanted := make([]bool, len(terms))
	some := false
	for f := range terms {
		if loose[f] {
			walls[f], wanted[f] = m.groups[f].areaCylinder()
			some = some || wanted[f]
		}
	}
	if !some {
		return nil
	}
	// out is the way the held facets face, away from the axis or to it.
	out, held, bound := make([]float64, len(terms)), make([]float64, len(terms)), make([]float64, len(terms))
	each := func(visit func(f int, c areaCylinder, tri [3]int)) error {
		for t, tri := range m.tris {
			if err := budget.Step(); err != nil {
				return err
			}
			if f := m.faceOf[t]; wanted[f] {
				visit(f, walls[f], tri)
			}
		}
		return nil
	}
	if err := each(func(f int, c areaCylinder, tri [3]int) {
		out[f] += m.normal(tri).Dot(c.at(m.verts[tri[0]]).x)
	}); err != nil {
		return err
	}
	if err := each(func(f int, c areaCylinder, tri [3]int) {
		area, gap := m.projectedGap(c, tri, math.Copysign(0.5, out[f]))
		held[f], bound[f] = proofbound.AbsSumUpper(held[f], area), proofbound.AbsSumUpper(bound[f], gap)
	}); err != nil {
		return err
	}
	rims, order, err := m.wallRims(budget, wanted)
	if err != nil {
		return err
	}
	for _, at := range order {
		c, rim := walls[at.face], rims[at]
		p, q := rim.p, rim.q
		if !wanted[at.face] || m.beta[p] == 0 && m.beta[q] == 0 {
			continue
		}
		bound[at.face] = proofbound.AbsSumUpper(bound[at.face], c.edgeSweep(m.verts[p], m.verts[q],
			m.endRadius(c, rims, at.face, p), m.endRadius(c, rims, at.face, q), distanceUpper(m.verts[p], m.verts[q])))
	}
	for f, c := range walls {
		if !wanted[f] {
			continue
		}
		// The projection of the true patch changes its area by this part of it.
		part := proofbound.AbsSumUpper(proofbound.DivUpper(c.off, c.radius*(1-wallRound)-c.off), proofbound.ProductUpper(c.turn, c.turn))
		if !(part < 0.5) {
			continue
		}
		bound[f] = proofbound.AbsSumUpper(bound[f], proofbound.ProductUpper(2*part, proofbound.AbsSumUpper(held[f], bound[f])))
		terms[f] = bound[f]
	}
	return nil
}

// projectedGap returns the area of the facet tri, rounded up, and a bound on how far the area of its projection onto c lies
// from it, counted against the sign of half, 0.5 for a face that looks away from the axis and -0.5 for one that looks to it.
func (m borderMesh) projectedGap(c areaCylinder, tri [3]int, half float64) (float64, float64) {
	a, b, d := m.verts[tri[0]], m.verts[tri[1]], m.verts[tri[2]]
	n := m.normal(tri).Scale(half)
	slop := proofbound.FacetAreaTermSlop(a, b, d)
	area := n.Len()
	points := [3]wallPoint{c.at(a), c.at(b), c.at(d)}
	// n·x runs between its values at the corners, and the squared distance from the axis from near to far.
	least, most := math.Inf(1), math.Inf(-1)
	near, far, across := math.Inf(1), 0.0, 0.0
	for k, p := range points {
		reach := proofbound.ProductUpper(2*p.high, proofbound.AbsSumUpper(slop, wallRound*area))
		slip := proofbound.ProductUpper(2*(p.high-p.low), area)
		least, most = min(least, n.Dot(p.x)-reach-slip), max(most, n.Dot(p.x)+reach+slip)
		near, far = min(near, p.low), max(far, p.high)
		across = max(across, p.x.Sub(points[(k+1)%3].x).Len()+(p.high-p.low))
	}
	if !(near > 0) {
		return area + slop, math.Inf(1)
	}
	nearest := near*near*(1-wallRound) - across*across*(1+wallRound)/3
	if !(nearest > 0) {
		return area + slop, math.Inf(1)
	}
	far *= far * (1 + wallRound)
	low, high := min(least/nearest, least/far)*c.radius, max(most/nearest, most/far)*c.radius
	gap := max(high-area, area-low, 0)
	return proofbound.AbsSumUpper(area, slop),
		proofbound.AbsSumUpper(gap, slop, wallRound*(area+math.Abs(low)+math.Abs(high)))
}

// edgeSweep bounds the area on c between the projection of the held edge from p to q, no longer than long, and that of the
// true rim it stands for, which lies within the larger of bp and bq of it, with ends within bp and bq of p and q.
func (c areaCylinder) edgeSweep(p, q r3.Vec, bp, bq, long float64) float64 {
	a, b := c.at(p), c.at(q)
	wide := a.x.Sub(b.x).Len() + (a.high - a.low) + (b.high - b.low)
	near := min(a.low, b.low)
	if !(near > 0) {
		return math.Inf(1)
	}
	square := near*near*(1-wallRound) - wide*wide*(1+wallRound)/4
	if !(square > 0) {
		return math.Inf(1)
	}
	// Every point of the edge is at least this far from the axis. A step of length s there takes one of at most
	// s·radius/closest around the cylinder, and the same step along the axis.
	closest := math.Sqrt(square) * (1 - wallRound)
	loose := max(bp, bq)
	if !(closest > 2*loose) {
		return math.Inf(1)
	}
	project := func(s float64) float64 {
		return max(s, proofbound.DivUpper(proofbound.ProductUpper(s, c.radius), (closest-loose)*(1-wallRound)))
	}
	run, wp, wq, w := project(long), project(bp), project(bq), project(loose)
	// Unrolled, the projection of the edge bends off the straight line between its ends by no more than this.
	turn := proofbound.DivUpper(wide, closest)
	bend := proofbound.ProductUpper(proofbound.ProductUpper(c.radius, turn), turn) / 4
	rise := proofbound.AbsSumUpper(math.Abs(a.z-b.z), a.high-a.low, b.high-b.low)
	// The straight line moves with its two ends.
	straight := proofbound.AbsSumUpper(proofbound.ProductUpper(wp, proofbound.AbsSumUpper(run, wp)),
		proofbound.ProductUpper(wq, proofbound.AbsSumUpper(run, wq))) / 2
	// The bend runs around the axis. Off the line it is only as steep as the line itself, which is at least as long as the
	// edge seen along the axis, times radius over the distance from the axis: none for a level edge.
	off := bend
	if level := (a.x.Sub(b.x).Len() - (a.high - a.low) - (b.high - b.low)) * (1 - wallRound); level > 0 {
		steep := proofbound.DivUpper(proofbound.ProductUpper(rise, max(a.high, b.high)), level*c.radius*(1-wallRound))
		off = proofbound.ProductUpper(bend, min(1, steep))
	}
	// The true rim lies within w of the projected edge, and the moved line within w of the straight one. So one strip around
	// the straight line holds both, and what lies between them.
	side := proofbound.AbsSumUpper(w, off)
	strip := proofbound.ProductUpper(2*side, proofbound.AbsSumUpper(run, 2*side))
	return proofbound.AbsSumUpper(proofbound.ProductUpper(rise, bend), straight, strip, math.SmallestNonzeroFloat64)
}

// wallCorner is a border vertex of a face.
type wallCorner struct{ face, vertex int }

// wallRim is a border edge of a face, from p to q as the face winds it, with the face on its other side. before is the
// vertex the border comes to p from.
type wallRim struct{ p, q, other, before int }

// wallRims returns the border edges of the wanted faces by the vertex each starts at, and those vertices in mesh order. A
// border that runs through a vertex twice gives the face no reading: it is taken out of wanted.
func (m borderMesh) wallRims(budget *proofbound.WorkBudget, wanted []bool) (map[wallCorner]wallRim, []wallCorner, error) {
	rims := map[wallCorner]wallRim{}
	var order []wallCorner
	for t, tri := range m.tris {
		if err := budget.Step(); err != nil {
			return nil, nil, err
		}
		f := m.faceOf[t]
		for k, other := range m.adj[t] {
			if g := m.faceOf[other]; wanted[f] && g != f {
				at := wallCorner{f, tri[k]}
				if _, twice := rims[at]; twice {
					wanted[f] = false
				} else {
					order = append(order, at)
				}
				rims[at] = wallRim{p: tri[k], q: tri[(k+1)%3], other: g, before: -1}
			}
		}
	}
	for _, at := range order {
		rim := rims[at]
		next, ok := rims[wallCorner{at.face, rim.q}]
		if !ok {
			wanted[at.face] = false
			continue
		}
		next.before = rim.p
		rims[wallCorner{at.face, rim.q}] = next
	}
	return rims, order, nil
}

// cornerTurn is the least sine of the angle between two rims at a corner that endRadius reads.
const cornerTurn = 0.25

// endRadius bounds how far the true point that the border vertex v of face f stands for lies from v
// (agent-docs/faceted-vertex-bounds-design.md §4.2, "By its wall"). It is v's own bound within one rim, and where a mesh
// Boolean settled the corner. At any other corner of two rims it is the reach of the place where both can run, measured on
// the unrolled cylinder, and +Inf where the rims are too short or meet at too small an angle to tell.
func (m borderMesh) endRadius(c areaCylinder, rims map[wallCorner]wallRim, f, v int) float64 {
	after := rims[wallCorner{f, v}]
	if after.before < 0 {
		return math.Inf(1)
	}
	if m.settled {
		return m.beta[v] // At an unplaced corner the area readings charge the slide (topo.SurfacePatch).
	}
	if m.unplaced != nil && m.unplaced[v] {
		return math.Inf(1)
	}
	if rims[wallCorner{f, after.before}].other == after.other {
		return m.beta[v]
	}
	sa, ta, offA := m.rimLine(c, rims, f, v, true)
	sb, tb, offB := m.rimLine(c, rims, f, v, false)
	la, lb := math.Hypot(sa, ta), math.Hypot(sb, tb)
	sine := math.Abs(sa*tb-ta*sb)/(la*lb) - 0x1p-20
	if !(sine > cornerTurn) {
		return math.Inf(1)
	}
	reach := proofbound.DivUpper(proofbound.AbsSumUpper(offA, offB), sine)
	if !(reach < min(la, lb)/2) {
		return math.Inf(1)
	}
	return max(m.beta[v], reach)
}

// rimLine follows the rim of face f from its corner v, onward or back, to the first vertex well past the bounds on the way.
// It returns that vertex on the unrolled cylinder, around and along the axis from v, and how far the true rim may lie from
// the straight line there. off is +Inf where the rim ends before.
func (m borderMesh) rimLine(c areaCylinder, rims map[wallCorner]wallRim, f, v int, onward bool) (s, t, off float64) {
	from := c.at(m.verts[v])
	rim := rims[wallCorner{f, v}]
	if !onward {
		rim = rims[wallCorner{f, rim.before}]
	}
	side := rim.other
	loose, bend := 0.0, 0.0
	var passed [][2]float64
	for range len(rims) {
		if rim.other != side || rim.before < 0 {
			break
		}
		a, b := c.at(m.verts[rim.p]), c.at(m.verts[rim.q])
		near := min(a.low, b.low, from.low)
		wide := a.x.Sub(b.x).Len() + (a.high - a.low) + (b.high - b.low)
		loose = max(loose, m.beta[rim.p], m.beta[rim.q])
		if !(near > 2*(loose+wide)) {
			break
		}
		// The bend of edgeSweep, all of it charged as a distance off the line.
		turn := proofbound.DivUpper(wide, near-wide)
		if a.z != b.z {
			bend = max(bend, proofbound.ProductUpper(proofbound.ProductUpper(c.radius, turn), turn)/4)
		}
		end := b
		if !onward {
			end = a
		}
		s = c.radius * math.Atan2(c.axis.Dot(from.x.Cross(end.x)), from.x.Dot(end.x))
		t = end.z - from.z
		if long := math.Hypot(s, t); long > 16*loose {
			off = proofbound.AbsSumUpper(max(loose, proofbound.DivUpper(proofbound.ProductUpper(loose, c.radius), near-loose-wide)),
				bend, wallRound*(from.high+math.Abs(from.z)+math.Abs(end.z)+c.radius))
			aside := 0.0
			for _, p := range passed {
				aside = max(aside, math.Abs(p[0]*t-p[1]*s)/long)
			}
			return s, t, proofbound.AbsSumUpper(off, aside*(1+0x1p-30))
		}
		passed = append(passed, [2]float64{s, t})
		if onward {
			rim = rims[wallCorner{f, rim.q}]
		} else {
			rim = rims[wallCorner{f, rim.before}]
		}
	}
	return 0, 0, math.Inf(1)
}
