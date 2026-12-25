package meshbool

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// CloseArea bounds the area of the facets of bmA and of bmB whose place inside
// or outside the other true body the held facets do not show
// (agent-docs/evaluator-design.md §9 "Area from the operands").
//
// boundA and boundB hold each facet's bound; a negative one leaves the facet
// out. Move both held boundaries to their true ones along straight lines. A
// point of facet i changes sides only when it meets the other boundary on the
// way, so it starts within boundA[i]+boundB[j] of some facet j. CloseArea sums
// the part of each facet that close to each facet of the other mesh, and no
// facet counts with more than its own area. It reads no crossing of the held
// facets, so it holds where they show none.
//
// A pair that separatedSourcePlanes proves apart counts nothing. The held and
// the true piece of each facet then lie in one open half-space, the other
// facet's in the opposite one, so no line between a facet's own held and true
// points leaves its half-space and the two never meet.
func CloseArea(ctx context.Context, bmA, bmB *BoolMesh, boundA, boundB []float64) (float64, error) {
	index, err := bmB.pairCover(ctx)
	if err != nil {
		return 0, err
	}
	widest := 0.0
	for _, b := range boundB {
		widest = max(widest, b)
	}
	scan := newFacetCoverScan(index)
	regions := make([]*closeRegion, len(bmB.Tris))
	closeB := make([]float64, len(bmB.Tris))
	total := 0.0
	budget := proofbound.NewWorkBudget(ctx)
	var near []int
	for i, bound := range boundA {
		if i%64 == 0 {
			if err := ctx.Err(); err != nil {
				return 0, err
			}
		}
		if bound < 0 {
			continue
		}
		ta := TriCorners(bmA, i)
		near, err = scan.appendNear(near[:0], ta, bmA.Boxes[i], proofbound.AbsSumUpper(bound, widest), ctx.Err)
		if err != nil {
			return 0, err
		}
		if len(near) == 0 {
			continue
		}
		regionA := newCloseRegion(ta)
		closeA := 0.0
		for n, j := range near {
			if n%4096 == 4095 {
				if err := ctx.Err(); err != nil {
					return 0, err
				}
			}
			if boundB[j] < 0 {
				continue
			}
			reach := proofbound.AbsSumUpper(bound, boundB[j])
			if !BoxesWithin(bmA.Boxes[i], bmB.Boxes[j], reach*(1+0x1p-20)) {
				continue
			}
			if regions[j] == nil {
				region := newCloseRegion(TriCorners(bmB, j))
				regions[j] = &region
			}
			regionB := regions[j]
			// Either facet outside the other's region proves the two farther
			// apart than reach, so neither has a close part.
			if regionB.misses(&ta, reach) || regionA.misses(&regionB.tri, reach) {
				continue
			}
			partA, partB := regionB.partArea(&ta, reach), regionA.partArea(&regionB.tri, reach)
			if partA == 0 && partB == 0 {
				continue
			}
			apart, err := separatedSourcePlanes(budget, bmA, []int{i}, bmB, []int{j})
			if err != nil {
				return 0, err
			}
			if apart {
				continue
			}
			closeA = proofbound.AbsSumUpper(closeA, partA)
			closeB[j] = proofbound.AbsSumUpper(closeB[j], partB)
		}
		total = proofbound.AbsSumUpper(total, min(closeA, polygonAreaUpper(ta[:])))
	}
	for j, c := range closeB {
		if c > 0 {
			total = proofbound.AbsSumUpper(total, min(c, polygonAreaUpper(regions[j].tri[:])))
		}
	}
	return total, nil
}

// closeRegion holds the half-spaces that every point within a reach of a
// triangle lies in, once each is moved out by the reach: the slab about its
// plane, and for each edge the side of the edge's line the triangle is on.
//
// The readings run in floats, on differences from the corner with the largest
// sine, opposite the longest edge. Each difference carries a relative rounding
// of 2⁻⁵³, and the normal turns by a few of those over that sine, so a plane is
// off by a few times 2⁻⁵³ of the lengths read over the sine. pad widens the
// reach by 2⁻⁴⁰ of that quotient. A triangle with no usable normal has no
// planes and holds every point.
//
// The quotient grows without limit as the sine falls, so a needle, a triangle
// whose largest sine is at most needleSine, takes the box about its longest edge
// that holds its corners instead. Its six planes need no normal of the triangle.
type closeRegion struct {
	tri    [3]r3.Vec
	origin r3.Vec
	// planes[k] holds a point p where planes[k].n·(p-origin) is at most
	// planes[k].d plus the reach. No plane has a zero normal.
	planes [6]struct {
		n r3.Vec
		d float64
	}
	count int
	size  float64
	sine  float64
}

func newCloseRegion(o [3]r3.Vec) closeRegion {
	out := closeRegion{tri: o}
	var e1, e2 r3.Vec
	for k := range o {
		u, v := o[(k+1)%3].Sub(o[k]), o[(k+2)%3].Sub(o[k])
		if s := u.Cross(v).Len() / (u.Len() * v.Len()); s > out.sine {
			out.origin, e1, e2, out.sine = o[k], u, v, s
		}
	}
	add := func(n r3.Vec, d float64) {
		out.planes[out.count].n, out.planes[out.count].d = n, d
		out.count++
	}
	if !(out.sine > needleSine) {
		out.boxNeedle(add)
		return out
	}
	n, ok := e1.Cross(e2).Normalize()
	if !ok {
		return out
	}
	out.size = e1.Len() + e2.Len()
	add(n, 0)
	add(n.Scale(-1), 0)
	for _, e := range [3][2]r3.Vec{{{}, e1}, {e1, e2}, {e2, {}}} {
		if side, ok := e[1].Sub(e[0]).Cross(n).Normalize(); ok {
			add(side, side.Dot(e[0]))
		}
	}
	return out
}

// needleSine is the largest sine at which a facet reads as a needle.
const needleSine = 0x1p-20

// boxNeedle adds the planes of the box about the longest edge of the region's
// triangle. The box holds the corners and so the triangle, whatever the rounding
// of its axes. With no edge longer than zero it adds none.
func (c *closeRegion) boxNeedle(add func(r3.Vec, float64)) {
	var long r3.Vec
	for k, p := range c.tri {
		if e := c.tri[(k+1)%3].Sub(p); e.Len() > long.Len() {
			c.origin, long = p, e
		}
	}
	along, ok := long.Normalize()
	if !ok {
		return
	}
	// The coordinate axis farthest from the edge gives a side of a usable length.
	axis := r3.Vec{X: 1}
	if x, y, z := math.Abs(along.X), math.Abs(along.Y), math.Abs(along.Z); y <= x && y <= z {
		axis = r3.Vec{Y: 1}
	} else if z <= x && z <= y {
		axis = r3.Vec{Z: 1}
	}
	side, ok := along.Cross(axis).Normalize()
	if !ok {
		return
	}
	for _, n := range [3]r3.Vec{along, side, along.Cross(side)} {
		lo, hi := 0.0, 0.0
		for _, p := range c.tri {
			at := n.Dot(p.Sub(c.origin))
			lo, hi = min(lo, at), max(hi, at)
		}
		add(n, hi)
		add(n.Scale(-1), -lo)
	}
	// Every reading runs on unit axes, so its rounding has no small divisor.
	c.size, c.sine = long.Len(), 1
}

// place is t from the region's origin, and the reach widened for the rounding
// of every reading of it. ok is false when the region cannot read t.
func (c *closeRegion) place(t *[3]r3.Vec, reach float64) (d [3]r3.Vec, size, wide float64, ok bool) {
	if c.count == 0 {
		return d, 0, 0, false
	}
	for k, p := range t {
		d[k] = p.Sub(c.origin)
		size = max(size, math.Abs(d[k].X)+math.Abs(d[k].Y)+math.Abs(d[k].Z))
	}
	size += c.size
	wide = proofbound.AbsSumUpper(reach, size*0x1p-40/c.sine)
	return d, size, wide, !proofbound.IsNonFinite(wide)
}

// misses reports whether t lies wholly outside the region widened by reach. It
// is then farther than reach from the region's triangle.
func (c *closeRegion) misses(t *[3]r3.Vec, reach float64) bool {
	d, _, wide, ok := c.place(t, reach)
	if !ok {
		return false
	}
	for _, h := range c.planes[:c.count] {
		limit := h.d + wide
		if h.n.Dot(d[0]) > limit && h.n.Dot(d[1]) > limit && h.n.Dot(d[2]) > limit {
			return true
		}
	}
	return false
}

// partArea bounds the area of the part of t within reach of the region's
// triangle.
func (c *closeRegion) partArea(t *[3]r3.Vec, reach float64) float64 {
	d, size, wide, ok := c.place(t, reach)
	if !ok {
		return polygonAreaUpper(t[:])
	}
	// Each clip of a convex polygon adds at most one corner.
	var a, b [3 + len(c.planes)]r3.Vec
	part, spare := append(a[:0], d[:]...), b[:0]
	for _, h := range c.planes[:c.count] {
		next := clipWithin(spare, part, h.n, h.d+wide)
		part, spare = next, part[:0]
		if len(part) < 3 {
			return 0
		}
	}
	// The corners lie within a few roundings of size of the true ones.
	return proofbound.AbsSumUpper(polygonAreaUpper(part), size*size*0x1p-44)
}

// clipWithin appends to dst the part of the convex polygon poly where n·p is at
// most d.
func clipWithin(dst, poly []r3.Vec, n r3.Vec, d float64) []r3.Vec {
	for k, p := range poly {
		q := poly[(k+1)%len(poly)]
		fp, fq := n.Dot(p)-d, n.Dot(q)-d
		if fp <= 0 {
			dst = append(dst, p)
		}
		if (fp < 0 && fq > 0) || (fp > 0 && fq < 0) {
			dst = append(dst, p.Add(q.Sub(p).Scale(math.Abs(fp)/(math.Abs(fp)+math.Abs(fq)))))
		}
	}
	return dst
}

// polygonAreaUpper bounds the area of the convex polygon poly.
func polygonAreaUpper(poly []r3.Vec) float64 {
	total := 0.0
	for k := 1; k+1 < len(poly); k++ {
		a, b, c := poly[0], poly[k], poly[k+1]
		total = proofbound.AbsSumUpper(total, b.Sub(a).Cross(c.Sub(a)).Len()/2, proofbound.FacetAreaTermSlop(a, b, c))
	}
	return total
}
