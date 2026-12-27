package meshbool

import (
	"cmp"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proof"
)

const (
	// edgeClearDepth is the most times EdgeClear halves a piece of a segment.
	edgeClearDepth = 52
	// edgeClearPieces is the most pieces EdgeClear reads for one segment against one facet.
	edgeClearPieces = 192
)

// TrimMesh is one operand's held facets, read as the boundary that may trim an edge of a Boolean result.
type TrimMesh struct {
	Verts []r3.Vec
	Tris  [][3]int
	// Group names each facet's source group.
	Group []int
	tree  BoxTree
	built bool
}

// EdgeClearance reads how much of a segment of a result edge stays off the boundary that may trim it
// (agent-docs/faceted-source-retention-design.md §14).
type EdgeClearance struct {
	Meshes []*TrimMesh
	// Delta is, per source group, how far the true trimmed patch may lie off its facets, two-sided.
	Delta []float64
	// Surface is, per source group, the exact surface under the group's true piece, the zero value for none.
	Surface []TrueSurface

	hits, stack []int
}

// TrimEnd is one end of a segment. Radius is how far round At a point of the segment may meet the trimming boundary
// without splitting the edge: the meeting there is the edge's own end. A negative Radius admits no meeting.
type TrimEnd struct {
	At     r3.Vec
	Radius float64
}

// SurfaceUnder is the exact surface under facet f's true piece, the zero value for none.
func (bm *BoolMesh) SurfaceUnder(f int) TrueSurface { return bm.surfaceOf(f) }

// Uncertainty is how far the true piece may lie off the plane.
func (p *SourcePlane) Uncertainty() float64 { return p.delta }

// planeDistance is how far x lies from the plane of s, where s is a plane.
func (s TrueSurface) planeDistance(x r3.Vec) (float64, bool) {
	if s.Plane == nil {
		return 0, false
	}
	along, _ := s.Plane.plane.along(x).Float64()
	length := dyadicVec(s.Plane.plane.n).Len()
	d := along / length
	return d, length > 0 && !math.IsNaN(d) && !math.IsInf(d, 0)
}

// Round is the allowance for the float rounding of a test on the segment from p to q.
func (c *EdgeClearance) Round(p, q r3.Vec) float64 {
	return 64 * cornerSlack * max(1, largestCoordinate(p), largestCoordinate(q))
}

// Own is how far the true edge between the flat faces of groups f and g may lie off the segment from p to q. Each face's
// true piece lies within ε of the segment: the segment's distance from the face's plane and the plane's uncertainty, or
// the face's bound where no plane is stated. A point within ε of two planes that meet at the acute angle θ lies within
// ε / sin(θ/2) of their common line. m and n are the normals of the held facets on the two sides of the segment. limit
// caps the answer.
func (c *EdgeClearance) Own(f, g int, p, q, m, n r3.Vec, limit float64) float64 {
	eps := 0.0
	for _, k := range [2]int{f, g} {
		s := c.Surface[k]
		dp, okP := s.planeDistance(p)
		dq, okQ := s.planeDistance(q)
		if okP && okQ {
			eps = max(eps, max(math.Abs(dp), math.Abs(dq))+s.Plane.delta)
			continue
		}
		eps = max(eps, c.Delta[k])
	}
	if eps <= c.Round(p, q) {
		return eps
	}
	cos := 1.0
	if l := m.Len() * n.Len(); l > 0 {
		cos = min(1, math.Abs(m.Dot(n))/l)
	}
	half := math.Sqrt((1 - cos) / 2)
	if !(eps < limit*half) {
		return max(eps, limit)
	}
	return eps / half
}

// box builds m's tree on first use and returns the facets whose boxes meet box.
func (c *EdgeClearance) near(m *TrimMesh, box [2]r3.Vec) []int {
	if !m.built {
		boxes := make([][2]r3.Vec, len(m.Tris))
		for i, t := range m.Tris {
			lo, hi := m.Verts[t[0]], m.Verts[t[0]]
			for _, k := range t[1:] {
				v := m.Verts[k]
				lo = r3.Vec{X: math.Min(lo.X, v.X), Y: math.Min(lo.Y, v.Y), Z: math.Min(lo.Z, v.Z)}
				hi = r3.Vec{X: math.Max(hi.X, v.X), Y: math.Max(hi.Y, v.Y), Z: math.Max(hi.Z, v.Z)}
			}
			boxes[i] = [2]r3.Vec{lo, hi}
		}
		m.tree, m.built = NewBoxTree(boxes), true
	}
	c.hits, c.stack = m.tree.AppendOverlaps(c.hits[:0], c.stack, box)
	return c.hits
}

// facets calls read with every facet of a trimming group whose box comes within own, the widest face bound and round of
// the segment from p to q, until read returns false.
func (c *EdgeClearance) facets(p, q r3.Vec, own, round float64, skip func(group int) bool,
	read func(group int, tri [3]r3.Vec) bool) {
	widest := 0.0
	for _, d := range c.Delta {
		widest = max(widest, d)
	}
	grow := own + widest + round
	g := r3.Vec{X: grow, Y: grow, Z: grow}
	box := [2]r3.Vec{
		r3.Vec{X: math.Min(p.X, q.X), Y: math.Min(p.Y, q.Y), Z: math.Min(p.Z, q.Z)}.Sub(g),
		r3.Vec{X: math.Max(p.X, q.X), Y: math.Max(p.Y, q.Y), Z: math.Max(p.Z, q.Z)}.Add(g),
	}
	for _, m := range c.Meshes {
		for _, f := range c.near(m, box) {
			group := m.Group[f]
			if skip(group) {
				continue
			}
			tri := [3]r3.Vec{m.Verts[m.Tris[f][0]], m.Verts[m.Tris[f][1]], m.Verts[m.Tris[f][2]]}
			if !read(group, tri) {
				return
			}
		}
	}
}

// Clear reports that no point of the segment from p to q lies within own and a face's bound of that face's facets,
// except inside an end's ball. own is how far the true edge may lie off the segment, and skip leaves out the groups that
// do not trim it. False means not proven, never that a trim was found.
func (c *EdgeClearance) Clear(p, q TrimEnd, own float64, skip func(group int) bool) bool {
	round := c.Round(p.At, q.At)
	clear := true
	c.facets(p.At, q.At, own, round, skip, func(group int, tri [3]r3.Vec) bool {
		clear = c.clearOfFacet(p, q, own, group, tri, round)
		return clear
	})
	return clear
}

// band is what a facet of one group leaves unproven of a segment: the part of [0, 1] outside which the segment is
// farther than slack from the facet. ok is false where the whole segment is farther, or where the facet does not trim
// the segment's line. Only the distance from the facets proves a piece: a piece off the true surface but between it and
// the facets lies on the other side of the true surface from its held side.
func (c *EdgeClearance) band(p, q r3.Vec, own float64, group int, tri [3]r3.Vec, round float64) (lo, hi, slack float64, ok bool) {
	slack = own + c.Delta[group]
	if slack > 0 {
		slack += round
	}
	lo, hi = 0.0, 1.0
	// A point of the segment within slack of the facet lies within slack of its plane, so only that part of the
	// segment is read. The plane's values are exact, so a segment that only touches it at an end is read there.
	a := proof.DyVec(tri[0])
	normal := proof.DvCross(proof.DvSub(proof.DyVec(tri[1]), a), proof.DvSub(proof.DyVec(tri[2]), a))
	if !proof.DvIsZero(normal) {
		fp := proof.DvDot(normal, proof.DvSub(proof.DyVec(p), a))
		fq := proof.DvDot(normal, proof.DvSub(proof.DyVec(q), a))
		// A segment in the plane of a facet that both sides state exactly is trimmed along its line by the faces
		// next to that one, which are read themselves.
		if slack == 0 && fp.IsZero() && fq.IsZero() {
			return 0, 0, 0, false
		}
		length := dyadicVec(normal).Len()
		vp, _ := fp.Float64()
		vq, _ := fq.Float64()
		vp, vq = vp/length, vq/length
		band := slack
		if band > 0 {
			band += round
		}
		if length > 0 && !math.IsInf(length, 0) {
			if lo, hi, ok = within(vp, vq, band); !ok {
				return 0, 0, 0, false
			}
		}
	}
	// The segment lies in the plane of a face that both sides state exactly: the face trims nothing along it that its
	// neighbours, which are read themselves, do not.
	surface := c.Surface[group]
	dp, okP := surface.planeDistance(p)
	dq, okQ := surface.planeDistance(q)
	if okP && okQ && surface.Plane.delta == 0 && own <= round && math.Abs(dp) <= round && math.Abs(dq) <= round {
		return 0, 0, 0, false
	}
	return lo, hi, slack, true
}

// clearOfFacet is Clear against one facet of one group.
func (c *EdgeClearance) clearOfFacet(p, q TrimEnd, own float64, group int, tri [3]r3.Vec, round float64) bool {
	lo, hi, slack, ok := c.band(p.At, q.At, own, group, tri, round)
	if !ok {
		return true
	}
	seg := q.At.Sub(p.At)
	at := func(t float64) r3.Vec { return p.At.Add(seg.Scale(t)) }
	inBall := func(e TrimEnd, x, y r3.Vec) bool {
		// The band the clip reads an end's meeting in is a few roundings wide, more where the two meet at a shallow angle.
		r := e.Radius + 64*round
		return e.Radius >= 0 && x.Sub(e.At).Len() <= r && y.Sub(e.At).Len() <= r
	}
	pieces := 0
	var clearPiece func(lo, hi float64, depth int) bool
	clearPiece = func(lo, hi float64, depth int) bool {
		x, y := at(lo), at(hi)
		if inBall(p, x, y) || inBall(q, x, y) {
			return true
		}
		if TriTriDistanceExceeds([3]r3.Vec{x, y, y}, tri, slack) {
			return true
		}
		pieces++
		if depth >= edgeClearDepth || pieces >= edgeClearPieces || y.Sub(x).Len() <= round {
			return false
		}
		m := lo + (hi-lo)/2
		return clearPiece(lo, m, depth+1) && clearPiece(m, hi, depth+1)
	}
	return clearPiece(lo, hi, 0)
}

// Span is a part of a segment, as parameters in [0, 1].
type Span struct{ Lo, Hi float64 }

// Unproven appends to dst the parts of the segment from p to q that lie within own and a face's bound of that face's
// facets, merged and in order. No end has an allowance. A part may be wider than the true one, never narrower.
func (c *EdgeClearance) Unproven(dst []Span, p, q r3.Vec, own float64, skip func(group int) bool) []Span {
	round := c.Round(p, q)
	seg := q.Sub(p)
	at := func(t float64) r3.Vec { return p.Add(seg.Scale(t)) }
	c.facets(p, q, own, round, skip, func(group int, tri [3]r3.Vec) bool {
		lo, hi, slack, ok := c.band(p, q, own, group, tri, round)
		if !ok {
			return true
		}
		within := func(t float64) bool {
			x := at(t)
			return !TriTriDistanceExceeds([3]r3.Vec{x, x, x}, tri, slack)
		}
		// The points within slack of a facet form one interval of the segment, so its hull is read.
		found := Span{Lo: math.Inf(1), Hi: math.Inf(-1)}
		fine := max(round, slack/64)
		pieces := 0
		var read func(lo, hi float64, depth int)
		read = func(lo, hi float64, depth int) {
			if lo >= found.Lo && hi <= found.Hi {
				return
			}
			x, y := at(lo), at(hi)
			if TriTriDistanceExceeds([3]r3.Vec{x, y, y}, tri, slack) {
				return
			}
			pieces++
			if within(lo) && within(hi) ||
				depth >= edgeClearDepth || pieces >= edgeClearPieces || y.Sub(x).Len() <= fine {
				found = Span{Lo: min(found.Lo, lo), Hi: max(found.Hi, hi)}
				return
			}
			m := lo + (hi-lo)/2
			read(lo, m, depth+1)
			read(m, hi, depth+1)
		}
		read(lo, hi, 0)
		if found.Lo <= found.Hi {
			dst = append(dst, found)
		}
		return true
	})
	return MergeSpans(dst)
}

// MergeSpans sorts s and joins the spans that overlap or touch.
func MergeSpans(s []Span) []Span {
	slices.SortFunc(s, func(a, b Span) int { return cmp.Compare(a.Lo, b.Lo) })
	out := s[:0]
	for _, next := range s {
		if n := len(out); n > 0 && next.Lo <= out[n-1].Hi {
			out[n-1].Hi = max(out[n-1].Hi, next.Hi)
			continue
		}
		out = append(out, next)
	}
	return out
}

// Walk is how far the line from p along the unit vector u stays within own and a face's bound of that face's facets,
// starting at p: 0 where p itself is farther from every one. It is at most limit.
func (c *EdgeClearance) Walk(p, u r3.Vec, own, limit float64, skip func(group int) bool) float64 {
	widest := 0.0
	for _, d := range c.Delta {
		widest = max(widest, d)
	}
	var spans []Span
	for length := min(limit, max(8*(own+widest), 1.0/16)); ; length = min(limit, 8*length) {
		q := p.Add(u.Scale(length))
		spans = c.Unproven(spans[:0], p, q, own, skip)
		if len(spans) == 0 || spans[0].Lo*length > 2*c.Round(p, q) {
			return 0
		}
		if spans[0].Hi < 1 {
			return spans[0].Hi * length
		}
		if length >= limit {
			return limit
		}
	}
}

// within returns the part of [0, 1] on which the line from vp to vq lies within band of zero.
func within(vp, vq, band float64) (float64, float64, bool) {
	if vp > band && vq > band || vp < -band && vq < -band {
		return 0, 0, false
	}
	if vp == vq {
		return 0, 1, true
	}
	a, b := (-band-vp)/(vq-vp), (band-vp)/(vq-vp)
	if a > b {
		a, b = b, a
	}
	lo, hi := max(a, 0), min(b, 1)
	return lo, hi, lo <= hi
}
