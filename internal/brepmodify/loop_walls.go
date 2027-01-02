package brepmodify

import (
	"context"
	"fmt"
	"maps"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
)

// loopWall is a plane wall beside a straight loop edge that is not a retained plane normal to the face
// (agent-docs/modify-design.md Part M §15a, "Slanted walls"). The zero value is a wall normal to the face.
type loopWall struct {
	// lean is the cosine between the outward normals of the face and the wall: positive where they meet at more than a
	// right angle, negative where the wall runs back under the face.
	lean float64
	// held lists the wall's faces where it is one flat true face of held facets, and is nil for a retained plane. width is
	// how far the wall reaches from the edge, and off how far its held vertices lie off one plane.
	held       []*topo.Face
	width, off float64
	// stated is set where the bevel's producer stated its plane on this body (topo.Body.SplitPlanes). Then off is how far
	// the plane may lie from the edge and from the true wall.
	stated bool
}

const (
	// maxWallLean bounds loopWall.lean: past it the bevel runs nearly along the wall or the face.
	maxWallLean = 0.95
	// heldFlat is how far, in millimetres, the vertices of a held wall may lie off one plane.
	heldFlat = 1e-9
	// sameEnd is how far apart, in t, two used-up segments may end and still end at one layer. Mirrored segments end
	// apart by rounding alone.
	sameEnd = 1e-12
)

// slope is how far the bevel moves into the material for each unit of height, so that it leaves the face and the wall at
// the same setback: tan(θ/2) for the angle θ between them, 1 for a right angle.
func (w loopWall) slope() float64 {
	if w.lean == 0 {
		return 1
	}
	return (1 + w.lean) / math.Sqrt(1-w.lean*w.lean)
}

// slanted reports whether a segment of l has a wall that is not normal to the face.
func (l *chamferLoop) slanted() bool {
	return slices.ContainsFunc(l.segs, func(s loopSeg) bool { return s.wall.lean != 0 })
}

// readsWalls reports whether a segment of l has a wall that slantedWall read.
func (l *chamferLoop) readsWalls() bool {
	return slices.ContainsFunc(l.segs, func(s loopSeg) bool { return s.wall.width > 0 })
}

// behind reports whether p lies on the material side of the plane of segment s's wall by more than tol.
func (l *chamferLoop) behind(s loopSeg, p r3.Vec, tol float64) bool {
	into := l.materialNormal(s, s.p0)
	out := l.n.Scale(s.wall.lean).
		Sub(l.u.Scale(into.x).Add(l.v.Scale(into.y)).Scale(math.Sqrt(1 - s.wall.lean*s.wall.lean)))
	return p.Sub(l.to3(s.p0, 0)).Dot(out) < -tol
}

// cornerFaces is own with the faces of body that the band m may also meet: the bevel runs onto the face next behind a
// loop corner where one of the corner's walls ends within the setback. Such a face borders both walls of the corner.
// Every facet of it that the band can reach lies behind the loop's plane and behind the wall of each segment whose part
// of the band it reaches, so all it bounds there is material between that wall and its bevel. ends also reads a held
// corner part way along a straight side of such a face by that side's ends (heldCorners.sideEnds).
func (l *chamferLoop) cornerFaces(body *topo.Body, fp facetedrecord.Payload, m cutterMesh,
	own map[int]struct{}, ends bool) map[int]struct{} {
	faces := topobuild.Faces(body)
	// beside[truePart(f)] holds the segments whose walls f borders.
	beside := map[any]map[int]struct{}{}
	wallOf := map[*topo.Face][]int{l.face: {loopPlane}}
	for i, s := range l.segs {
		walls := s.wall.held
		if walls == nil {
			walls = l.edges[i].Faces
		}
		for _, w := range walls {
			if w == l.face {
				continue
			}
			wallOf[w] = append(wallOf[w], i)
			for _, loop := range w.Loops {
				for _, ce := range loop.CoEdges {
					for _, f := range ce.Edge.Faces {
						if beside[truePart(f)] == nil {
							beside[truePart(f)] = map[int]struct{}{}
						}
						beside[truePart(f)][i] = struct{}{}
					}
				}
			}
		}
	}
	c := readHeldCorners(faces, fp, wallOf)
	c.ends = ends
	out := maps.Clone(own)
	for index, f := range faces {
		if _, ok := own[index]; ok {
			continue
		}
		corner := false
		for i := range beside[truePart(f)] {
			_, next := beside[truePart(f)][(i+1)%len(l.segs)]
			corner = corner || next
		}
		if corner && flatFace(f) && l.facetsBehind(index, m, c) {
			out[index] = struct{}{}
		}
	}
	return out
}

// wallCorner names a held vertex that is a corner of the wall of segment seg, or of the loop's face for loopPlane.
type wallCorner struct{ seg, vert int }

const loopPlane = -1

// truePart names the true face that f is, or that it is one of several parts of.
func truePart(f *topo.Face) any {
	if split := f.Split(); split != nil {
		return split
	}
	return f
}

// heldCorners is what facetsBehind reads of a body's mesh fp. on lists the corners of the loop's walls and of its face,
// across gives the face of the facet that runs along a directed mesh edge, and corners the facet corners of a true face.
type heldCorners struct {
	faces   []*topo.Face
	fp      facetedrecord.Payload
	on      map[wallCorner]struct{}
	across  map[[2]int]int
	corners map[any][]int
	// ends lets a flat face's straight sides be read whole: a side may be proven straight from any part of the run it
	// shares with its neighbour, and a held corner part way along it stands for the side's ends. runs caches, per true
	// face, the mesh sides that bound it.
	ends bool
	runs map[any]*faceRuns
}

// readHeldCorners reads fp, the mesh of the body with the faces faces. wallOf lists the segments that a face is a wall of.
func readHeldCorners(faces []*topo.Face, fp facetedrecord.Payload, wallOf map[*topo.Face][]int) heldCorners {
	c := heldCorners{faces: faces, fp: fp, on: map[wallCorner]struct{}{}, across: map[[2]int]int{}, corners: map[any][]int{},
		runs: map[any]*faceRuns{}}
	for ti, t := range fp.Tris {
		index := fp.FaceOf[ti]
		f := faces[index]
		c.corners[truePart(f)] = append(c.corners[truePart(f)], t[0], t[1], t[2])
		for k, v := range t {
			c.across[[2]int{v, t[(k+1)%3]}] = index
			for _, i := range wallOf[f] {
				c.on[wallCorner{seg: i, vert: v}] = struct{}{}
			}
		}
	}
	return c
}

// straight reports whether the true boundary between the flat face index and the face other is proven straight along
// their mesh edge from v to w: both true faces are flat and lie in different planes, or each edge they share is a line.
// A boundary between two parts of one true face bounds nothing.
func (c heldCorners) straight(index, other, v, w int) bool {
	f, o := c.faces[index], c.faces[other]
	if truePart(f) == truePart(o) {
		return true
	}
	if flatFace(o) && c.offOnePlane(v, w, c.farthest(truePart(f), v, w), c.farthest(truePart(o), v, w)) {
		return true
	}
	if c.ends && flatFace(f) && flatFace(o) && c.apart(f, o) {
		return true
	}
	shared := false
	for _, loop := range f.Loops {
		for _, ce := range loop.CoEdges {
			if !slices.Contains(ce.Edge.Faces, o) {
				continue
			}
			if _, line := ce.Edge.Curve.(surfacegeom.Line3); !line {
				return false
			}
			shared = true
		}
	}
	return shared
}

// farthest is the facet corner of the true face part that lies farthest from the line through v and w.
func (c heldCorners) farthest(part any, v, w int) int {
	at, far := v, -1.0
	along := c.fp.Verts[w].Sub(c.fp.Verts[v])
	for _, i := range c.corners[part] {
		if d := c.fp.Verts[i].Sub(c.fp.Verts[v]).Cross(along).Len(); d > far {
			at, far = i, d
		}
	}
	return at
}

// offOnePlane reports whether the true places of the four held corners are proven not to lie in one plane. If they did,
// every held corner would lie within its bound of that plane, so the tetrahedron they span would be at most twice the
// largest bound wide. Its width is the least of its four heights and of the three distances between the planes through
// two opposite sides, and each of those is six times its volume over the length of a cross product. The comparison is
// exact.
func (c heldCorners) offOnePlane(i, j, k, l int) bool {
	bound, ok := proof.DyOf(max(c.fp.VertexBound[i], c.fp.VertexBound[j], c.fp.VertexBound[k], c.fp.VertexBound[l]))
	if !ok {
		return false
	}
	at := proof.DyVec(c.fp.Verts[i])
	from := func(v int) proof.DyV3 { return proof.DvSub(proof.DyVec(c.fp.Verts[v]), at) }
	a, b, d := from(j), from(k), from(l)
	ab, ad, bd := proof.DvSub(b, a), proof.DvSub(d, a), proof.DvSub(d, b)
	widest := proof.DyZero() // the square of the longest cross product
	for _, n := range []proof.DyV3{proof.DvCross(a, b), proof.DvCross(b, d), proof.DvCross(d, a), proof.DvCross(ab, ad),
		proof.DvCross(a, bd), proof.DvCross(b, ad), proof.DvCross(d, ab)} {
		widest = proof.DyMax(widest, proof.DvDot(n, n))
	}
	volume := proof.DvDot(proof.DvCross(a, b), d)
	allowed := proof.DyMul(proof.DyInt(4), proof.DyMul(bound, bound))
	return proof.DyCmp(proof.DyMul(volume, volume), proof.DyMul(allowed, widest)) > 0
}

// faceRuns is the boundary of one true face on the mesh: the corners after and before each corner on it, the true faces
// across its sides there, and the longest side it shares with each.
type faceRuns struct {
	next, prev map[int][]int
	across     map[int]map[any]*topo.Face
	longest    map[any][2]int
}

// runsOf reads the runs of the true face part, once.
func (c heldCorners) runsOf(part any) *faceRuns {
	if r, ok := c.runs[part]; ok {
		return r
	}
	r := &faceRuns{next: map[int][]int{}, prev: map[int][]int{}, across: map[int]map[any]*topo.Face{},
		longest: map[any][2]int{}}
	length := func(e [2]int) float64 { return c.fp.Verts[e[1]].Sub(c.fp.Verts[e[0]]).Len() }
	for e, index := range c.across {
		if truePart(c.faces[index]) != part {
			continue
		}
		var other *topo.Face // nil where no facet lies across
		var key any
		if j, ok := c.across[[2]int{e[1], e[0]}]; ok {
			other = c.faces[j]
			key = truePart(other)
			if key == part {
				continue
			}
		}
		r.next[e[0]] = append(r.next[e[0]], e[1])
		r.prev[e[1]] = append(r.prev[e[1]], e[0])
		for _, v := range e {
			if r.across[v] == nil {
				r.across[v] = map[any]*topo.Face{}
			}
			r.across[v][key] = other
		}
		if other == nil {
			continue
		}
		// The map's order must not choose among sides of one length.
		best, ok := r.longest[key]
		if d := length(e); !ok || d > length(best) || d == length(best) && slices.Compare(e[:], best[:]) < 0 {
			r.longest[key] = e
		}
	}
	c.runs[part] = r
	return r
}

// apart reports whether the flat true faces f and o are proven to lie in different planes, read from the longest mesh
// side they share. Their whole common boundary then lies on the one line where the planes meet.
func (c heldCorners) apart(f, o *topo.Face) bool {
	side, ok := c.runsOf(truePart(f)).longest[truePart(o)]
	if !ok {
		return false
	}
	v, w := side[0], side[1]
	return c.offOnePlane(v, w, c.farthest(truePart(f), v, w), c.farthest(truePart(o), v, w))
}

// sideEnds reports whether the held corner v lies part way along a straight side of the flat face index, and returns
// that side's two ends. The boundary passes through v once, with one flat face in another plane on both of its mesh
// sides, so v is no corner of the true face: where both ends lie behind a plane, so does the side between them.
func (c heldCorners) sideEnds(index, v int) (ends [2]int, ok bool) {
	f := c.faces[index]
	r := c.runsOf(truePart(f))
	if len(r.across[v]) != 1 {
		return ends, false
	}
	var o *topo.Face
	for _, face := range r.across[v] {
		o = face
	}
	if o == nil || !flatFace(o) || !c.apart(f, o) {
		return ends, false
	}
	part := truePart(o)
	along := func(u int) bool {
		_, one := r.across[u][part]
		return one && len(r.across[u]) == 1 && len(r.next[u]) == 1 && len(r.prev[u]) == 1
	}
	if !along(v) {
		return ends, false
	}
	for k, step := range []map[int][]int{r.prev, r.next} {
		u := v
		for n := 0; along(u); n++ {
			if n > len(r.next) {
				return ends, false // the run closes on itself
			}
			u = step[u][0]
		}
		ends[k] = u
	}
	return ends, true
}

// flatFace reports whether the true face f is known to be part of one plane.
func flatFace(f *topo.Face) bool {
	if split := f.Split(); split != nil {
		return split.Flat
	}
	_, plane := f.Surface.(surfacegeom.Plane)
	return plane && retainedTag(f)
}

// straightSides reports whether the sides of the facet t of face index that bound the face are straight where they come
// within reach of a box of near.
func (c heldCorners) straightSides(index int, t [3]int, near []facetBox, reach float64) bool {
	for k, v := range t {
		w := t[(k+1)%3]
		other, ok := c.across[[2]int{w, v}]
		if ok && other == index {
			continue
		}
		side := boxOfPoints([]r3.Vec{c.fp.Verts[v], c.fp.Verts[w]}).grown(reach)
		if slices.ContainsFunc(near, side.meets) && (!ok || !c.straight(index, other, v, w)) {
			return false
		}
	}
	return true
}

// facetsBehind reports whether every facet of face index lies behind the loop's plane and behind the walls of the
// segments whose parts of the band m its box meets. A corner that on lists for a wall lies on the true wall, as the two
// faces share it. Every other corner must lie behind the wall by more than its bound. The face is flat, and the sides of
// those facets on its boundary must be straight where the band can reach them, so it bulges past neither the facets nor a
// wall there.
func (l *chamferLoop) facetsBehind(index int, m cutterMesh, c heldCorners) bool {
	fp := c.fp
	for ti, t := range fp.Tris {
		if fp.FaceOf[ti] != index {
			continue
		}
		tol := max(fp.VertexBound[t[0]], fp.VertexBound[t[1]], fp.VertexBound[t[2]]) + heldFlat
		box := boxOfFacet(fp.Verts, t).grown(tol + m.bound)
		for i, s := range l.segs {
			if !slices.ContainsFunc(m.regions[i], box.meets) {
				continue
			}
			if s.arc || !c.straightSides(index, t, m.regions[i], tol+m.bound) {
				return false
			}
			room := tol
			if s.wall.held != nil {
				room += l.wallBound
			}
			corners := t[:]
			if c.ends {
				corners = nil
				for _, v := range t {
					if ends, ok := c.sideEnds(index, v); ok {
						corners = append(corners, ends[0], ends[1])
					} else {
						corners = append(corners, v)
					}
				}
			}
			for _, v := range corners {
				p := fp.Verts[v]
				// A side's end may lie outside the facet, under a wider bound than the facet's own.
				tol, room := tol, room
				if wider := fp.VertexBound[v] + heldFlat; wider > tol {
					tol, room = wider, room+wider-tol
				}
				// The two distances below are read in floats, from the loop's origin and from the segment.
				round := surfaceRound(p, max(p.Sub(l.origin).Len(), p.Sub(l.to3(s.p0, 0)).Len()))
				if _, shared := c.on[wallCorner{seg: loopPlane, vert: v}]; !shared && p.Sub(l.origin).Dot(l.n) >= -(tol+round) {
					return false
				}
				if _, shared := c.on[wallCorner{seg: i, vert: v}]; !shared && !l.behind(s, p, room+round) {
					return false
				}
			}
		}
	}
	return true
}

// shift is how far the section at t moves the segment s into the material. t is the shift of a segment whose wall is
// normal to the face; every segment moves by the setback at the face itself.
func (l *chamferLoop) shift(s loopSeg, t float64) float64 {
	if s.wall.lean == 0 {
		return t - l.out
	}
	moved := l.size + s.wall.slope()*(t-l.size)
	if l.out > 0 {
		moved = min(moved, t) // an undercut wall's bevel ends nearer than the band's far side must lie
	}
	return moved - l.out
}

// farSection is the far boundary of a band cutter: the loop moved by band out of the material. A bevel at an
// obtuse wall moves out farther than over below the face, so its band starts from its section at -over instead.
func (l *chamferLoop) farSection(over, band float64) (section, error) {
	if !l.slanted() {
		return l.sectionAt(-band)
	}
	far := *l
	far.out = band - over
	return far.sectionAt(-over)
}

// slantedWall reads the wall beside the straight edge e of the face with outward normal l.n: a retained plane at any
// angle, or a face of held facets that lie in one plane. It returns the wall and the largest setback along it.
func (l *chamferLoop) slantedWall(body *topo.Body, wall *topo.Face, e *topo.Edge) (loopWall, float64, bool) {
	along, ok := e.End.Position.Sub(e.Start.Position).Normalize()
	if !ok {
		return loopWall{}, 0, false
	}
	var out loopWall
	var normal r3.Vec
	switch s := wall.Surface.(type) {
	case surfacegeom.Plane:
		if _, line := e.Curve.(surfacegeom.Line3); !line || !retainedTag(wall) {
			return loopWall{}, 0, false
		}
		if normal, ok = s.Frame.N().Normalize(); !ok || math.Abs(normal.Dot(along)) > heldFlat {
			return loopWall{}, 0, false
		}
		if wall.Reversed {
			normal = normal.Scale(-1)
		}
	case surfacegeom.Faceted:
		// Rounding leaves the layers of an earlier chamfer's bevel on several planes, so one true face is several faces.
		for _, f := range topobuild.Faces(body) {
			if f == wall || wall.Split() != nil && f.Split() == wall.Split() {
				out.held = append(out.held, f)
			}
		}
		if normal, out.off, ok = heldPlane(body, out.held, e.Start.Position, along); !ok {
			return loopWall{}, 0, false
		}
		if n, off, ok := statedPlane(body, wall, e, normal); ok {
			normal, out.off, out.stated = n, off, true
		}
	default:
		return loopWall{}, 0, false
	}
	out.lean = normal.Dot(l.n)
	if math.Abs(out.lean) > maxWallLean {
		return loopWall{}, 0, false
	}
	if math.Abs(out.lean) <= loopEps {
		out.lean = 0
	}
	// down runs along the wall, square to the edge, away from the face.
	down, ok := l.n.Sub(normal.Scale(l.n.Dot(normal))).Normalize()
	if !ok {
		return loopWall{}, 0, false
	}
	parts := out.held
	if parts == nil {
		parts = []*topo.Face{wall}
	}
	for _, f := range parts {
		for _, loop := range f.Loops {
			for _, ce := range loop.CoEdges {
				if ce.Edge.Start == nil || ce.Edge.End == nil {
					return loopWall{}, 0, false
				}
				for _, v := range []*topo.Vertex{ce.Edge.Start, ce.Edge.End} {
					out.width = max(out.width, -v.Position.Sub(e.Start.Position).Dot(down))
				}
			}
		}
	}
	return out, out.width, out.width > 0
}

// heldPlane is the outward normal of the plane the held facets of the faces walls lie in, through the edge at start along
// the unit direction along, and how far their vertices leave it. It reports false for walls not flat to heldFlat.
func heldPlane(body *topo.Body, walls []*topo.Face, start, along r3.Vec) (r3.Vec, float64, bool) {
	fp, ok := body.Payload.(facetedrecord.Payload)
	if !ok || len(fp.FaceOf) != len(fp.Tris) {
		return r3.Vec{}, 0, false
	}
	faces := topobuild.Faces(body)
	own := map[int]bool{}
	for _, w := range walls {
		own[slices.Index(faces, w)] = true
	}
	var facets []int
	var total r3.Vec
	for i, t := range fp.Tris {
		if !own[fp.FaceOf[i]] {
			continue
		}
		facets = append(facets, i)
		a, b, c := fp.Verts[t[0]], fp.Verts[t[1]], fp.Verts[t[2]]
		total = total.Add(b.Sub(a).Cross(c.Sub(a)))
	}
	// The plane holds the edge, so only the turn about the edge is read from the facets.
	normal, ok := total.Sub(along.Scale(total.Dot(along))).Normalize()
	if !ok {
		return r3.Vec{}, 0, false
	}
	off := 0.0
	for _, i := range facets {
		for _, v := range fp.Tris[i] {
			off = max(off, math.Abs(fp.Verts[v].Sub(start).Dot(normal)))
		}
	}
	return normal, off, off <= heldFlat
}

// statedPlane reads the plane that the producer of the bevel wall stated on this body: its normal, turned to the side of
// the held normal, and a bound on how far the plane lies from the ends of e and from the true wall.
func statedPlane(body *topo.Body, wall *topo.Face, e *topo.Edge, held r3.Vec) (r3.Vec, float64, bool) {
	plane, ok := body.SplitPlaneOf(wall.Split())
	if !ok {
		return r3.Vec{}, 0, false
	}
	normal, ok := plane.Frame.N().Normalize()
	if !ok {
		return r3.Vec{}, 0, false
	}
	if normal.Dot(held) < 0 {
		normal = normal.Scale(-1)
	}
	off := 0.0
	for _, p := range []r3.Vec{e.Start.Position, e.End.Position} {
		off = max(off, math.Abs(p.Sub(plane.Frame.Origin()).Dot(normal)))
	}
	return normal, plane.Delta + off + surfaceRound(e.Start.Position, e.End.Position.Sub(e.Start.Position).Len()), true
}

// slantedBevel is the plane of the bevel of setback d along the straight segment s beside a wall that slantedWall read,
// where the segment's true edge lies within bound of it. wallBound is how far a held wall moves the bevel, 0 without one.
func (l *chamferLoop) slantedBevel(s loopSeg, bound, d float64) (bevelFrame, bool) {
	into, k := l.materialNormal(s, s.p0), s.wall.slope()
	t := s.p1.sub(s.p0).unit()
	frame, err := r3.NewFrame(l.to3(s.p0.add(into.scale(d)), 0), l.u.Scale(t.x).Add(l.v.Scale(t.y)),
		l.u.Scale(into.x*k).Add(l.v.Scale(into.y*k)).Add(l.n))
	return bevelFrame{frame: frame, delta: (2+k)*bound + l.wallBound + surfaceRound(l.to3(s.p0, 0), (1+k)*d)}, err == nil
}

// flatBevels gives the plane of the bevel along each straight segment whose edge bounds its true curve.
func (l *chamferLoop) flatBevels(d float64) map[int]bevelFrame {
	if len(l.edges) != len(l.segs) {
		return nil
	}
	out := map[int]bevelFrame{}
	for i, s := range l.segs {
		if s.arc || s.held {
			continue
		}
		if bound, ok := l.lineBound(i); ok {
			if b, ok := l.slantedBevel(s, bound, d); ok {
				out[i] = b
			}
		}
	}
	return out
}

// lineBound bounds how far the true edge of the straight segment i lies from the held one: the edge's own bound, or for
// an edge that states none, what the two planes give. The loop's face is a retained plane and so is a wall that is not a
// held one, so the true edge is where they meet, or within wallBound of there at a held wall. A line within a of one
// plane and b of the other lies within (a+b)/sin of the angle between them, and maxWallLean keeps that sine above 0.3.
func (l *chamferLoop) lineBound(i int) (float64, bool) {
	e := l.edges[i]
	if e.CurveBounded {
		return e.CurveBound, e.CurveBound >= 0 && !math.IsInf(e.CurveBound, 0)
	}
	if e.Start == nil || e.End == nil || !retainedTag(l.face) || l.face.InsetPlane {
		return 0, false
	}
	ends := []r3.Vec{e.Start.Position, e.End.Position}
	off := 0.0
	for _, f := range e.Faces {
		plane, ok := f.Surface.(surfacegeom.Plane)
		if l.segs[i].wall.held != nil && f != l.face {
			continue
		}
		if !ok || !retainedTag(f) || f.InsetPlane {
			return 0, false
		}
		n, ok := plane.Frame.N().Normalize()
		if !ok {
			return 0, false
		}
		far := 0.0
		for _, p := range ends {
			far = max(far, math.Abs(p.Sub(plane.Frame.Origin()).Dot(n)))
		}
		off += far
	}
	return 4*off + 4*surfaceRound(ends[0], ends[1].Sub(ends[0]).Len()), len(e.Faces) == 2
}

// straightBound bounds how far verts, the corners of a cutter of a loop of lines alone, lie from the true cutter's: no
// chord stands for an arc, so a corner is off by its own rounding and by how far the loop's edges lie from their true
// places, each grown by the mitre beside a short segment and by the sharpest corner it meets (wallsSettled). d is the
// setback and over the cutter's overshoot. It reports false where an edge states no bound, and for a loop squareAndTurning
// does not take.
func (l *chamferLoop) straightBound(verts []r3.Vec, d, over float64) (float64, bool) {
	if !l.squareAndTurning() {
		return 0, false
	}
	round := placeRound(verts, l.origin, 0, 0)
	bound := 0.0
	for i, s := range l.segs {
		edge, ok := l.lineBound(i)
		if !ok {
			return 0, false
		}
		b := proofbound.AbsSumUpper(edge, round)
		bound = max(bound, 4*b*(1+2*maxMitre*(d+over)/s.p0.dist(s.p1))/l.cornerSine(i))
	}
	return bound, !math.IsInf(bound, 0) && !math.IsNaN(bound)
}

// turnBound is how far a cutter corner of a nearly straight turn may lie from the true one, over the count segments from
// first: a segment that meets another at a sine under minStraightTurn takes straightBound's term, with loopEps*h for a
// wall read as square that leans by a rounding. It is 0 for a loop with no such turn. h is the largest offset the cutter
// takes its sections at, and verts bound the cutter, for the rounding. An edge that states no bound is taken as held, as
// the rest of the cutter takes it.
func (l *chamferLoop) turnBound(verts []r3.Vec, h float64, first, count int) float64 {
	n := len(l.segs)
	round, bound := 0.0, 0.0
	for k := range count {
		i := (first + k) % n
		s := l.segs[i]
		if s.arc || s.held {
			continue
		}
		sine := l.cornerSine(i)
		if sine >= minStraightTurn {
			continue
		}
		if round == 0 {
			round = placeRound(verts, l.origin, 0, 0)
		}
		edge := 0.0
		if len(l.edges) == n {
			if b, ok := l.lineBound(i); ok {
				edge = b
			}
		}
		b := proofbound.AbsSumUpper(edge, round, loopEps*h)
		bound = max(bound, 4*b*(1+2*maxMitre*h/s.p0.dist(s.p1))/sine)
	}
	return bound
}

// lineJoins bounds the joins of two straight segments that turn by a sine under touchSine and whose bevels are not
// proven to move by one offset, over the count segments from first; closed joins the last to the first. corner takes such
// a join as one line, but bevels that move apart cross that difference over the turn away. The result is how far that may
// put a cutter corner from the true one (roundedJoin), 0 for a loop with no such join; a join it cannot bound is
// ErrUnsupported. h is the largest offset the cutter takes its sections at. Segments whose held ends run exactly on one
// line have no crossing.
func (l *chamferLoop) lineJoins(h float64, first, count int, closed bool) (float64, error) {
	n := len(l.segs)
	if l.circle || len(l.edges) != n || l.face == nil {
		return 0, nil
	}
	bound := 0.0
	check := func(i, j int) error {
		a, b := l.segs[i], l.segs[j]
		if a.arc || b.arc || a.held || b.held || !touches(a, b) || exactlyParallel(a, b) || l.sameOffset(i, j) {
			return nil
		}
		if b, ok := l.roundedJoin(i, j, h); ok {
			bound = max(bound, b)
			return nil
		}
		return fmt.Errorf(`%w: the loop chamfer joins two edges that nearly run on one line beside walls not proven to `+
			`lean alike`, decaderr.ErrUnsupported)
	}
	for k := range count {
		i := (first + k) % n
		if !closed && k == count-1 {
			break
		}
		if err := check(i, (i+1)%n); err != nil {
			return 0, err
		}
		if j := l.beside(i, 1); closed && j != i && !l.isEaten(i, math.Inf(1)) {
			if err := check(i, j); err != nil {
				return 0, err
			}
		}
	}
	if bound > 0 {
		bound = proofbound.AbsSumUpper(bound, l.edgeDrift(h))
	}
	return bound, nil
}

// edgeDrift bounds how far the loop's straight edges lying off their true places move a cutter corner at the offset h: each
// edge's lineBound and rounding, three times over for the bevel it carries (slantedBevel), grown by the mitre beside a
// short segment. An edge that states no bound is taken as held, as the rest of the cutter takes it.
func (l *chamferLoop) edgeDrift(h float64) float64 {
	drift := 0.0
	for i, s := range l.segs {
		if s.arc || s.held {
			continue
		}
		edge, ok := l.lineBound(i)
		if !ok {
			continue
		}
		ends := []r3.Vec{l.edges[i].Start.Position, l.edges[i].End.Position}
		off := proofbound.AbsSumUpper(edge, placeRound(ends, l.origin, 0, 0))
		drift = max(drift, 3*off*(1+2*maxMitre*h/s.p0.dist(s.p1)))
	}
	return drift
}

// roundedJoin bounds the crossing of the bevels of the straight segments i and j, whose walls are read as square to the
// face (lean 0) while their stored axes need not be exactly so. A wall whose exact normal leans moves its bevel at depth h
// by at most 2h times the exact dot of the two stored normals, which are unit to rounding. The crossing lies the two
// moves together over the sine of the true turn away. That sine is the exact sine of the held directions less what each
// true edge may turn from its held one, its lineBound and rounding at both ends over its length. It reports false where
// the walls are not such planes, where an edge states no bound, where no positive sine is left, and where the crossing
// would pass half the shorter segment.
func (l *chamferLoop) roundedJoin(i, j int, h float64) (float64, bool) {
	capPlane, ok := l.face.Surface.(surfacegeom.Plane)
	if !ok {
		return 0, false
	}
	up := storedNormal(capPlane.Frame)
	move, slack, short := 0.0, 0.0, math.Inf(1)
	var along [2]proof.DyV3
	var length [2]float64
	for k, seg := range []int{i, j} {
		s := l.segs[seg]
		if s.wall.held != nil || s.wall.lean != 0 {
			return 0, false
		}
		normal, ok := l.wallNormal(seg)
		if !ok {
			return 0, false
		}
		edge, ok := l.lineBound(seg)
		if !ok {
			return 0, false
		}
		length[k] = s.p0.dist(s.p1)
		short = min(short, length[k])
		move = proofbound.AbsSumUpper(move, 2*h*proof.DyFloatUp(proof.DyAbs(proof.DvDot(normal, up))))
		ends := []r3.Vec{l.edges[seg].Start.Position, l.edges[seg].End.Position}
		off := proofbound.AbsSumUpper(edge, placeRound(ends, l.origin, 0, 0))
		slack = proofbound.AbsSumUpper(slack, proofbound.DivUpper(2*off, length[k]))
		along[k] = proof.DvSub(proof.DyVec(r3.Vec{X: s.p1.x, Y: s.p1.y}), proof.DyVec(r3.Vec{X: s.p0.x, Y: s.p0.y}))
	}
	// The lengths are rounded, so the sine is read down by far more than they are off by.
	cross := proof.DvCross(along[0], along[1])
	sine := proof.DySqrtDown(proof.DvDot(cross, cross))/(length[0]*length[1])*(1-0x1p-40) - slack
	if !(sine > 0) {
		return 0, false
	}
	far := proofbound.DivUpper(move, sine)
	if !(far <= short/2) {
		return 0, false
	}
	return proofbound.AbsSumUpper(far, move), true
}

// wallNormal is the stored normal of the plane wall beside segment i, formed exactly (storedNormal).
func (l *chamferLoop) wallNormal(i int) (proof.DyV3, bool) {
	for _, f := range l.edges[i].Faces {
		if f != l.face {
			plane, ok := f.Surface.(surfacegeom.Plane)
			if !ok {
				return proof.DyV3{}, false
			}
			return storedNormal(plane.Frame), true
		}
	}
	return proof.DyV3{}, false
}

// exactlyParallel reports whether the held segments a and b run in exactly one direction or its opposite.
func exactlyParallel(a, b loopSeg) bool {
	along := func(s loopSeg) proof.DyV3 {
		return proof.DvSub(proof.DyVec(r3.Vec{X: s.p1.x, Y: s.p1.y}), proof.DyVec(r3.Vec{X: s.p0.x, Y: s.p0.y}))
	}
	c := proof.DvCross(along(a), along(b))
	return proof.DvDot(c, c).IsZero()
}

// sameOffset reports whether the bevels of the straight segments i and j are proven to move by one offset at each
// height: one held wall, two walls stored exactly square to the face, or two walls stored exactly in parallel planes
// that read one lean.
func (l *chamferLoop) sameOffset(i, j int) bool {
	a, b := l.segs[i].wall, l.segs[j].wall
	if a.held != nil || b.held != nil {
		return slices.Equal(a.held, b.held)
	}
	capPlane, ok := l.face.Surface.(surfacegeom.Plane)
	na, okA := l.wallNormal(i)
	nb, okB := l.wallNormal(j)
	if !ok || !okA || !okB || a.lean != b.lean {
		return false
	}
	up := storedNormal(capPlane.Frame)
	if proof.DvDot(na, up).IsZero() && proof.DvDot(nb, up).IsZero() {
		return true
	}
	across := proof.DvCross(na, nb)
	return proof.DvDot(across, across).IsZero()
}

// storedNormal is the normal of a frame formed exactly from its stored axes: Frame.N is a rounded cross product.
func storedNormal(f r3.Frame) proof.DyV3 {
	return proof.DvCross(proof.DyVec(f.U()), proof.DyVec(f.V()))
}

// minStraightTurn is the least sine of the turn between neighbouring segments that straightBound takes, and under which
// turnBound grows a cutter's bound.
const minStraightTurn = 1e-3

// squareAndTurning reports whether the stored axes put every wall of the loop exactly square to the face, and every corner
// turns by a sine of at least minStraightTurn. Both bevels then move by the same offset, and their crossing is well
// placed. Where two segments nearly run on one line, a wall that leans only by a rounding (isNormalTo) offsets its
// bevel differently, and the crossing moves by that difference over the turn.
func (l *chamferLoop) squareAndTurning() bool {
	if len(l.edges) != len(l.segs) || l.face == nil {
		return false
	}
	capPlane, ok := l.face.Surface.(surfacegeom.Plane)
	if !ok {
		return false
	}
	up := storedNormal(capPlane.Frame)
	for i, s := range l.segs {
		next := l.segs[(i+1)%len(l.segs)]
		if s.wall.held != nil || !(turnSine(s.p1.sub(s.p0).unit(), next.p1.sub(next.p0).unit()) >= minStraightTurn) {
			return false
		}
		for _, f := range l.edges[i].Faces {
			if f == l.face {
				continue
			}
			wall, ok := f.Surface.(surfacegeom.Plane)
			if !ok || !proof.DvDot(storedNormal(wall.Frame), up).IsZero() {
				return false
			}
		}
	}
	return true
}

// bevelPlanes reads the planes of the flat bevels among the split faces of the cutter solid built from rims,
// and marks those faces flat.
func bevelPlanes(solid *topo.Body, rims MeshRims) []topo.SplitPlane {
	var out []topo.SplitPlane
	seen := map[*topo.SplitFace]struct{}{}
	for _, f := range topobuild.Faces(solid) {
		split := f.Split()
		if split == nil {
			continue
		}
		if _, ok := seen[split]; ok {
			continue
		}
		seen[split] = struct{}{}
		if b, ok := rims.Planes[split.Part]; ok {
			split.Flat = true
			out = append(out, topo.SplitPlane{Face: split, Frame: b.frame, Delta: b.delta})
		}
	}
	return out
}

// cutMoved reports whether the Cut that made out moved an operand to clear a contact. A bevel then lies off the plane its
// cutter was built with.
func cutMoved(out *topo.Body) bool {
	return slices.ContainsFunc(out.OperationWarnings, func(w opdiagnostic.Record) bool {
		return w.Code == opdiagnostic.CodeGapShiftApplied || w.Change != opdiagnostic.ChangeUnknown
	})
}

// wallsSettled reads how far the loop's held walls lie from their true planes, into l.wallBound. The bevel passes the
// edge moved by the setback d in the face and in the wall. The held edge and a point across the wall each lie within
// the vertex bound b of their true places, so the true wall turns by at most 2b over its width, which is d or more, and
// moves the bevel by at most 3b between its two lines. Past the edge's ends, up to where a mitre lies, that grows in
// proportion to the edge's length. One more b covers the rounding of this reading. A loop corner moves along the other
// bevel by that over the sine of the angle between the two edges (cornerSine).
func (l *chamferLoop) wallsSettled(ctx context.Context, body *topo.Body, d float64) error {
	if !slices.ContainsFunc(l.segs, func(s loopSeg) bool { return s.wall.held != nil }) {
		return nil
	}
	fp, ok, err := facetedrecord.SettledNear(ctx, body, facetedrecord.NearBlend(body, l.edges, d))
	if err != nil {
		return err
	}
	if !ok || len(fp.VertexBound) != len(fp.Verts) || len(fp.FaceOf) != len(fp.Tris) {
		return errWallBound
	}
	faces := topobuild.Faces(body)
	for i, s := range l.segs {
		if s.wall.held == nil {
			continue
		}
		// Every corner of the wall counts, so b also holds for the edge and for the wall's far side.
		b := 0.0
		for ti, t := range fp.Tris {
			if s.wall.stated || !slices.Contains(s.wall.held, faces[fp.FaceOf[ti]]) {
				continue
			}
			for _, v := range t {
				b = max(b, fp.VertexBound[v])
			}
		}
		if b += s.wall.off; !(b >= 0) || math.IsInf(b, 0) {
			return errWallBound
		}
		l.wallBound = max(l.wallBound, 4*b*(1+2*maxMitre*d/s.p0.dist(s.p1))/l.cornerSine(i))
	}
	return nil
}

// cornerSine is the smallest sine of the angle between the straight segment i and the straight segments it can meet at a
// corner of a section, 1 at most. A segment that runs on along the same line has no such corner.
func (l *chamferLoop) cornerSine(i int) float64 {
	n, s, sine := len(l.segs), l.segs[i], 1.0
	along := s.p1.sub(s.p0).unit()
	for _, j := range []int{(i + n - 1) % n, (i + 1) % n, l.beside(i, -1), l.beside(i, 1)} {
		o := l.segs[j]
		if o.arc {
			continue
		}
		// touches takes a sine under touchSine, so this one takes the rest.
		if across := turnSine(along, o.p1.sub(o.p0).unit()); across >= touchSine {
			sine = min(sine, across)
		}
	}
	return sine
}

var errWallBound = fmt.Errorf(`%w: the loop chamfer reads a wall of held facets with no bound`, decaderr.ErrUnsupported)

// maxMitre is how many times its shift a mitre corner may lie from the loop's own corner (chamferLoop.corner).
const maxMitre = 8

// eatenSeg is a straight segment that the moved loop uses up: from the section at t on, its two neighbours meet.
type eatenSeg struct {
	seg int
	t   float64
}

// readEaten lists, in the order they go, the straight segments between two straight neighbours that the section moved by
// the setback d has used up (agent-docs/modify-design.md Part M §15a, "Used-up edges"). The length of a segment
// between two lines is linear in t, so its end is read from two sections. It lists nothing for a loop whose section at d
// keeps every segment, or that no such list makes whole. It stops at a list that has no cutter within the ceiling on
// facets: each used-up segment adds a layer of two facets a segment.
func (l *chamferLoop) readEaten(ctx context.Context, d float64) error {
	if l.circle {
		return nil
	}
	if _, err := l.sectionAt(d); err == nil {
		return nil
	}
	n := len(l.segs)
	budget := proofbound.NewWorkBudget(ctx)
	ends := make([]float64, n) // the t at which each remaining segment ends, +Inf for one that does not
	read := func(i int) error {
		ends[i] = math.Inf(1)
		if t, ok := l.endOf(i, d); ok {
			ends[i] = t
		}
		return budget.Step()
	}
	for i := range n {
		if err := read(i); err != nil {
			return err
		}
	}
	for n-len(l.eaten) > 3 {
		next := eatenSeg{seg: -1, t: math.Inf(1)}
		for i, t := range ends {
			if err := budget.Step(); err != nil {
				return err
			}
			if t < next.t {
				next = eatenSeg{seg: i, t: t}
			}
		}
		if next.seg < 0 {
			break
		}
		if 2*n*(len(l.eaten)+1) > loftmesh.MaxLoftAuditTriangles {
			l.eaten = nil
			return nil
		}
		if k := len(l.eaten); k > 0 && next.t < l.eaten[k-1].t+sameEnd {
			next.t = l.eaten[k-1].t
		}
		l.eaten = append(l.eaten, next)
		// Only the two segments that now meet have a new neighbour.
		ends[next.seg] = math.Inf(1)
		for _, step := range []int{-1, 1} {
			if i := l.beside(next.seg, step); !l.segs[i].arc {
				if err := read(i); err != nil {
					return err
				}
			}
		}
	}
	if _, err := l.sectionAt(d); err != nil {
		l.eaten = nil
	}
	return nil
}

// endOf is the t in (0, d] at which segment i has no length left between its remaining neighbours.
func (l *chamferLoop) endOf(i int, d float64) (float64, bool) {
	prev, next := l.beside(i, -1), l.beside(i, 1)
	s := l.segs[i]
	if s.arc || prev == next || l.segs[prev].arc || l.segs[next].arc {
		return 0, false
	}
	length := func(t float64) (float64, bool) {
		a, okA := l.lineCorner(l.segs[prev], s, t)
		b, okB := l.lineCorner(s, l.segs[next], t)
		return b.sub(a).dot(s.p1.sub(s.p0).unit()), okA && okB
	}
	l0, ok0 := length(0)
	l1, ok1 := length(d)
	if !ok0 || !ok1 || !(l0 > 0) || l1 > 0 {
		return 0, false
	}
	return d * l0 / (l0 - l1), true
}

// lineCorner is where the straight segments a and b, moved to the section at t, cross.
func (l *chamferLoop) lineCorner(a, b loopSeg, t float64) (pt2, bool) {
	ca, errA := l.moved(a, l.shift(a, t))
	cb, errB := l.moved(b, l.shift(b, t))
	if errA != nil || errB != nil || touches(a, loopSeg{p0: a.p1, p1: a.p1.add(b.p1.sub(b.p0))}) {
		return pt2{}, false
	}
	at := intersect(ca, cb)
	if len(at) != 1 {
		return pt2{}, false
	}
	return at[0], true
}

// isEaten reports whether segment i is used up in the section at t.
func (l *chamferLoop) isEaten(i int, t float64) bool {
	return slices.ContainsFunc(l.eaten, func(e eatenSeg) bool { return e.seg == i && t >= e.t })
}

// beside is the nearest segment before (step -1) or after (step 1) i that no listed step has used up.
func (l *chamferLoop) beside(i, step int) int {
	n := len(l.segs)
	for j := (i + step + n) % n; j != i; j = (j + step + n) % n {
		if !l.isEaten(j, math.Inf(1)) {
			return j
		}
	}
	return i
}

// eatenSection is sectionAt for a section that has used segments up. Each of them starts where the next remaining
// segment does, so it has no length and cutterRing repeats its point.
func (l *chamferLoop) eatenSection(t float64) (section, error) {
	n := len(l.segs)
	sec := section{points: make([]pt2, n), radii: make([]float64, n)}
	var live []int
	for i := range l.segs {
		if !l.isEaten(i, t) {
			live = append(live, i)
		}
	}
	for k, i := range live {
		prev, s := live[(k+len(live)-1)%len(live)], l.segs[i]
		var p pt2
		if (prev+1)%n == i {
			var err error
			if p, err = l.corner(l.segs[prev], s, t); err != nil {
				return section{}, err
			}
		} else {
			var ok bool
			if p, ok = l.lineCorner(l.segs[prev], s, t); !ok {
				return section{}, fmt.Errorf(`%w: a chamfer of %.6g mm leaves a loop corner with no mitre`,
					decaderr.ErrDegenerate, math.Abs(t))
			}
		}
		for j := (prev + 1) % n; j != i; j = (j + 1) % n {
			sec.points[j] = p
		}
		sec.points[i] = p
		sec.radii[i] = l.movedRadius(s, t)
	}
	for k, i := range live {
		s := l.segs[i]
		if s.arc {
			continue
		}
		b := sec.points[live[(k+1)%len(live)]]
		if b.sub(sec.points[i]).dot(s.p1.sub(s.p0)) <= 0 {
			return section{}, l.consumed(t)
		}
	}
	return sec, nil
}

// eatenHeights adds to the cutter's layer heights, from the top down, the height at which each used-up segment ends, so
// that its bevel closes in a point at a layer. A layer closer to one than heldFlat gives way to it.
func (l *chamferLoop) eatenHeights(heights []float64, d float64) []float64 {
	if len(l.eaten) == 0 {
		return heights
	}
	top, bottom := heights[0], heights[len(heights)-1]
	var out []float64
	for _, h := range heights {
		if h == top || h == bottom ||
			!slices.ContainsFunc(l.eaten, func(e eatenSeg) bool { return math.Abs(e.t-d-h) <= heldFlat }) {
			out = append(out, h)
		}
	}
	for _, e := range l.eaten {
		// The section reads d + h back, which must not fall below e.t.
		h := e.t - d
		for d+h < e.t {
			h = math.Nextafter(h, math.Inf(1))
		}
		if h < top && h > bottom && !slices.Contains(out, h) {
			out = append(out, h)
		}
	}
	slices.SortFunc(out, func(a, b float64) int {
		if a > b {
			return -1
		}
		return 1
	})
	return out
}

// remaining is ring without the points that used-up segments repeat.
func (l *chamferLoop) remaining(ring []pt2) []pt2 {
	if len(l.eaten) == 0 {
		return ring
	}
	return distinct(ring)
}

// distinct is the closed ring without the entries that repeat the one before them.
func distinct[T comparable](ring []T) []T {
	out := slices.Compact(slices.Clone(ring))
	for len(out) > 1 && out[len(out)-1] == out[0] {
		out = out[:len(out)-1]
	}
	return out
}
