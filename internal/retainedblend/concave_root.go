package retainedblend

import (
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

const (
	rootBase = 3
	rootCap  = 4
)

type openRoot struct {
	ids    [4]int
	faces  [5]int // three walls in path order, the carrier, then the flush end
	planes [5]plane
	ords   [3]int
}

// rootAxis returns the signed coordinate unit vector of a nonzero vector on
// a coordinate axis. Normalization must not turn a nearly axial vector into an axis.
func rootAxis(v r3.Vec) r3.Vec {
	switch {
	case v.X != 0 && v.Y == 0 && v.Z == 0:
		return r3.NewVec(math.Copysign(1, v.X), 0, 0)
	case v.Y != 0 && v.X == 0 && v.Z == 0:
		return r3.NewVec(0, math.Copysign(1, v.Y), 0)
	case v.Z != 0 && v.X == 0 && v.Y == 0:
		return r3.NewVec(0, 0, math.Copysign(1, v.Z))
	default:
		return r3.Vec{}
	}
}

func openRootPlane(face *topo.Face) (plane, bool) {
	p, ok := retainedPlane(face)
	if !ok || p.delta != 0 || p.n != rootAxis(p.n) {
		return plane{}, false
	}
	// The original frame normal must already be the unit axis.
	carrier, ok := face.Surface.(surfacegeom.Plane)
	if !ok {
		return plane{}, false
	}
	if n := carrier.Frame.N(); n != p.n && n != p.n.Scale(-1) {
		return plane{}, false
	}
	return p, true
}

type rootEdge struct {
	ends [2]lineEnd
	wall *topo.Face
}

// planOpenRoot recognizes the U from shared mesh vertices and source planes.
// A selection outside this geometry leaves the prior retained routes in charge.
func planOpenRoot(fp facetedrecord.Payload, edges []*topo.Edge, faceIndex map[*topo.Face]int) (openRoot, bool) {
	var plan openRoot
	for _, edge := range edges {
		if edge.Convex || !looksLikeLine(edge) {
			return plan, false
		}
	}
	var base *topo.Face
	for _, f := range edges[0].Faces {
		if slices.Contains(edges[1].Faces, f) && slices.Contains(edges[2].Faces, f) {
			if base != nil {
				return plan, false
			}
			base = f
		}
	}
	bp, ok := openRootPlane(base)
	if !ok {
		return plan, false
	}
	plan.planes[rootBase], plan.faces[rootBase] = bp, faceIndex[base]
	var run [3]rootEdge
	degrees := make(map[int]int, 4)
	for i, edge := range edges {
		wall := edge.Faces[0]
		if wall == base {
			wall = edge.Faces[1]
		}
		run[i].wall = wall
		for j, v := range []*topo.Vertex{edge.Start, edge.End} {
			id, side, err := cornerOf(v, fp, faceIndex, faceIndex[base], faceIndex[wall])
			if err != nil || fp.VertexBound[id] != 0 {
				return plan, false
			}
			run[i].ends[j] = lineEnd{v: id, face: side}
			degrees[id]++
		}
	}
	if len(degrees) != 4 {
		return plan, false
	}
	start := -1
	for _, edge := range run {
		for _, end := range edge.ends {
			if degrees[end.v] == 1 && (start < 0 || end.v < start) {
				start = end.v
			}
		}
	}
	if start < 0 {
		return plan, false
	}
	plan.ids[0] = start
	var capFace *topo.Face
	var previousWall *topo.Face
	var previousEnd *topo.Face
	var used [3]bool
	for i := range plan.ords {
		ord := -1
		var near, far lineEnd
		for j, edge := range run {
			if used[j] {
				continue
			}
			if edge.ends[0].v == plan.ids[i] {
				ord, near, far = j, edge.ends[0], edge.ends[1]
				break
			}
			if edge.ends[1].v == plan.ids[i] {
				ord, near, far = j, edge.ends[1], edge.ends[0]
				break
			}
		}
		if ord < 0 {
			return plan, false
		}
		used[ord] = true
		wall := run[ord].wall
		wp, ok := openRootPlane(wall)
		if !ok || wp.n.Dot(bp.n) != 0 {
			return plan, false
		}
		if i == 0 {
			capFace = near.face
		} else if near.face != previousWall || previousEnd != wall {
			return plan, false
		}
		if i == 2 && far.face != capFace {
			return plan, false
		}
		previousWall, previousEnd = wall, far.face
		plan.planes[i], plan.faces[i], plan.ords[i] = wp, faceIndex[wall], ord
		plan.ids[i+1] = far.v
	}
	cp, ok := openRootPlane(capFace)
	if !ok {
		return plan, false
	}
	plan.planes[rootCap], plan.faces[rootCap] = cp, faceIndex[capFace]
	p := fp.Verts
	v := plan.ids
	first := rootAxis(p[v[1]].Sub(p[v[0]]))
	middle := rootAxis(p[v[2]].Sub(p[v[1]]))
	last := rootAxis(p[v[3]].Sub(p[v[2]]))
	if first.Dot(middle) != 0 || first != cp.n.Scale(-1) || middle != plan.planes[2].n || last != cp.n ||
		first != plan.planes[1].n || middle.Scale(-1) != plan.planes[0].n {
		return plan, false
	}
	return plan, true
}

func rootRefusal(reason string) error {
	return fmt.Errorf("%w: open concave root %s", decaderr.ErrUnsupported, reason)
}

type rootTrim struct {
	faceLoops
	replace [2]int // start and count of the replaced carrier run
}

func (p openRoot) trims(w *work, margin float64) ([5]rootTrim, error) {
	var trims [5]rootTrim
	for i, fi := range p.faces {
		if slices.Contains(p.faces[:i], fi) {
			return trims, rootRefusal("needs five distinct incident faces")
		}
		f, err := w.faceLoops(fi, &p.planes[i])
		if err != nil {
			return trims, err
		}
		if len(f.loops) != 1 {
			return trims, rootRefusal("needs unperforated carrier, walls and end face")
		}
		for _, j := range f.facets {
			for _, v := range w.fp.Tris[j] {
				if w.beta[v] != 0 || p.planes[i].n.Dot(w.verts[v]) != p.planes[i].n.Dot(p.planes[i].o) {
					return trims, rootRefusal("needs an exact held plane")
				}
			}
		}
		trims[i].faceLoops = f
	}
	if err := p.checkWallTrims(w, trims, margin); err != nil {
		return trims, err
	}
	base := trims[rootBase].loops[0]
	forward := p.planes[rootBase].n.Dot(p.planes[1].n.Cross(p.planes[2].n)) < 0
	baseRun := p.ids
	if !forward {
		slices.Reverse(baseRun[:])
	}
	at := rootRun(base, baseRun[:])
	if at < 0 {
		return trims, rootRefusal("is not one complete ordered run on the carrier")
	}
	trims[rootBase].replace = [2]int{at, len(baseRun)}
	baseBefore := base[(at+len(base)-1)%len(base)]
	baseAfter := base[(at+len(baseRun))%len(base)]
	baseEnds := [2]int{baseBefore, baseAfter}
	if !forward {
		baseEnds = [2]int{baseAfter, baseBefore}
	}
	if err := p.checkOpenTrims(w, trims, baseEnds, margin); err != nil {
		return trims, err
	}
	return trims, p.checkRootReach(w, trims, margin)
}

func rootRun(loop, run []int) int {
	if len(loop) <= len(run) {
		return -1
	}
	at := indexIn(loop, run[0])
	if at < 0 {
		return -1
	}
	for i, v := range run {
		if loop[(at+i)%len(loop)] != v {
			return -1
		}
	}
	return at
}

// Strict separation in a signed axial direction, rounded toward rejection.
func rootPast(start, end, dir r3.Vec, margin float64) bool {
	return rootAxis(end.Sub(start)) == dir &&
		proof.NextDown(dir.Dot(end)-dir.Dot(start)) > margin
}

func (p openRoot) checkWallTrims(w *work, trims [5]rootTrim, margin float64) error {
	for i := range 3 {
		loop := trims[i].loops[0]
		if len(loop) != 4 {
			return rootRefusal("needs a rectangular wall for every selected edge")
		}
		a, b := p.ids[i], p.ids[i+1]
		at := rootRun(loop, []int{a, b})
		if at < 0 {
			a, b = b, a
			at = rootRun(loop, []int{a, b})
		}
		if at < 0 {
			return rootRefusal("is missing a wall coedge")
		}
		c, d := w.verts[loop[(at+3)%4]], w.verts[loop[(at+2)%4]]
		n := p.planes[rootBase].n
		if !rootPast(w.verts[a], c, n, margin) || !rootPast(w.verts[b], d, n, margin) || c.Dot(n) != d.Dot(n) {
			return rootRefusal("reaches the far side of a wall")
		}
	}
	return nil
}

func (p openRoot) checkOpenTrims(w *work, trims [5]rootTrim, baseEnds [2]int, margin float64) error {
	capLoop := trims[rootCap].loops[0]
	for k, i := range [2]int{0, 3} {
		v := p.ids[i]
		a := w.verts[v]
		n := p.planes[2*k].n
		if !rootPast(a, w.verts[baseEnds[k]], n, margin) {
			return rootRefusal("reaches the carrier boundary beside an open end")
		}
		j := indexIn(capLoop, v)
		if j < 0 {
			return rootRefusal("is missing an end-face coedge")
		}
		prev, next := capLoop[(j+len(capLoop)-1)%len(capLoop)], capLoop[(j+1)%len(capLoop)]
		b, c := w.verts[prev], w.verts[next]
		if prev != baseEnds[k] && next != baseEnds[k] {
			return rootRefusal("does not share the carrier boundary at an open end")
		}
		if b.Sub(a).Cross(c.Sub(a)).Dot(p.planes[rootCap].n) <= 0 {
			return rootRefusal("needs a reflex corner in the end plane")
		}
		other := prev
		if other == baseEnds[k] {
			other = next
		}
		if !rootPast(a, w.verts[other], p.planes[rootBase].n, margin) {
			return rootRefusal("reaches the end plane boundary beside a wall")
		}
	}
	return nil
}

func rootBox(a, b r3.Vec) facetBox {
	return facetBox{
		lo: r3.NewVec(min(a.X, b.X), min(a.Y, b.Y), min(a.Z, b.Z)),
		hi: r3.NewVec(max(a.X, b.X), max(a.Y, b.Y), max(a.Z, b.Z)),
	}
}

func rootOffset(v r3.Vec, amount float64) r3.Vec {
	if amount >= 0 {
		return r3.NewVec(proof.NextUp(v.X+amount), proof.NextUp(v.Y+amount), proof.NextUp(v.Z+amount))
	}
	return r3.NewVec(proof.NextDown(v.X+amount), proof.NextDown(v.Y+amount), proof.NextDown(v.Z+amount))
}

func (p openRoot) checkRootReach(w *work, trims [5]rootTrim, margin float64) error {
	first, last := w.verts[p.ids[0]], w.verts[p.ids[3]]
	reach := rootBox(first, last)
	for _, v := range p.ids[1:3] {
		reach = reach.join(rootBox(w.verts[v], w.verts[v]))
	}
	reach = facetBox{lo: rootOffset(reach.lo, -margin), hi: rootOffset(reach.hi, margin)}
	for j, triangle := range w.fp.Tris {
		if slices.Contains(p.faces[:], w.fp.FaceOf[j]) {
			continue
		}
		beta := max(w.beta[triangle[0]], w.beta[triangle[1]], w.beta[triangle[2]])
		b := boxOf(w.verts, triangle)
		b = facetBox{lo: rootOffset(b.lo, -beta), hi: rootOffset(b.hi, beta)}
		if reach.meets(b) {
			return rootRefusal("reaches an unrelated facet")
		}
	}
	base := trims[rootBase].loops[0]
	start, count := trims[rootBase].replace[0], trims[rootBase].replace[1]
	for j := count; j < len(base)-1; j++ {
		a, b := base[(start+j)%len(base)], base[(start+j+1)%len(base)]
		if reach.meets(rootBox(w.verts[a], w.verts[b])) {
			return rootRefusal("reaches another carrier boundary")
		}
	}
	capLoop := trims[rootCap].loops[0]
	for _, id := range [2]int{p.ids[0], p.ids[3]} {
		v := w.verts[id]
		window := facetBox{lo: rootOffset(v, -margin), hi: rootOffset(v, margin)}
		for j, a := range capLoop {
			b := capLoop[(j+1)%len(capLoop)]
			if a != id && b != id && window.meets(rootBox(w.verts[a], w.verts[b])) {
				return rootRefusal("reaches another end-face boundary")
			}
		}
	}
	return nil
}
