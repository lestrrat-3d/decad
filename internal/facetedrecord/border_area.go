package facetedrecord

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// borderMesh is what borderAreaTerms reads: a closed held mesh with facet t on face faceOf[t], across whose edge k, from
// tris[t][k] on, lies facet adj[t][k]. groups holds the source group of each face.
type borderMesh struct {
	verts  []r3.Vec
	beta   []float64
	tris   [][3]int
	adj    [][]int
	faceOf []int
	groups []*Group
}

// fineBound is the vertex bound, in millimetres, below which no plane is read to better it.
const fineBound = 0x1p-30

// fineArea is the area, in square millimetres, below which no plane is read to better a face's term.
const fineArea = 1e-9

// borderAreaTerms bounds, for each face, how far its held area lies from its true one, by the edges it shares with other
// faces (agent-docs/faceted-vertex-bounds-design.md §4.2, "By its border"). Each edge counts with the bounds of its own two
// ends. The chord deficit of a curved face is no part of it, as it is none of facetproof.FacetedAreaGeom.
func borderAreaTerms(budget *proofbound.WorkBudget, m borderMesh) ([]float64, error) {
	swept := make([]float64, len(m.groups))
	err := m.looseEdges(budget, func(f, _, p, q int, long float64) {
		most := max(m.beta[p], m.beta[q])
		swept[f] = proofbound.AbsSumUpper(swept[f],
			proofbound.ProductUpper(most, proofbound.AbsSumUpper(long, proofbound.ChainLengthBound(1, most, long))))
	})
	if err != nil {
		return nil, err
	}
	// A face whose term is small already needs no plane, but a neighbour of one that does may.
	wanted, read := make([]bool, len(swept)), make([]bool, len(swept))
	some := false
	for f, area := range swept {
		wanted[f] = area > fineArea && m.groups[f].onOnePlane()
		read[f], some = wanted[f], some || wanted[f]
	}
	if !some {
		return swept, nil
	}
	if err := m.looseEdges(budget, func(f, g, _, _ int, _ float64) { read[g] = read[g] || wanted[f] }); err != nil {
		return nil, err
	}
	planes, err := m.truePlanes(budget, read)
	if err != nil {
		return nil, err
	}
	flat := make([]float64, len(swept))
	for t, tri := range m.tris {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if f := m.faceOf[t]; wanted[f] && planes[f].known {
			flat[f] = proofbound.AbsSumUpper(flat[f], m.offPlane(tri, planes[f]))
		}
	}
	sines := map[[2]int]float64{}
	err = m.looseEdges(budget, func(f, g, p, q int, long float64) {
		if !wanted[f] || !planes[f].known {
			return
		}
		sine := 0.0
		if planes[g].known {
			key := [2]int{min(f, g), max(f, g)}
			s, seen := sines[key]
			if !seen {
				s = planes[f].at.SineLower(planes[g].at)
				sines[key] = s
			}
			sine = s
		}
		for _, v := range [2]int{p, q} {
			moves := m.beta[v]
			if sine > 0 && moves > fineBound {
				off := proofbound.AbsSumUpper(planes[f].read.OffUpper(m.verts[v]), planes[g].read.OffUpper(m.verts[v]))
				moves = min(moves, proofbound.DivUpper(off, sine))
			}
			flat[f] = proofbound.AbsSumUpper(flat[f],
				proofbound.ProductUpper(moves, proofbound.AbsSumUpper(long, m.beta[v]))/2, math.SmallestNonzeroFloat64)
		}
	})
	if err != nil {
		return nil, err
	}
	for f := range swept {
		if wanted[f] && planes[f].known {
			swept[f] = min(swept[f], flat[f])
		}
	}
	return swept, nil
}

// looseEdges calls visit for each edge, from vertex p to q as face f winds it, that f shares with another face g and that
// has an end that is not exact. long is at least its length. Each face of an edge gets its own call.
func (m borderMesh) looseEdges(budget *proofbound.WorkBudget, visit func(f, g, p, q int, long float64)) error {
	for t, tri := range m.tris {
		if err := budget.Step(); err != nil {
			return err
		}
		f := m.faceOf[t]
		for k, other := range m.adj[t] {
			g := m.faceOf[other]
			p, q := tri[k], tri[(k+1)%3]
			if g != f && (m.beta[p] != 0 || m.beta[q] != 0) {
				visit(f, g, p, q, distanceUpper(m.verts[p], m.verts[q]))
			}
		}
	}
	return nil
}

// distanceUpper is at least the distance of a and b. Len is off by a few units of rounding, except where a square leaves
// the range of a float: the added term covers squares too small, and one too large gives +Inf.
func distanceUpper(a, b r3.Vec) float64 {
	return proofbound.AbsSumUpper(proofbound.ProductUpper(b.Sub(a).Len(), 1+0x1p-48), 0x1p-500)
}

// BorderAreaTerms is borderAreaTerms for the held mesh of fp, by the face numbers of fp.FaceOf. The geometric term
// AssembleBody charged face i of a body Build assembled from fp is the smaller of FaceAreaGeom and entry i.
func BorderAreaTerms(ctx context.Context, budget *proofbound.WorkBudget, fp Payload) ([]float64, error) {
	adj, err := facetproof.FacetNeighbors(ctx, fp.Tris)
	if err != nil {
		return nil, err
	}
	n := 0
	for _, f := range fp.FaceOf {
		n = max(n, f+1)
	}
	groups := make([]*Group, n)
	for t, f := range fp.FaceOf {
		groups[f] = &fp.Groups[fp.Src[t]]
	}
	return borderAreaTerms(budget, borderMesh{verts: fp.Verts, beta: fp.VertexBound, tris: fp.Tris, adj: adj,
		faceOf: fp.FaceOf, groups: groups})
}

// borderPlane is the true plane of a face, where one is known, and its reading in floats. up is its unit normal, turned to
// the side the facets of the face wind around.
type borderPlane struct {
	at    meshbool.SourcePlane
	read  meshbool.PlaneReading
	up    r3.Vec
	known bool
}

// truePlanes reads the true plane of every face of read that has one: the plane its group states, or the closest one through three
// corners the group states or three of the face's own, each within its vertex bound of a point of the true face.
func (m borderMesh) truePlanes(budget *proofbound.WorkBudget, read []bool) ([]borderPlane, error) {
	planes := make([]borderPlane, len(m.groups))
	corners := make([][]topo.TrueCorner, len(m.groups))
	for t, tri := range m.tris {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		f := m.faceOf[t]
		if !read[f] || !m.groups[f].onOnePlane() {
			continue
		}
		for k, v := range tri {
			if k < len(m.adj[t]) && m.faceOf[m.adj[t][k]] != f {
				corners[f] = append(corners[f], topo.TrueCorner{At: m.verts[v], Bound: m.beta[v]})
			}
		}
	}
	for f, g := range m.groups {
		if !read[f] || !g.onOnePlane() {
			continue
		}
		truth := g.TruePlane
		if truth == nil {
			truth = g.AreaPlane
		}
		if !truth.Names(g.Surface) {
			truth = nil
		}
		if truth.Exact() {
			planes[f].at, planes[f].known = meshbool.SourcePlaneOfFrame(g.Surface.(surfacegeom.Plane).Frame, 0) //nolint:forcetypeassert // Names answers for a Plane only
		} else if len(corners[f]) > 0 {
			own, _ := TightCorners(corners[f])
			// No vertex of the face, held or true, lies farther from any of these corners than reach.
			from, reach := corners[f][0].At, 0.0
			for _, c := range corners[f] {
				reach = max(reach, proofbound.AbsSumUpper(c.Bound, distanceUpper(from, c.At)))
			}
			far := reach
			if stated, ok := truth.Corners(); ok {
				far = max(far, distanceUpper(from, stated[0].At))
			}
			planes[f].at, planes[f].known = closestPlane(proofbound.AbsSumUpper(reach, far), own, truth)
		}
		if planes[f].known {
			planes[f].read = planes[f].at.Reading()
			planes[f].up = planes[f].read.Normal
		}
	}
	// An exact facet winds as the true face does. Without one the largest decides, and a wrong choice only charges more.
	widest := make([]float64, len(m.groups))
	for t, tri := range m.tris {
		f := m.faceOf[t]
		if !planes[f].known {
			continue
		}
		n := m.normal(tri)
		size := n.Len()
		if m.exact(tri) {
			size = math.Inf(1)
		}
		if size > widest[f] {
			widest[f] = size
			if n.Dot(planes[f].up) < 0 {
				planes[f].up = planes[f].up.Scale(-1)
			}
		}
	}
	return planes, nil
}

func (m borderMesh) normal(tri [3]int) r3.Vec {
	a := m.verts[tri[0]]
	return m.verts[tri[1]].Sub(a).Cross(m.verts[tri[2]].Sub(a))
}

func (m borderMesh) exact(tri [3]int) bool {
	return m.beta[tri[0]] == 0 && m.beta[tri[1]] == 0 && m.beta[tri[2]] == 0
}

// offPlane bounds how far the area of the facet tri lies from the signed area of its foot on the true plane p: the corners
// move by no more than they lie off p, and a facet not proven to face along p.up counts twice its own area as well.
func (m borderMesh) offPlane(tri [3]int, p borderPlane) float64 {
	if m.exact(tri) {
		return 0
	}
	off := 0.0
	for _, v := range tri {
		if m.beta[v] > fineBound {
			off = max(off, min(m.beta[v], p.read.OffUpper(m.verts[v])))
		} else {
			off = max(off, m.beta[v])
		}
	}
	a, b, c := m.verts[tri[0]], m.verts[tri[1]], m.verts[tri[2]]
	charge := proofbound.PerturbedTriangleAreaAllow(a, b, c, off)
	n := m.normal(tri)
	// slop bounds the rounding of half of n, and p.up is off by less than 2^-40.
	slop, long := proofbound.FacetAreaTermSlop(a, b, c), n.Len()
	if n.Dot(p.up) > proofbound.AbsSumUpper(proofbound.ProductUpper(long, proofbound.AbsSumUpper(2*p.at.Tilt(), 0x1p-40)), 4*slop) {
		return charge
	}
	return proofbound.AbsSumUpper(charge, proofbound.ProductUpper(long, 1+0x1p-40), 4*slop)
}

// onOnePlane reports whether the true piece of every face of g lies in one plane, whether or not g states which: a retained
// Plane whose only departure is the rounding of its placed frame (agent-docs/faceted-source-retention-design.md §3.7).
func (g *Group) onOnePlane() bool {
	_, flat := g.Surface.(surfacegeom.Plane)
	return flat && g.Retained && g.Denoted == nil && g.AxialDelta == 0 && g.ExtentDelta == 0 && !g.TruePlane.Unproven()
}

// TightCorners picks three corners that fix a plane closely: the one with the least bound, the one farthest from it for
// the bounds of both, and the one farthest from the line through those two for its own. The earlier one of equals counts.
// It is false when all corners lie on one line. The choice only says how closely the plane is known, so plain floats make
// it.
func TightCorners(corners []topo.TrueCorner) ([3]topo.TrueCorner, bool) {
	if len(corners) < 3 {
		return [3]topo.TrueCorner{}, false
	}
	first := corners[0]
	for _, c := range corners {
		if c.Bound < first.Bound {
			first = c
		}
	}
	span := 0.0
	for _, c := range corners {
		span = max(span, c.At.Sub(first.At).Len())
	}
	// Bounds below the rounding of the coordinates tell no corner from another.
	least := first.Bound + span*0x1p-50
	out := [3]topo.TrueCorner{first, first, first}
	best := 0.0
	for _, c := range corners {
		if r := c.At.Sub(first.At).Len() / (c.Bound + least); r > best {
			best, out[1] = r, c
		}
	}
	along := out[1].At.Sub(first.At)
	best = 0
	for _, c := range corners {
		if r := along.Cross(c.At.Sub(first.At)).Len() / (c.Bound + least); r > best {
			best, out[2] = r, c
		}
	}
	return out, best > 0
}
