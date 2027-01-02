package facetedrecord

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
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
	// settled is Payload.RimsSettled, and unplaced is Payload.UnplacedVertices.
	settled  bool
	unplaced []bool
}

// coarseArea is the area, in square millimetres, above which a face read by its surface is read by its corners too.
const coarseArea = 1e-3

// fineBound is the vertex bound, in millimetres, at and below which no face is read: its bounds are tight already.
const fineBound = 0x1p-30

// borderAreaTerms bounds, for each face, how far its held area lies from that of its true patch, the chord deficit of a
// curved face aside, or is +Inf where every bound of the face is tight already. Where the true surface is known, a cylinder
// wall is read by the projection onto its cylinder (wallTerms), and a flat face by the edges it shares with other faces and
// the distance of its facets from its plane (planeTerms). Any other face, and one those leave a coarse term, is read by
// how its area changes as each corner moves (cornerTerms). The smallest counts. agent-docs/faceted-vertex-bounds-design.md §4.2 proves them: "By its wall", "By its border", "By its
// corners".
func borderAreaTerms(budget *proofbound.WorkBudget, m borderMesh) ([]float64, error) {
	n := len(m.groups)
	terms, loose := make([]float64, n), make([]bool, n)
	for t, tri := range m.tris {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if f := m.faceOf[t]; !loose[f] {
			loose[f] = max(m.beta[tri[0]], m.beta[tri[1]], m.beta[tri[2]]) > fineBound
		}
	}
	for f := range terms {
		terms[f] = math.Inf(1)
	}
	if !slices.Contains(loose, true) {
		return terms, nil
	}
	if err := m.wallTerms(budget, loose, terms); err != nil {
		return nil, err
	}
	if err := m.planeTerms(budget, loose, terms); err != nil {
		return nil, err
	}
	// The corners are read last, and only where the others leave a coarse term or none: it is the slowest of the three.
	rest, corners := make([]bool, n), make([]float64, n)
	for f, term := range terms {
		rest[f], corners[f] = loose[f] && term > coarseArea, math.Inf(1)
	}
	if err := m.cornerTerms(budget, rest, corners); err != nil {
		return nil, err
	}
	for f, term := range corners {
		terms[f] = min(terms[f], term)
	}
	return terms, nil
}

// planeTerms sets terms[f] for each loose flat face whose true plane is known, by the edges it shares with other faces and
// the distance of its facets from that plane.
func (m borderMesh) planeTerms(budget *proofbound.WorkBudget, loose []bool, terms []float64) error {
	wanted, read := make([]bool, len(terms)), make([]bool, len(terms))
	some := false
	for f := range terms {
		wanted[f] = loose[f] && m.groups[f].onOnePlane()
		read[f], some = wanted[f], some || wanted[f]
	}
	if !some {
		return nil
	}
	// The plane across an edge of such a face counts too.
	if err := m.looseEdges(budget, func(f, g, _, _ int) { read[g] = read[g] || wanted[f] }); err != nil {
		return err
	}
	planes, err := m.truePlanes(budget, read)
	if err != nil {
		return err
	}
	flat := make([]float64, len(terms))
	for t, tri := range m.tris {
		if err := budget.Step(); err != nil {
			return err
		}
		if f := m.faceOf[t]; wanted[f] && planes[f].known {
			flat[f] = proofbound.AbsSumUpper(flat[f], m.offPlane(tri, planes[f]))
		}
	}
	sines := map[[2]int]float64{}
	err = m.looseEdges(budget, func(f, g, p, q int) {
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
		long := distanceUpper(m.verts[p], m.verts[q])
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
		return err
	}
	for f := range terms {
		if wanted[f] && planes[f].known {
			terms[f] = flat[f]
		}
	}
	return nil
}

// cornerTerms sets terms[f] for each wanted face to a bound on how far its held area lies from the area of the same facets on the true corners.
//
// Corner v moves by a_v, no longer than beta[v]. With n the unit normal of a held facet of area A and e the edge across from
// its corner v, the facet's vector area changes by the sum D of e x a_v / 2 over its corners and of a_p x a_q / 2 over its
// edges. Its area changes by n·D and by no more than |D|²/(2A) on top of that, or 2(|D|-A) where |D| > 2A. Summed over the
// facets of the face around v, the first part of n·D is a_v·G with G the sum of n x e / 2, which is zero inside a flat
// face. The second part is a_p x a_q / 2 times n, or times the difference of the two normals at an edge inside the face.
func (m borderMesh) cornerTerms(budget *proofbound.WorkBudget, wanted []bool, terms []float64) error {
	if !slices.Contains(wanted, true) {
		return nil
	}
	for f, want := range wanted {
		if want {
			terms[f] = 0
		}
	}
	// pulls holds one entry for each corner of a face. first[v] is one more than the last entry at v, and next one more than
	// the entry of another face there, or 0.
	type pull struct {
		face, vertex, next int
		sum                r3.Vec
		size               float64
	}
	// A vertex of a curved shell lies in one face or few, so one entry per vertex avoids most of the regrowth.
	pulls := make([]pull, 0, len(m.verts))
	first := make([]int, len(m.verts))
	units := make([]r3.Vec, len(m.tris))
	known := make([]bool, len(m.tris))
	// longs holds the length of each normal that unit gave, which the area of that facet is read from.
	longs := make([]float64, len(m.tris))
	unit := func(t int) (r3.Vec, bool) {
		if !known[t] {
			known[t] = true
			a, b, c := m.verts[m.tris[t][0]], m.verts[m.tris[t][1]], m.verts[m.tris[t][2]]
			n := m.normal(m.tris[t])
			// Half of n is off by less than the slop, so its direction is off by less than normalSlop.
			if long := n.Len(); proofbound.FacetAreaTermSlop(a, b, c) < normalSlop/8*long {
				units[t], longs[t] = n.Scale(1/long), long
			}
		}
		return units[t], units[t] != r3.Vec{}
	}
	for t, tri := range m.tris {
		if err := budget.Step(); err != nil {
			return err
		}
		f := m.faceOf[t]
		if !wanted[f] || m.exact(tri) {
			continue
		}
		n, sure := unit(t)
		moves, pairs := 0.0, 0.0
		for k, v := range tri {
			q, w := tri[(k+1)%3], tri[(k+2)%3]
			across := distanceUpper(m.verts[q], m.verts[w])
			moves = absSum2(moves, proofbound.ProductUpper(m.beta[v], across)/2)
			pair := proofbound.ProductUpper(m.beta[v], m.beta[q]) / 2
			pairs = absSum2(pairs, pair)
			if !sure {
				continue
			}
			if m.beta[v] > 0 {
				i := first[v] - 1
				for i >= 0 && pulls[i].face != f {
					i = pulls[i].next - 1
				}
				if i < 0 {
					i = len(pulls)
					pulls = append(pulls, pull{face: f, vertex: v, next: first[v]})
					first[v] = i + 1
				}
				pulls[i].sum = pulls[i].sum.Add(n.Cross(m.verts[w].Sub(m.verts[q])))
				pulls[i].size = absSum2(pulls[i].size, across)
			}
			if pair > 0 {
				// The edge from v to q. Each of its two facets counts its own half where they are of one face.
				turn := 1.0
				if other := m.adj[t][k]; m.faceOf[other] == f {
					if o, also := unit(other); also {
						turn = min(1, absSum2(n.Sub(o).Len()*(1+0x1p-40), 2*normalSlop)/2)
					}
				}
				terms[f] = absSum2(terms[f], proofbound.ProductUpper(pair, turn))
			}
		}
		change := absSum2(moves, pairs)
		if !sure {
			terms[f] = absSum2(terms[f], change)
			continue
		}
		// Half the normal's length is the area, off by less than a thousandth here. A smaller area only raises the charge.
		area := longs[t] / 2 * (1 - 0x1p-10)
		rest := proofbound.DivUpper(proofbound.ProductUpper(change, change), 2*area)
		if change > 2*area {
			rest = proofbound.UpRound(2 * proofbound.UpRound(change-area))
		}
		terms[f] = absSum2(terms[f], rest)
	}
	for _, p := range pulls {
		// Each n is off by normalSlop, and the float sum of the products by far less.
		g := absSum2(p.sum.Len()*(1+0x1p-40), proofbound.ProductUpper(p.size, 2*normalSlop))
		terms[p.face] = absSum2(terms[p.face], proofbound.ProductUpper(m.beta[p.vertex], g)/2)
	}
	return nil
}

// absSum2 is proofbound.AbsSumUpper of two values, bit for bit, without the slice and the loop, which the corner
// read spends much of its time in.
func absSum2(a, b float64) float64 {
	return proofbound.UpRound(proofbound.UpRound(proofarith.Abs(a)) + proofarith.Abs(b))
}

// looseEdges calls visit for each edge, from vertex p to q as face f winds it, that f shares with another face g and that
// has an end that is not exact. Each face of an edge gets its own call.
func (m borderMesh) looseEdges(budget *proofbound.WorkBudget, visit func(f, g, p, q int)) error {
	for t, tri := range m.tris {
		if err := budget.Step(); err != nil {
			return err
		}
		f := m.faceOf[t]
		for k, other := range m.adj[t] {
			g := m.faceOf[other]
			p, q := tri[k], tri[(k+1)%3]
			if g != f && (m.beta[p] != 0 || m.beta[q] != 0) {
				visit(f, g, p, q)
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
// AssembleBody charged face i of a body with the payload fp is the smaller of FaceAreaGeom and entry i where
// fp.AreaByBorder is set, and FaceAreaGeom where it is not.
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
		faceOf: fp.FaceOf, groups: groups, settled: fp.RimsSettled(), unplaced: fp.UnplacedVertices()})
}

// normalSlop is how far the unit normal of a facet may be off for cornerTerms to use it.
const normalSlop = 0x1p-30

// borderPlane is the true plane of a face, where one is known, and its reading in floats. up is its unit normal, turned to
// the side the facets of the face wind around.
type borderPlane struct {
	at    meshbool.SourcePlane
	read  meshbool.PlaneReading
	up    r3.Vec
	known bool
}

// truePlanes reads the true plane of every face of read that has one: the plane its group states, or the closest one through
// three corners the group states or three of the face's own, each within its vertex bound of a point of the true face.
func (m borderMesh) truePlanes(budget *proofbound.WorkBudget, read []bool) ([]borderPlane, error) {
	planes := make([]borderPlane, len(m.groups))
	corners, reach := make([][]topo.TrueCorner, len(m.groups)), make([]float64, len(m.groups))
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
	// No vertex of a face, held or true, and none inside it either, lies farther than reach from the first of its corners.
	last := make([]int, len(m.verts)) // one more than the last face read at each vertex
	for t, tri := range m.tris {
		if f := m.faceOf[t]; len(corners[f]) > 0 {
			for _, v := range tri {
				if last[v] == f+1 {
					continue
				}
				last[v] = f + 1
				reach[f] = max(reach[f], proofbound.AbsSumUpper(m.beta[v], distanceUpper(corners[f][0].At, m.verts[v])))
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
			// far reaches from the first corner to every corner the plane may go through.
			far := reach[f]
			if stated, ok := truth.Corners(); ok {
				for _, c := range stated {
					far = max(far, distanceUpper(corners[f][0].At, c.At))
				}
			}
			planes[f].at, planes[f].known = closestPlane(proofbound.AbsSumUpper(reach[f], far), own, truth)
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
