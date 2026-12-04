package retainedblend

import (
	"fmt"
	"math"
	"math/big"
	"slices"

	clr "github.com/lestrrat-3d/decad/internal/clearance"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/selectorquery"
	"github.com/lestrrat-3d/decad/internal/spherepipe"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Route R8 (agent-docs/modify-design.md Part E §4.11): a concave fillet chain whose members all share one retained
// sphere, the base, and meet at tangent junctions of their other faces, the walls. This file reads and plans the
// chains from the tags and the held mesh (steps 1-8 of §4.11's reading); sphere_chain_rewrite.go builds them.

// looksLikeSphereChainEdge reports whether e can be a sphere-chain member, from tags alone: Start and End
// non-nil and distinct (a closed edge is never a member), exactly two faces, both RetainedTag with
// TagDeparture 0, one a Sphere and the other a Plane, Sphere or Cylinder. It reads no mesh and refuses nothing.
func looksLikeSphereChainEdge(e *topo.Edge) bool {
	if e == nil || e.Start == nil || e.End == nil || e.Start == e.End || len(e.Faces) != 2 {
		return false
	}
	spheres, others := 0, 0
	for _, f := range e.Faces {
		if f == nil || !f.RetainedTag || f.TagDeparture != 0 {
			return false
		}
		switch f.Surface.(type) {
		case surfacegeom.Sphere:
			spheres++
		case surfacegeom.Plane, surfacegeom.Cylinder:
			others++
		default:
			return false
		}
	}
	return spheres == 2 || (spheres == 1 && others == 1)
}

// seamKind is a junction's seam: seamLine (plane and cylinder) or seamCircle (sphere and cylinder).
type seamKind int

const (
	seamNone seamKind = iota
	seamLine
	seamCircle
)

// seamState decides D1.4's identity for two wall faces at a shared base: the seam kind, the round-off gap of the
// distance identity, and yes, no or undecided (clr.DegState), from tags alone.
//
// A line seam joins a plane (n, o) and a cylinder (p_a, â, R_c): â·n = 0, exact or undecided as bandOf decides
// it, and (n·(p_a − o))² = R_c²·(n·n), exact or within tangentRoundoff ulps of scale (gapState). A circle seam
// joins a sphere (C2, R2) and a cylinder: (C2 − p_a) × â = 0 by bandOf and R2 = R_c by gapState. Both walls'
// outward normals at the seam must also agree (Part M §5.2 item 3): on a line seam by an exact positive dot
// product of the plane's normal and the cylinder's outward radial there, on a circle seam by equal Reversed
// flags, since both normals are radial in the seam plane. gap is the distance identity's round-off as a
// length, zero when it holds exactly. A face whose tag is not read as its exact surface, and two walls of any
// other pair of kinds, decide no junction.
func seamState(a, b *topo.Face, scale float64) (seamKind, float64, clr.DegState) {
	cylA, cylB := isCylinderFace(a), isCylinderFace(b)
	if cylA == cylB {
		return seamNone, 0, clr.DegNo
	}
	cyl, other := a, b
	if cylB {
		cyl, other = b, a
	}
	switch other.Surface.(type) {
	case surfacegeom.Plane:
		state, gap := lineSeam(other, cyl, scale)
		return seamLine, gap, state
	case surfacegeom.Sphere:
		state, gap := circleSeam(other, cyl, scale)
		return seamCircle, gap, state
	}
	return seamNone, 0, clr.DegNo
}

func isCylinderFace(f *topo.Face) bool {
	_, ok := f.Surface.(surfacegeom.Cylinder)
	return ok
}

// lineSeam is seamState for a plane wall pl and a cylinder wall cy.
func lineSeam(pl, cy *topo.Face, scale float64) (clr.DegState, float64) {
	p, okP := readChainTagMode(pl, false)
	c, okC := readChainTagMode(cy, false)
	if !okP || !okC {
		// A tag that is not its face's exact surface decides no junction, as Part M reads it.
		return clr.DegNo, 0
	}
	state, _ := bandOf(ratVec{c.a.dot(p.n), new(big.Rat), new(big.Rat)}, r3.Vec{X: c.fa.Dot(p.fn)}, c.fa, p.fn)
	if state != clr.DegYes {
		return state, 0
	}
	d := c.c.sub(p.o).dot(p.n)
	lhs := proofarith.MulRat(new(big.Rat), d, d)
	nn := p.n.dot(p.n)
	rhs := proofarith.MulRat(new(big.Rat), proofarith.MulRat(new(big.Rat), c.radius, c.radius), nn)
	gs, _ := gapState(lhs, rhs, scale)
	if gs != clr.DegYes {
		return gs, 0
	}
	// The plane's outward normal and the cylinder's outward radial at the seam point, the axis point's foot on
	// the plane, must agree.
	g := c.c.sub(p.n.scale(proofarith.QuoRat(new(big.Rat), d, nn)))
	n1, _ := chainNormal(p, g)
	n2, _ := chainNormal(c, g)
	if n1.dot(n2).Sign() <= 0 {
		return clr.DegNo, 0
	}
	nf, _ := nn.Float64()
	return clr.DegYes, seamGap(lhs, rhs, math.Sqrt(nf))
}

// circleSeam is seamState for a sphere wall sp and a cylinder wall cy.
func circleSeam(sp, cy *topo.Face, scale float64) (clr.DegState, float64) {
	c, okC := readChainTagMode(cy, false)
	s, okS := sp.Surface.(surfacegeom.Sphere)
	r2, err := s.Radius.In(units.Millimeter)
	if !okC || !okS || err != nil || !(r2 > 0) || math.IsInf(r2, 0) || !proofbound.FiniteVec(s.Center) ||
		sphereIsRecord(sp, s) != nil {
		return clr.DegNo, 0
	}
	rel := ratVecOf(s.Center).sub(c.c)
	state, _ := bandOf(rel.cross(c.a), s.Center.Sub(c.fc).Cross(c.fa), s.Center.Sub(c.fc), c.fa)
	if state != clr.DegYes {
		return state, 0
	}
	lhs := proofarith.MulRat(new(big.Rat), ratOf(r2), ratOf(r2))
	rhs := proofarith.MulRat(new(big.Rat), c.radius, c.radius)
	gs, _ := gapState(lhs, rhs, scale)
	if gs != clr.DegYes {
		return gs, 0
	}
	if sp.Reversed != cy.Reversed {
		return clr.DegNo, 0
	}
	return clr.DegYes, seamGap(lhs, rhs, 1)
}

// seamGap bounds |√lhs − √rhs|/unit, the length by which a distance identity of squared lengths misses, from
// above: |lhs − rhs|/(√lhs + √rhs), each float rounded outward. It is zero when lhs equals rhs.
func seamGap(lhs, rhs *big.Rat, unit float64) float64 {
	diff := proofarith.SubRat(new(big.Rat), lhs, rhs)
	if diff.Sign() == 0 {
		return 0
	}
	df, _ := diff.Float64()
	lf, _ := lhs.Float64()
	rf, _ := rhs.Float64()
	den := (math.Sqrt(math.Abs(lf)) + math.Sqrt(math.Abs(rf))) * unit * (1 - 0x1p-48)
	return proofbound.DivUpper(proofbound.UpRound(math.Abs(df)), den)
}

// sphereLink is one proven junction at an end vertex of a candidate edge.
type sphereLink struct {
	other *topo.Edge
	at    *topo.Vertex
	base  *topo.Face
	kind  seamKind
	gap   float64
}

// sphereJunctions is the tag-only result of D5 steps 1-2.
type sphereJunctions struct {
	edges []*topo.Edge // the selection, in order
	links map[*topo.Edge][]sphereLink
}

// otherFace is the face of e that is not f.
func otherFace(e *topo.Edge, f *topo.Face) *topo.Face {
	if e.Faces[0] == f {
		return e.Faces[1]
	}
	return e.Faces[0]
}

// sharedSphere is the one Sphere face e and c share, or nil when they share none or more than one face.
func sharedSphere(e, c *topo.Edge) *topo.Face {
	var base *topo.Face
	shared := 0
	for _, f := range e.Faces {
		if slices.Contains(c.Faces, f) {
			base = f
			shared++
		}
	}
	if shared != 1 {
		return nil
	}
	if _, ok := base.Surface.(surfacegeom.Sphere); !ok {
		return nil
	}
	return base
}

// junctionScale is the coordinate scale of a junction: the two walls' tag points and lengths, as Part M reads it.
func junctionScale(a, b *topo.Face) float64 {
	s := 1.0
	for _, f := range []*topo.Face{a, b} {
		var p r3.Vec
		length := 0.0
		switch t := f.Surface.(type) {
		case surfacegeom.Plane:
			p = t.Frame.Origin()
		case surfacegeom.Cylinder:
			p = t.Origin
			length, _ = t.Radius.In(units.Millimeter)
		case surfacegeom.Sphere:
			p = t.Center
			length, _ = t.Radius.In(units.Millimeter)
		}
		s = max(s, tagScale(p, p, math.Abs(length)))
	}
	return s
}

// findSphereChainJunctions runs D5 steps 1-2 from tags alone. ok is false when no selected edge is a
// sphere-chain candidate with a proven junction; the caller then keeps its routes and texts unchanged.
//
// At each end vertex of each candidate, every other edge there that is a candidate and shares a Sphere face
// with it is a possible neighbour; seamState decides its walls. Once one junction is proven, the selection
// belongs to R8 and refuses, in this order: a selected edge that is no candidate, a junction whose other edge
// is not selected, two junctions at one end of an edge, and an undecided pair.
func findSphereChainJunctions(b *topo.Body, edges []*topo.Edge) (sphereJunctions, bool, error) {
	var cands []*topo.Edge
	for _, e := range edges {
		if looksLikeSphereChainEdge(e) {
			cands = append(cands, e)
		}
	}
	if len(cands) == 0 {
		return sphereJunctions{}, false, nil
	}
	at := map[*topo.Vertex][]*topo.Edge{}
	for _, e := range topobuild.Edges(b) {
		if !looksLikeSphereChainEdge(e) {
			continue
		}
		at[e.Start] = append(at[e.Start], e)
		at[e.End] = append(at[e.End], e)
	}
	j := sphereJunctions{edges: edges, links: map[*topo.Edge][]sphereLink{}}
	var undecided []*topo.Vertex
	branch := map[*topo.Edge][]*topo.Vertex{}
	for _, e := range cands {
		for _, v := range []*topo.Vertex{e.Start, e.End} {
			found := 0
			for _, c := range at[v] {
				if c == e {
					continue
				}
				base := sharedSphere(e, c)
				if base == nil {
					continue
				}
				we, wc := otherFace(e, base), otherFace(c, base)
				if we == wc {
					continue
				}
				kind, gap, state := seamState(we, wc, junctionScale(we, wc))
				switch state {
				case clr.DegYes:
					j.links[e] = append(j.links[e], sphereLink{other: c, at: v, base: base, kind: kind, gap: gap})
					found++
				case clr.DegUnknown:
					undecided = append(undecided, v)
				}
			}
			if found > 1 {
				branch[e] = append(branch[e], v)
			}
		}
	}
	if len(j.links) == 0 {
		return sphereJunctions{}, false, nil
	}
	for _, e := range edges {
		if !looksLikeSphereChainEdge(e) {
			return sphereJunctions{}, true, fmt.Errorf("%w: a sphere chain is filleted only in a selection of "+
				"sphere-chain edges", decaderr.ErrUnsupported)
		}
	}
	for _, e := range cands {
		for _, l := range j.links[e] {
			if !slices.Contains(edges, l.other) {
				return sphereJunctions{}, true, fmt.Errorf("%w: a selected edge ends at a tangent junction on the "+
					"sphere at %s whose continuing edge is not selected", decaderr.ErrUnsupported,
					selectorquery.RenderVec(l.at.Position))
			}
		}
	}
	for _, e := range cands {
		if vs := branch[e]; len(vs) > 0 {
			return sphereJunctions{}, true, fmt.Errorf("%w: the tangent chain branches at %s", decaderr.ErrUnsupported,
				selectorquery.RenderVec(vs[0].Position))
		}
	}
	if len(undecided) > 0 {
		return sphereJunctions{}, true, fmt.Errorf("%w: the junction at %s is nearly tangent and the tags cannot "+
			"decide it", decaderr.ErrUnsupported, selectorquery.RenderVec(undecided[0].Position))
	}
	return j, true, nil
}

// sphereChain is one planned chain.
type sphereChain struct {
	base    *topo.Face
	members []chainMember         // in the base loop's order
	joins   []spherepipe.Junction // joins[k] between members[k] and members[k+1] (and last→first when closed)
	closed  bool
	ends    [2]*sphereChainEnd // the first member's start and the last member's end; nil for a closed chain
	keys    []lineKey          // the members' endpoint keys, for findSphereChain
	// seams[k] is the seam of joins[k]: its kind, the round-off gap of its identity and the seam point g0.
	seams []chainSeam
	// sphere is the base's tag, scale the held mesh's coordinate scale and slack its arithmetic allowance.
	sphere spherepipe.Base
	scale  float64
	slack  float64
}

// chainSeam is a planned junction's seam. A line seam (seamLine) runs through g0 along dir, the axis of its
// cylinder. A circle seam (seamCircle) is the circle of a sphere wall and a cylinder wall tangent along it: it lies
// in the plane through centre (C2, the sphere's centre) with unit normal axis (the cylinder's axis direction â_Y), at
// the radius R2 of both walls. A circle seam's g0 and dir stay zero, and every step of the rewrite that walks a seam
// reads centre, axis and radius instead (seamArcPos).
type chainSeam struct {
	kind    seamKind
	gap     float64
	g0, dir r3.Vec
	// centre, axis and radius are a circle seam's C2, â_Y and R2.
	centre, axis r3.Vec
	radius       float64
	// vertex is the held seam anchor, where the seam's replaced run starts: E_J, or a bridged corner's pole P.
	vertex int
	// bridge marks a junction at a bridged corner (sphere_chain_bridge.go). Only then are base, baseAt, baseWiden
	// and arc set; an E2 seam keeps the base anchor the seam gives (edgeParam).
	bridge bool
	// capAnchor marks a circle seam at a corner sphere member (a K member): vertex is then the held base anchor V
	// itself, which is also the seam's edge vertex E_J, and base, baseAt and baseWiden are set as for a bridged seam.
	capAnchor bool
	// base is the held base anchor V, where the cap's seam circle meets the base, baseAt the float image of the exact
	// V and baseWiden a bound of their distance (D1.4).
	base      int
	baseAt    r3.Vec
	baseWiden float64
	// arc is the held vertices of the seam arc from P to V on the cylinder's wall.
	arc []int
}

type chainMember struct {
	edge *topo.Edge
	wall *topo.Face
	pipe spherepipe.Member
	held []int // the edge's held vertex chain, Start to End
	ord  int   // the edge's index in the selection
	// forward is set when the chain runs along the edge from Start to End.
	forward bool
	// spec is the member's wall as spherepipe reads it.
	spec spherepipe.Wall
	// bridge is set for a bridged corner (D1.1): wall is then its flat and held its sphere-sphere edge's chain.
	bridge *bridgeCorner
	// cap is set for a corner sphere member, a K member (D1.1, K regime): wall is then the cap face, spec its
	// SphereWall and held its sphere-sphere edge's chain. bridge stays nil.
	cap *bridgeCorner
}

// inOrder is the member's held chain in chain order.
func (m chainMember) inOrder() []int {
	if m.forward {
		return m.held
	}
	out := slices.Clone(m.held)
	slices.Reverse(out)
	return out
}

// chainWallOf reads a member's wall face as spherepipe's Wall.
func chainWallOf(f *topo.Face) (spherepipe.Wall, bool) {
	switch s := f.Surface.(type) {
	case surfacegeom.Plane:
		return spherepipe.Wall{Kind: spherepipe.PlaneWall, Point: s.Frame.Origin(), Dir: s.Frame.N()}, true
	case surfacegeom.Cylinder:
		r, err := s.Radius.In(units.Millimeter)
		if err != nil {
			return spherepipe.Wall{}, false
		}
		return spherepipe.Wall{Kind: spherepipe.CylinderWall, Point: s.Origin, Dir: s.Axis, Radius: r}, true
	case surfacegeom.Sphere:
		r, err := s.Radius.In(units.Millimeter)
		if err != nil {
			return spherepipe.Wall{}, false
		}
		return spherepipe.Wall{Kind: spherepipe.SphereWall, Point: s.Center, Radius: r}, true
	}
	return spherepipe.Wall{}, false
}

// wallDistance is the signed distance of p from the wall's surface, outward positive; ok is false for a wall
// with no unit direction.
func wallDistance(w spherepipe.Wall, p r3.Vec) float64 {
	switch w.Kind {
	case spherepipe.PlaneWall:
		n, _ := w.Dir.Normalize()
		return n.Dot(p.Sub(w.Point))
	case spherepipe.CylinderWall:
		a, _ := w.Dir.Normalize()
		return distToLine(p, w.Point, a) - w.Radius
	}
	return p.Sub(w.Point).Len() - w.Radius
}

// planSphereChains runs D5 steps 3-8 on a selection findSphereChainJunctions accepted.
func planSphereChains(b *topo.Body, fp facetedrecord.Payload, j sphereJunctions, rho float64,
	faceIndex map[*topo.Face]int) ([]sphereChain, error) {
	scale := 1.0
	for _, v := range fp.Verts {
		scale = max(scale, math.Abs(v.X), math.Abs(v.Y), math.Abs(v.Z))
	}
	slack := 64 * ulp * scale
	walks, err := walkSphereChains(j)
	if err != nil {
		return nil, err
	}
	out := make([]sphereChain, 0, len(walks))
	for _, wk := range walks {
		ch, err := readSphereChain(b, fp, j, wk, rho, faceIndex, scale, slack)
		if err != nil {
			return nil, err
		}
		out = append(out, ch)
	}
	return out, nil
}

// chainWalk is one chain of edges in walk order: edges[k] meets edges[k+1] at links[k].
type chainWalk struct {
	edges  []*topo.Edge
	links  []sphereLink
	closed bool
}

// walkSphereChains walks the junctions into chains (D5 step 3). Every member of a chain must share its base.
func walkSphereChains(j sphereJunctions) ([]chainWalk, error) {
	seen := map[*topo.Edge]bool{}
	var out []chainWalk
	walkFrom := func(e *topo.Edge) (chainWalk, error) {
		var cw chainWalk
		cur, via := e, (*topo.Vertex)(nil)
		for {
			seen[cur] = true
			cw.edges = append(cw.edges, cur)
			var next *sphereLink
			for i := range j.links[cur] {
				if j.links[cur][i].at != via {
					next = &j.links[cur][i]
				}
			}
			if next == nil {
				return cw, nil
			}
			cw.links = append(cw.links, *next)
			cur, via = next.other, next.at
			if cur == e {
				cw.closed = true
				return cw, nil
			}
			if seen[cur] {
				return chainWalk{}, fmt.Errorf("%w: a tangent chain does not close", decaderr.ErrUnsupported)
			}
		}
	}
	// An open chain starts at an edge with fewer than two links.
	for _, e := range j.edges {
		if seen[e] || !looksLikeSphereChainEdge(e) || len(j.links[e]) > 1 {
			continue
		}
		cw, err := walkFrom(e)
		if err != nil {
			return nil, err
		}
		out = append(out, cw)
	}
	for _, e := range j.edges {
		if seen[e] || !looksLikeSphereChainEdge(e) {
			continue
		}
		cw, err := walkFrom(e)
		if err != nil {
			return nil, err
		}
		if !cw.closed {
			return nil, fmt.Errorf("%w: a tangent chain does not close", decaderr.ErrUnsupported)
		}
		out = append(out, cw)
	}
	for _, cw := range out {
		for _, l := range cw.links {
			if l.base != cw.links[0].base {
				return nil, fmt.Errorf("%w: the sphere chain's edges do not share one sphere face",
					decaderr.ErrUnsupported)
			}
		}
	}
	return out, nil
}

// orientWalk turns the walk into the base face's loop order: the base's coedge of the first edge must run the
// way the walk does.
func orientWalk(cw chainWalk, base *topo.Face) (chainWalk, error) {
	first := cw.edges[0]
	var startOf *topo.Vertex
	if len(cw.links) > 0 {
		// The walk leaves the first edge at its first junction.
		startOf = first.Start
		if cw.links[0].at == first.Start {
			startOf = first.End
		}
	}
	forward, found := false, false
	for _, loop := range base.Loops {
		for _, ce := range loop.CoEdges {
			if ce.Edge == first {
				forward, found = ce.Forward, true
			}
		}
	}
	if !found {
		return chainWalk{}, fmt.Errorf("%w: a sphere chain edge is not on its sphere's boundary", decaderr.ErrUnsupported)
	}
	walkForward := startOf == nil || startOf == first.Start
	if walkForward == forward {
		return cw, nil
	}
	// Reverse: the edges in the other order, each link joining the same two edges.
	n := len(cw.edges)
	rev := chainWalk{closed: cw.closed}
	if cw.closed {
		// edges[0] stays first; the order of the rest turns.
		rev.edges = append(rev.edges, cw.edges[0])
		for k := n - 1; k >= 1; k-- {
			rev.edges = append(rev.edges, cw.edges[k])
		}
		for k := n - 1; k >= 0; k-- {
			rev.links = append(rev.links, sphereLink{other: rev.edges[(n-k)%n], at: cw.links[k].at,
				base: cw.links[k].base, kind: cw.links[k].kind, gap: cw.links[k].gap})
		}
		return rev, nil
	}
	for k := n - 1; k >= 0; k-- {
		rev.edges = append(rev.edges, cw.edges[k])
	}
	for k, l := range slices.Backward(cw.links) {
		rev.links = append(rev.links, sphereLink{other: cw.edges[k], at: l.at, base: l.base, kind: l.kind, gap: l.gap})
	}
	return rev, nil
}

// readSphereChain runs D5 steps 4-8 on one walked chain.
func readSphereChain(b *topo.Body, fp facetedrecord.Payload, j sphereJunctions, cw chainWalk, rho float64,
	faceIndex map[*topo.Face]int, scale, slack float64) (sphereChain, error) {
	var base *topo.Face
	if len(cw.links) > 0 {
		base = cw.links[0].base
	} else {
		for _, f := range cw.edges[0].Faces {
			if _, ok := f.Surface.(surfacegeom.Sphere); ok && base == nil {
				base = f
			}
		}
	}
	cw, err := orientWalk(cw, base)
	if err != nil {
		return sphereChain{}, err
	}
	sph, _ := base.Surface.(surfacegeom.Sphere)
	if err := sphereIsRecord(base, sph); err != nil {
		return sphereChain{}, err
	}
	rs, err := sph.Radius.In(units.Millimeter)
	if err != nil || !(rs > 0) || math.IsInf(rs, 0) {
		return sphereChain{}, fmt.Errorf("%w: the chain's sphere has no finite radius", decaderr.ErrUnsupported)
	}
	if base.Reversed {
		return sphereChain{}, fmt.Errorf("%w: a sphere chain whose sphere's material lies outside it is not built",
			decaderr.ErrUnsupported)
	}
	ch := sphereChain{base: base, closed: cw.closed, scale: scale, slack: slack,
		sphere: spherepipe.Base{Centre: sph.Center, Radius: rs}}
	baseVerts := map[int]struct{}{}
	for _, t := range facetsOfFace(fp.FaceOf, faceIndex[base]) {
		for _, v := range fp.Tris[t] {
			baseVerts[v] = struct{}{}
		}
	}
	for k, e := range cw.edges {
		m, err := readChainMember(fp, e, base, baseVerts, faceIndex, ch.sphere, rho, scale, slack)
		if err != nil {
			return sphereChain{}, err
		}
		m.ord = slices.Index(j.edges, e)
		// The chain leaves member k at links[k]; it runs from Start to End when that is End.
		switch {
		case k < len(cw.links):
			m.forward = cw.links[k].at == e.End
		case k > 0:
			m.forward = cw.links[k-1].at == e.Start
		default:
			m.forward = true
		}
		ch.members = append(ch.members, m)
		ch.keys = append(ch.keys, lineKey{e.Start.Position, e.End.Position})
	}
	// A bridged corner reads its seams from its canal neighbours and refuses an open chain (E3 D3).
	if err := ch.readBridges(fp); err != nil {
		return sphereChain{}, err
	}
	// Step 6: each open end (D5.1), at the first member's first vertex and the last member's last in chain order.
	n := len(ch.members)
	if !cw.closed {
		for i, k := range []int{0, n - 1} {
			m := ch.members[k]
			v := m.edge.Start
			if m.forward != (i == 0) {
				v = m.edge.End
			}
			end, err := readSphereChainEnd(b, fp, v, m, base, ch.sphere, faceIndex, slack)
			if err != nil {
				return sphereChain{}, err
			}
			ch.ends[i] = end
		}
	}
	// Step 7: the pipes and the junctions.
	for k := range ch.members {
		m := &ch.members[k]
		order := m.inOrder()
		mid := order[len(order)/2]
		pipeSlack := proofbound.ProductUpper(4, proofbound.AbsSumUpper(fp.VertexBound[mid], slack))
		m.pipe, err = spherepipe.NewMember(ch.sphere, m.spec, rho, fp.Verts[order[0]], fp.Verts[mid],
			fp.Verts[order[len(order)-1]], k, pipeSlack)
		if err != nil {
			return sphereChain{}, err
		}
	}
	for k, l := range cw.links {
		prev, next := ch.members[k], ch.members[(k+1)%n]
		if c, i, ok := capAt(prev, next); ok {
			// A K member's junction with its canal neighbour sits on the circle seam of the corner sphere and the
			// canal's cylinder, anchored at the base anchor V, which is the link's vertex.
			jn, seam, err := capJunction(fp, l, prev, next, c, i, ch.sphere, rho, slack)
			if err != nil {
				return sphereChain{}, err
			}
			ch.seams = append(ch.seams, seam)
			ch.joins = append(ch.joins, jn)
			continue
		}
		if b, i, ok := bridgeAt(prev, next); ok {
			// A bridged corner's junction with its canal neighbour sits on the flat's seam, anchored at the pole.
			// The link's vertex is the corner's base anchor V on that seam.
			if arc := b.seamArcs[i]; l.kind != seamCircle || heldIndex(fp, l.at) != arc[len(arc)-1] {
				return sphereChain{}, errSphereMember()
			}
			jn, seam, err := bridgeJunction(fp, prev, next, b, i, ch.sphere, rho, slack)
			if err != nil {
				return sphereChain{}, err
			}
			ch.seams = append(ch.seams, seam)
			ch.joins = append(ch.joins, jn)
			continue
		}
		seam, err := readChainSeam(fp, l, prev, next, ch.sphere, slack)
		if err != nil {
			return sphereChain{}, err
		}
		jn, err := chainJunction(prev, next, seam, rho, fp.Verts[seam.vertex])
		if err != nil {
			return sphereChain{}, err
		}
		ch.seams = append(ch.seams, seam)
		ch.joins = append(ch.joins, jn)
	}
	// Step 8: each member's parameters at its two ends, junctions or open ends' corners, must not cross.
	for k := range ch.members {
		u0, u1 := ch.memberRange(k)
		if !(u0.Hi < u1.Lo) {
			return sphereChain{}, fmt.Errorf("%w: member %d of the sphere chain vanishes at radius %g: the ball "+
				"rolls past its wall onto a face no selected edge borders", decaderr.ErrUnsupported, k, rho)
		}
		if at, ok := ch.canalAnchorsOrdered(k); !ok {
			return sphereChain{}, errBridgeBall(at)
		}
	}
	return ch, nil
}

// memberRange is member k's station parameters at its two ends in chain order: its junctions' U, or at an open end
// the parameter of the exact corner.
func (ch sphereChain) memberRange(k int) (intervaljet.Interval, intervaljet.Interval) {
	n := len(ch.members)
	m := ch.members[k]
	var u0, u1 intervaljet.Interval
	if k > 0 || ch.closed {
		u0 = ch.joins[(k+n-1)%n].U[1]
	} else {
		u0 = m.pipe.Param(ch.ends[0].corner)
	}
	if k < n-1 || ch.closed {
		u1 = ch.joins[k].U[0]
	} else {
		u1 = m.pipe.Param(ch.ends[1].corner)
	}
	return u0, u1
}

// chainMargin is the window margin of a member's wall (D6.2): R_c′/32 on a cylinder, r/32 on any other wall.
func chainMargin(w spherepipe.Wall, rho float64) float64 {
	if w.Kind == spherepipe.CylinderWall {
		return (w.Radius + rho) * windowMargin
	}
	return rho * windowMargin
}

// chainJunction builds the junction of two members on a line or circle seam (D1.4). Its window corner stands the
// larger of the two walls' margins along the seam beyond the wall contact, except next to a K member, where it stands
// the K member's own r/32 of arc: the canal's R_c′/32 would leave a K member too little room before the pole.
func chainJunction(prev, next chainMember, seam chainSeam, rho float64, edge r3.Vec) (spherepipe.Junction, error) {
	margin := max(chainMargin(prev.spec, rho), chainMargin(next.spec, rho))
	for _, m := range []chainMember{prev, next} {
		if m.cap != nil {
			margin = chainMargin(m.spec, rho)
		}
	}
	if seam.kind != seamLine {
		return spherepipe.CircleJunction(prev.pipe, next.pipe, seam.gap, margin, edge)
	}
	return spherepipe.LineJunction(prev.pipe, next.pipe, seam.g0, seam.gap, margin, edge)
}

// readChainMember runs D5 steps 4 and 5 on one edge: its wall, and the held chain with its falsifier. baseVerts
// holds the vertices of the base's facets.
func readChainMember(fp facetedrecord.Payload, e *topo.Edge, base *topo.Face, baseVerts map[int]struct{},
	faceIndex map[*topo.Face]int, sphere spherepipe.Base, rho, scale, slack float64) (chainMember, error) {
	wall := otherFace(e, base)
	spec, ok := chainWallOf(wall)
	if wall.Reversed || !ok {
		return chainMember{}, fmt.Errorf("%w: a sphere chain wall whose material lies outside it, or that is not a "+
			"plane, sphere or cylinder, is not built", decaderr.ErrUnsupported)
	}
	if e.Convex {
		return chainMember{}, fmt.Errorf("%w: a convex sphere chain is not built", decaderr.ErrUnsupported)
	}
	if spec.Kind == spherepipe.SphereWall {
		return readBridgedMember(fp, e, base, baseVerts, faceIndex, sphere, rho, scale, slack)
	}
	// A plane or cylinder wall's tag must be the surface its face stands for, with no stated displacement.
	if !tagIsRecord(wall) || wall.AxialDelta != 0 {
		return chainMember{}, fmt.Errorf("%w: a face whose tag is not proven to be exactly the surface its revolve "+
			"record denotes (retained-edge-blend SR1)", decaderr.ErrUnsupported)
	}
	m := chainMember{edge: e, wall: wall, spec: spec}
	held, err := heldEdgeChain(fp, e, faceIndex[wall], baseVerts)
	if err != nil {
		return chainMember{}, err
	}
	m.held = held
	for _, v := range held {
		p, tol := fp.Verts[v], proofbound.AbsSumUpper(fp.VertexBound[v], slack)
		if math.Abs(p.Sub(sphere.Centre).Len()-sphere.Radius) > tol || math.Abs(wallDistance(spec, p)) > tol {
			return chainMember{}, errChainHeldEdge(p)
		}
	}
	return m, nil
}

func errChainHeldEdge(p r3.Vec) error {
	return fmt.Errorf("%w: the sphere chain's held edge does not lie on its two faces at %s", decaderr.ErrUnsupported,
		selectorquery.RenderVec(p))
}

// heldEdgeChain reads the edge's held vertex chain from Start to End: the run of the wall's boundary loop
// between the two end vertices whose inner vertices all lie on the base's facets, as readSaddle reads a seam.
func heldEdgeChain(fp facetedrecord.Payload, e *topo.Edge, wallFace int, baseVerts map[int]struct{}) ([]int, error) {
	start, end := heldIndex(fp, e.Start), heldIndex(fp, e.End)
	if start < 0 || end < 0 {
		return nil, fmt.Errorf("%w: an edge end is not a vertex of the held mesh", decaderr.ErrUnsupported)
	}
	loops, err := boundaryLoops(fp.Tris, facetsOfFace(fp.FaceOf, wallFace))
	if err != nil {
		return nil, err
	}
	var found [][]int
	for _, loop := range loops {
		i0, i1 := indexIn(loop, start), indexIn(loop, end)
		if i0 < 0 || i1 < 0 {
			continue
		}
		n := len(loop)
		for _, step := range []int{1, -1} {
			chain := []int{start}
			good := true
			for i := ((i0+step)%n + n) % n; i != i1; i = ((i+step)%n + n) % n {
				if _, on := baseVerts[loop[i]]; !on {
					good = false
					break
				}
				chain = append(chain, loop[i])
			}
			if good {
				found = append(found, append(chain, end))
			}
		}
	}
	if len(found) != 1 {
		return nil, fmt.Errorf("%w: the sphere chain edge is not one run of its wall's boundary", decaderr.ErrUnsupported)
	}
	return found[0], nil
}

// readChainSeam reads the seam of the junction l between prev and next: for a line seam the point g0 where the
// cylinder's axis point falls on the plane, and the falsifier of D5 step 7: the held junction vertex lies within
// its bound plus slack of the point where the seam meets the base. A circle seam reads its centre C2, unit axis â_Y
// and radius R2 from the two walls' specs and refuses a cylinder with no axis direction; its held vertex is checked
// where its base anchor is read (readBridgeAnchor).
func readChainSeam(fp facetedrecord.Payload, l sphereLink, prev, next chainMember, sphere spherepipe.Base,
	slack float64) (chainSeam, error) {
	s := chainSeam{kind: l.kind, gap: l.gap, vertex: heldIndex(fp, l.at)}
	if s.vertex < 0 {
		return chainSeam{}, fmt.Errorf("%w: an edge end is not a vertex of the held mesh", decaderr.ErrUnsupported)
	}
	if l.kind == seamCircle {
		s.centre, s.axis, s.radius = circleSeamOf(prev, next)
		if s.axis == (r3.Vec{}) {
			return chainSeam{}, errChainHeldEdge(l.at.Position)
		}
		return s, nil
	}
	if l.kind != seamLine {
		return s, nil
	}
	g0, dir, ok := lineSeamFoot(prev, next)
	if !ok {
		return chainSeam{}, errChainHeldEdge(l.at.Position)
	}
	s.g0, s.dir = g0, dir
	// E_J is the root of |g0 + s·â − S| = R_s nearest the held vertex.
	held := fp.Verts[s.vertex]
	q := s.g0.Sub(sphere.Centre)
	b := q.Dot(dir)
	disc := b*b - (q.Dot(q) - sphere.Radius*sphere.Radius)
	if !(disc >= 0) {
		return chainSeam{}, errChainHeldEdge(held)
	}
	r := math.Sqrt(disc)
	best := math.Inf(1)
	for _, t := range []float64{-b + r, -b - r} {
		best = min(best, s.g0.Add(dir.Scale(t)).Sub(held).Len())
	}
	if best > proofbound.AbsSumUpper(fp.VertexBound[s.vertex], slack) {
		return chainSeam{}, errChainHeldEdge(held)
	}
	return s, nil
}

// circleSeamOf is a circle seam's centre C2 and radius R2, the sphere wall's, and the cylinder wall's unit axis â_Y.
// The axis is zero when the cylinder's axis has no direction.
func circleSeamOf(prev, next chainMember) (r3.Vec, r3.Vec, float64) {
	sp, cy := prev.spec, next.spec
	if sp.Kind == spherepipe.CylinderWall {
		sp, cy = cy, sp
	}
	axis, _ := cy.Dir.Normalize()
	return sp.Point, axis, sp.Radius
}

// lineSeamFoot is a line seam's point g0 where the cylinder's axis point falls on the plane, and the cylinder's unit
// axis direction. ok is false when the axis has no direction.
func lineSeamFoot(prev, next chainMember) (r3.Vec, r3.Vec, bool) {
	pl, cy := prev.spec, next.spec
	if pl.Kind == spherepipe.CylinderWall {
		pl, cy = cy, pl
	}
	n := pl.Dir
	g0 := cy.Point.Sub(n.Scale(n.Dot(cy.Point.Sub(pl.Point)) / n.Dot(n)))
	dir, ok := cy.Dir.Normalize()
	return g0, dir, ok
}

// findSphereChain re-finds a planned chain on a partly blended body by its members' endpoint keys.
func findSphereChain(b *topo.Body, fp facetedrecord.Payload, ch sphereChain, rho float64,
	faceIndex map[*topo.Face]int) (sphereChain, error) {
	found := make([]*topo.Edge, 0, len(ch.keys))
	for _, k := range ch.keys {
		e, ok := findEdge(b, k, 64*ulp*ch.scale, looksLikeSphereChainEdge)
		if !ok {
			return sphereChain{}, fmt.Errorf("%w: a selected edge is no longer an edge of the partly blended body",
				decaderr.ErrUnsupported)
		}
		found = append(found, e)
	}
	j, ok, err := findSphereChainJunctions(b, found)
	if err != nil {
		return sphereChain{}, err
	}
	if !ok {
		return sphereChain{}, fmt.Errorf("%w: a chain changed shape under an earlier blend", decaderr.ErrUnsupported)
	}
	chains, err := planSphereChains(b, fp, j, rho, faceIndex)
	if err != nil {
		return sphereChain{}, err
	}
	if len(chains) != 1 || len(chains[0].members) != len(ch.members) {
		return sphereChain{}, fmt.Errorf("%w: a chain changed shape under an earlier blend", decaderr.ErrUnsupported)
	}
	out := chains[0]
	for i := range out.members {
		matched := false
		for _, m0 := range ch.members {
			if sameEdgeKey(m0.edge, out.members[i].edge) {
				out.members[i].ord, matched = m0.ord, true
			}
		}
		if !matched {
			return sphereChain{}, fmt.Errorf("%w: a chain edge's selection ordinal is not found", decaderr.ErrUnsupported)
		}
	}
	return out, nil
}
