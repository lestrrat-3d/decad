package retainedblend

import (
	"context"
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
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Bridged corners of a sphere chain (agent-docs/modify-design.md Part E §4.11, "Bridged corners"): a sphere-sphere
// member whose cap, a retained sphere, is buried by the fillet and whose flat touches the cap's sphere at its pole.
// The member is rebuilt as a plane member on that flat, its two junctions are line junctions on the flat's seams
// with the neighbouring canal members, anchored at the pole, and the cap's facets are deleted.

// bridgeAngleTol is how far from a degenerate cap angle the recognition's float pre-check of the cap's seam tangents
// stays. It only refuses: spherepipe decides the angle in intervals before any cap is read as buried.
const bridgeAngleTol = 1e-9

// bridgeCorner is a bridged corner (D1.1).
type bridgeCorner struct {
	cap    *topo.Face
	flat   *topo.Face
	corner spherepipe.Corner
	pole   int // the held pole vertex P
	// capHeld is the held vertices of cap's boundary loop (P, the V's, the seam arcs, the edge). It feeds
	// plan.replaced only; the bridge box reads every vertex of the cap's facets (bridgeBox).
	capHeld []int
	// walls is the two cylinder walls Y_a and Y_b, in the order every [2] field below uses. readBridge runs before
	// m.forward is set, so readSphereChain picks each junction's index i by matching the canal neighbour's wall here.
	walls [2]*topo.Face
	// seamArcs is the held vertices of the seam arcs on Y_a and Y_b, from P to the base anchor V.
	seamArcs [2][]int
	// lineGap holds lineSeam's gaps of (F, Y_a) and (F, Y_b), circleGap circleSeam's gaps of (K, Y_a) and (K, Y_b),
	// which δ_V charges (D1.4), and poleGap the pole identity's gap gap_F (D1.3).
	lineGap, circleGap [2]float64
	poleGap            float64
}

// errSphereMember is D7 row 7's refusal, kept for a sphere-sphere member that is no bridged corner (D5 row 27).
func errSphereMember() error {
	return fmt.Errorf("%w: a sphere-sphere member of a sphere chain is not built", decaderr.ErrUnsupported)
}

// errBridgeFlat is D5 row 29.
func errBridgeFlat(c2 r3.Vec) error {
	return fmt.Errorf("%w: the sphere chain's corner sphere centred at %s does not touch a flat tangent to both of its "+
		"cylinders", decaderr.ErrUnsupported, selectorquery.RenderVec(c2))
}

// errBridgeBall is D7 row 12's refusal of an undecided ball, at p.
func errBridgeBall(p r3.Vec) error {
	return fmt.Errorf("%w: the sphere chain's junction at %s has no decided ball", decaderr.ErrUnsupported,
		selectorquery.RenderVec(p))
}

// poleSeam decides D1.1 item 3's pole identity for a plane wall flat and a sphere cap, shaped like lineSeam: both
// tags must read as exact records (readChainTagMode, sphereIsRecord), (n·(C2 − o))² = R2²·(n·n) by gapState at scale,
// and n·(o − C2) > 0 exactly, the sphere's centre lying behind the flat. It returns DegYes with the identity's gap
// seamGap(lhs, rhs, √(n·n)), DegNo when an item fails, and gapState's undecided state when the identity is undecided.
func poleSeam(flat, cap *topo.Face, scale float64) (clr.DegState, float64) {
	p, okP := readChainTagMode(flat, false)
	s, okS := cap.Surface.(surfacegeom.Sphere)
	if !okP || !p.isPlane || p.reversed || !okS || cap.Reversed {
		return clr.DegNo, 0
	}
	r2, err := s.Radius.In(units.Millimeter)
	if err != nil || !(r2 > 0) || math.IsInf(r2, 0) || !proofbound.FiniteVec(s.Center) || sphereIsRecord(cap, s) != nil {
		return clr.DegNo, 0
	}
	d := p.n.dot(ratVecOf(s.Center).sub(p.o))
	lhs := proofarith.MulRat(new(big.Rat), d, d)
	nn := p.n.dot(p.n)
	rhs := proofarith.MulRat(new(big.Rat), proofarith.MulRat(new(big.Rat), ratOf(r2), ratOf(r2)), nn)
	gs, _ := gapState(lhs, rhs, scale)
	if gs != clr.DegYes {
		return gs, 0
	}
	// The sphere's centre lies behind the flat: n·(o − C2) = −d must be positive.
	if d.Sign() >= 0 {
		return clr.DegNo, 0
	}
	nf, _ := nn.Float64()
	return clr.DegYes, seamGap(lhs, rhs, math.Sqrt(nf))
}

// edgesAt lists the edges of f's loops that end at v.
func edgesAt(f *topo.Face, v *topo.Vertex) []*topo.Edge {
	var out []*topo.Edge
	for _, loop := range f.Loops {
		for _, ce := range loop.CoEdges {
			if ce.Edge.Start == v || ce.Edge.End == v {
				out = append(out, ce.Edge)
			}
		}
	}
	return out
}

// readBridgedMember reads a sphere-sphere member as a bridged corner (E3 D3's readChainMember hook): the member's wall
// becomes the corner's flat and its held chain is the sphere-sphere edge's, read on the cap face and falsified against
// the base and the corner sphere (E2 D5 step 5). A member that is no bridged corner keeps D7 row 7's text.
func readBridgedMember(fp facetedrecord.Payload, e *topo.Edge, base *topo.Face, baseVerts map[int]struct{},
	faceIndex map[*topo.Face]int, sphere spherepipe.Base, scale, slack float64) (chainMember, error) {
	capFace := otherFace(e, base)
	b, ok, err := readBridge(fp, e, base, capFace, faceIndex, scale, slack)
	if err != nil {
		return chainMember{}, err
	}
	if !ok {
		return chainMember{}, errSphereMember()
	}
	spec, ok := chainWallOf(b.flat)
	capSpec, okCap := chainWallOf(capFace)
	if !ok || !okCap {
		return chainMember{}, errSphereMember()
	}
	m := chainMember{edge: e, wall: b.flat, spec: spec, bridge: b}
	held, err := heldEdgeChain(fp, e, faceIndex[capFace], baseVerts)
	if err != nil {
		return chainMember{}, err
	}
	m.held = held
	for _, v := range held {
		p, tol := fp.Verts[v], proofbound.AbsSumUpper(fp.VertexBound[v], slack)
		if math.Abs(p.Sub(sphere.Centre).Len()-sphere.Radius) > tol || math.Abs(wallDistance(capSpec, p)) > tol {
			return chainMember{}, errChainHeldEdge(p)
		}
	}
	return m, nil
}

// readBridge runs D1.1 items 1-4's topology and tag identities for the sphere-sphere member of edge e whose cap is
// the face cap: the cap's one loop of three edges, the pole P where its seam arcs meet and the four edges there, the
// flat F, and the identities lineSeam for (F, Y_a) and (F, Y_b), circleSeam for (K, Y_a) and (K, Y_b) and poleSeam
// for (F, K). ok is false when item 1 or 2 does not hold; the caller then keeps E2 D7 row 7's text. It refuses D5
// row 29 when an identity of item 3 fails, and the "nearly tangent" text when one is undecided. The held pole must lie
// within its bound plus slack plus the identity's gap of the exact pole, else row 20. scale is the held mesh's
// coordinate scale; each identity reads the larger of it and the junction's own tag scale.
func readBridge(fp facetedrecord.Payload, e *topo.Edge, base, cap *topo.Face, faceIndex map[*topo.Face]int,
	scale, slack float64) (*bridgeCorner, bool, error) {
	sph, ok := cap.Surface.(surfacegeom.Sphere)
	if !ok || cap.Reversed || !cap.RetainedTag || cap.TagDeparture != 0 || sphereIsRecord(cap, sph) != nil {
		return nil, false, nil
	}
	r2, err := sph.Radius.In(units.Millimeter)
	if err != nil || !(r2 > 0) || math.IsInf(r2, 0) || !proofbound.FiniteVec(sph.Center) {
		return nil, false, nil
	}
	// Item 1: one loop of three edges, e and the two seam edges.
	if len(cap.Loops) != 1 || len(cap.Loops[0].CoEdges) != 3 {
		return nil, false, nil
	}
	var seamEdge []*topo.Edge
	for _, ce := range cap.Loops[0].CoEdges {
		if ce.Edge != e {
			seamEdge = append(seamEdge, ce.Edge)
		}
	}
	if len(seamEdge) != 2 || seamEdge[0] == seamEdge[1] {
		return nil, false, nil
	}
	b := &bridgeCorner{cap: cap}
	var vertex [2]*topo.Vertex // V_a and V_b
	var pole *topo.Vertex
	for i, s := range seamEdge {
		if len(s.Faces) != 2 || s.Start == nil || s.End == nil || s.Start == s.End {
			return nil, false, nil
		}
		y := otherFace(s, cap)
		if y == nil || y == base || !y.RetainedTag || y.Reversed {
			return nil, false, nil
		}
		b.walls[i] = y
	}
	if b.walls[0] == b.walls[1] {
		return nil, false, nil
	}
	for _, v := range []*topo.Vertex{seamEdge[0].Start, seamEdge[0].End} {
		if v == seamEdge[1].Start || v == seamEdge[1].End {
			if pole != nil {
				return nil, false, nil
			}
			pole = v
		}
	}
	if pole == nil || pole == e.Start || pole == e.End {
		return nil, false, nil
	}
	for i, s := range seamEdge {
		vertex[i] = s.Start
		if vertex[i] == pole {
			vertex[i] = s.End
		}
	}
	if !(vertex[0] == e.Start && vertex[1] == e.End) && !(vertex[0] == e.End && vertex[1] == e.Start) {
		return nil, false, nil
	}
	// Item 2: four edges at P, the flat F between Y_a and Y_b's other edges there.
	var lineEdge [2]*topo.Edge
	for i, y := range b.walls {
		at := edgesAt(y, pole)
		if len(at) != 2 || !slices.Contains(at, seamEdge[i]) {
			return nil, false, nil
		}
		lineEdge[i] = at[0]
		if lineEdge[i] == seamEdge[i] {
			lineEdge[i] = at[1]
		}
	}
	if lineEdge[0] == lineEdge[1] || len(lineEdge[0].Faces) != 2 || len(lineEdge[1].Faces) != 2 {
		return nil, false, nil
	}
	flat := otherFace(lineEdge[0], b.walls[0])
	if flat == nil || flat != otherFace(lineEdge[1], b.walls[1]) || flat == cap || flat == base {
		return nil, false, nil
	}
	if at := edgesAt(flat, pole); len(at) != 2 || !slices.Contains(at, lineEdge[0]) || !slices.Contains(at, lineEdge[1]) {
		return nil, false, nil
	}
	if at := edgesAt(cap, pole); len(at) != 2 {
		return nil, false, nil
	}
	pl, isPlane := flat.Surface.(surfacegeom.Plane)
	if !isPlane || !flat.RetainedTag || flat.TagDeparture != 0 || flat.AxialDelta != 0 || flat.Reversed ||
		!tagIsRecord(flat) {
		return nil, false, nil
	}
	b.flat = flat
	b.corner = spherepipe.Corner{Centre: sph.Center, Radius: r2, Normal: pl.Frame.N()}
	// Item 3: the identities.
	decide := func(state clr.DegState) error {
		switch state {
		case clr.DegYes:
			return nil
		case clr.DegNo:
			return errBridgeFlat(sph.Center)
		}
		return fmt.Errorf("%w: the junction at %s is nearly tangent and the tags cannot decide it",
			decaderr.ErrUnsupported, selectorquery.RenderVec(pole.Position))
	}
	for i, y := range b.walls {
		state, gap := circleSeam(cap, y, max(scale, junctionScale(cap, y)))
		if state != clr.DegYes {
			// E2's junction search proved this identity at the junction with the canal neighbour; a neighbour that is
			// not Y_a or Y_b keeps row 7.
			return nil, false, nil
		}
		b.circleGap[i] = gap
		state, gap = lineSeam(flat, y, max(scale, junctionScale(flat, y)))
		if err := decide(state); err != nil {
			return nil, false, err
		}
		b.lineGap[i] = gap
	}
	state, gap := poleSeam(flat, cap, max(scale, junctionScale(flat, cap)))
	if err := decide(state); err != nil {
		return nil, false, err
	}
	b.poleGap = gap
	// The held vertices.
	b.pole = heldIndex(fp, pole)
	held := [2]int{heldIndex(fp, vertex[0]), heldIndex(fp, vertex[1])}
	if b.pole < 0 || held[0] < 0 || held[1] < 0 {
		return nil, false, nil
	}
	loops, err := boundaryLoops(fp.Tris, facetsOfFace(fp.FaceOf, faceIndex[cap]))
	if err != nil || len(loops) != 1 {
		return nil, false, nil
	}
	loop := loops[0]
	b.capHeld = slices.Clone(loop)
	for i := range 2 {
		arc, ok := seamArc(loop, b.pole, held[i], held[1-i])
		if !ok {
			return nil, false, nil
		}
		b.seamArcs[i] = arc
	}
	// Falsifiers (D1.3): every vertex of a seam arc lies on the corner sphere and on its cylinder within its bound plus
	// slack, and the held pole within its bound, slack and the gap of the exact pole.
	capSpec, _ := chainWallOf(cap)
	for i, y := range b.walls {
		wall, ok := chainWallOf(y)
		if !ok {
			return nil, false, nil
		}
		for _, v := range b.seamArcs[i] {
			p, tol := fp.Verts[v], proofbound.AbsSumUpper(fp.VertexBound[v], slack)
			if math.Abs(wallDistance(capSpec, p)) > tol || math.Abs(wallDistance(wall, p)) > tol {
				return nil, false, errChainHeldEdge(p)
			}
		}
	}
	exact, bound := b.corner.Pole()
	tol := proofbound.AbsSumUpper(fp.VertexBound[b.pole], slack, b.poleGap, bound)
	if !(fp.Verts[b.pole].Sub(exact).Len() <= tol) {
		return nil, false, errChainHeldEdge(fp.Verts[b.pole])
	}
	return b, true, nil
}

// seamArc is the run of loop from vertex p to vertex v, not passing the other base vertex other: the held seam arc.
// Exactly one direction round the loop reaches v first.
func seamArc(loop []int, p, v, other int) ([]int, bool) {
	i0 := indexIn(loop, p)
	if i0 < 0 || indexIn(loop, v) < 0 || indexIn(loop, other) < 0 {
		return nil, false
	}
	n := len(loop)
	var found [][]int
	for _, step := range []int{1, -1} {
		arc := []int{p}
		for k := 1; k < n; k++ {
			x := loop[((i0+step*k)%n+n)%n]
			if x == other {
				break
			}
			arc = append(arc, x)
			if x == v {
				found = append(found, arc)
				break
			}
		}
	}
	if len(found) != 1 {
		return nil, false
	}
	return found[0], true
}

// readBridges finishes every bridged corner of the chain after its members are read (D3): an open chain refuses D5
// row 28; a flat that walls another member refuses row 30; each corner's two cylinder walls must be its two chain
// neighbours' walls, whose held midpoints sign the seams' directions into their faces (D1.3), and the cap's angle at
// the pole must lie below π, else row 29.
func (ch *sphereChain) readBridges(fp facetedrecord.Payload) error {
	n := len(ch.members)
	for _, m := range ch.members {
		if m.bridge != nil && !ch.closed {
			return fmt.Errorf("%w: a sphere chain that buries a corner sphere is built only when it closes",
				decaderr.ErrUnsupported)
		}
	}
	for k, m := range ch.members {
		if m.bridge == nil {
			continue
		}
		for j, o := range ch.members {
			if j != k && o.wall == m.wall {
				pole, _ := m.bridge.corner.Pole()
				return fmt.Errorf("%w: the sphere chain's flat at %s borders more than one member",
					decaderr.ErrUnsupported, selectorquery.RenderVec(pole))
			}
		}
	}
	for k, m := range ch.members {
		b := m.bridge
		if b == nil {
			continue
		}
		if n < 3 {
			return errSphereMember()
		}
		neighbours := [2]chainMember{ch.members[(k+n-1)%n], ch.members[(k+1)%n]}
		for i := range 2 {
			j := slices.IndexFunc(neighbours[:], func(o chainMember) bool { return o.wall == b.walls[i] })
			if j < 0 || neighbours[j].spec.Kind != spherepipe.CylinderWall {
				return errSphereMember()
			}
			canal := neighbours[j]
			axis, ok := canal.spec.Dir.Normalize()
			order := canal.inOrder()
			mid := order[len(order)/2]
			d := axis.Dot(fp.Verts[mid].Sub(b.corner.Centre))
			if !ok || !(math.Abs(d) > proofbound.AbsSumUpper(fp.VertexBound[mid], ch.slack)) {
				return errBridgeFlat(b.corner.Centre)
			}
			b.corner.Out[i] = axis.Scale(math.Copysign(1, d))
		}
		if !capAngleDecided(b.corner) {
			return errBridgeFlat(b.corner.Centre)
		}
	}
	return nil
}

// capAngleDecided is a float pre-check of D1.3: the cap's seam tangents at the pole point away from each other's seam
// by more than bridgeAngleTol, and the cap's angle between them stays below π by more than bridgeAngleTol. It only
// refuses; CapBuried decides the same in intervals.
func capAngleDecided(c spherepipe.Corner) bool {
	n, ok0 := c.Normal.Normalize()
	ga, ok1 := c.Out[0].Normalize()
	gb, ok2 := c.Out[1].Normalize()
	ta, ok3 := ga.Cross(n).Normalize()
	tb, ok4 := gb.Cross(n).Normalize()
	if !ok0 || !ok1 || !ok2 || !ok3 || !ok4 {
		return false
	}
	da, db := ta.Dot(gb), tb.Dot(ga)
	if !(math.Abs(da) > bridgeAngleTol) || !(math.Abs(db) > bridgeAngleTol) {
		return false
	}
	if da > 0 {
		ta = ta.Scale(-1)
	}
	if db > 0 {
		tb = tb.Scale(-1)
	}
	return ta.Dot(tb) > -1+bridgeAngleTol
}

// bridgeAt reads the junction of members prev and next as a bridged corner's junction with its canal neighbour: the
// corner and the index of its seam, the position of the canal's wall in the corner's walls.
func bridgeAt(prev, next chainMember) (*bridgeCorner, int, bool) {
	b, canal := prev.bridge, next
	if b == nil {
		b, canal = next.bridge, prev
	}
	if b == nil || canal.bridge != nil {
		return nil, 0, false
	}
	for i, w := range b.walls {
		if w == canal.wall {
			return b, i, true
		}
	}
	return nil, 0, false
}

// bridgeJunction builds the junction of a bridged member and its canal neighbour on seam (F, Y) (D1.4), with the
// junction's seam anchor P and base anchor V, and applies D1.7's lower-limit and sliver rules. sphere is the chain's
// base, which V reads.
//
// The root of the ball's centre is the one on the pole's side of the roots' midpoint; BridgeJunction reads it from
// the pole's float image, so a pole within 4·(β(P) + slack) of the midpoint refuses row 12 here (D8). D5 row 31
// refuses d_P ≤ 0, row 32 d_P below D1.7's d_min, and row 12 a canal parameter of V that does not lie past the
// junction's.
func bridgeJunction(fp facetedrecord.Payload, prev, next chainMember, b *bridgeCorner, seam int,
	sphere spherepipe.Base, rho, slack float64) (spherepipe.Junction, chainSeam, error) {
	pole, poleBound := b.corner.Pole()
	canal, plane, canalIsNext := prev, next, false
	if prev.bridge != nil {
		canal, plane, canalIsNext = next, prev, true
	}
	g0, dir, ok := lineSeamFoot(prev, next)
	nHat, okN := plane.spec.Dir.Normalize()
	if !ok || !okN {
		return spherepipe.Junction{}, chainSeam{}, errBridgeBall(pole)
	}
	// D8: the root choice's refusal band.
	band := proofbound.AbsSumUpper(proofbound.ProductUpper(4, proofbound.AbsSumUpper(fp.VertexBound[b.pole], slack)),
		poleBound)
	side := pole.Sub(g0).Dot(dir) + g0.Add(nHat.Scale(rho)).Sub(sphere.Centre).Dot(dir)
	if !(math.Abs(side) > band) {
		return spherepipe.Junction{}, chainSeam{}, errBridgeBall(pole)
	}
	margin := max(chainMargin(prev.spec, rho), chainMargin(next.spec, rho))
	jn, dP, err := spherepipe.BridgeJunction(prev.pipe, next.pipe, b.corner, seam, g0, b.lineGap[seam], margin)
	if err != nil {
		return spherepipe.Junction{}, chainSeam{}, err
	}
	if !dP.FiniteOrdered() {
		return spherepipe.Junction{}, chainSeam{}, errBridgeBall(pole)
	}
	if !(dP.Hi > 0) {
		return spherepipe.Junction{}, chainSeam{}, errBridgeTouch(rho, pole, b.corner.RStar(sphere))
	}
	dMin := max(proofbound.ProductUpper(4, proofbound.AbsSumUpper(fp.VertexBound[b.pole], slack)), rho/64)
	if !(dP.Lo >= dMin) {
		return spherepipe.Junction{}, chainSeam{}, fmt.Errorf("%w: the sphere chain's flat member at %s is too short at "+
			"radius %g to build", decaderr.ErrUnsupported, selectorquery.RenderVec(pole), rho)
	}
	// The base anchor V and its falsifier.
	arc := b.seamArcs[seam]
	vHeld := arc[len(arc)-1]
	held := fp.Verts[vHeld]
	tol := proofbound.AbsSumUpper(fp.VertexBound[vHeld], slack)
	at, widen, ok := bridgeBaseAnchor(sphere, b.corner, canal.spec, held, tol, b.circleGap[seam], slack)
	if !ok {
		return spherepipe.Junction{}, chainSeam{}, errBridgeBall(pole)
	}
	if !(held.Sub(at).Len() <= proofbound.AbsSumUpper(tol, widen)) {
		return spherepipe.Junction{}, chainSeam{}, errChainHeldEdge(held)
	}
	// The canal's parameter of V must lie past the junction's, into the member.
	axis, ok := ivecOf(canal.spec.Dir).unit()
	if !ok {
		return spherepipe.Junction{}, chainSeam{}, errBridgeBall(pole)
	}
	pv, ok := turnedParam(canal.pipe, at, canal.spec.Point, axis, widen)
	if !ok || (canalIsNext && !(jn.U[1].Hi < pv.Lo)) || (!canalIsNext && !(pv.Hi < jn.U[0].Lo)) {
		return spherepipe.Junction{}, chainSeam{}, errBridgeBall(pole)
	}
	return jn, chainSeam{kind: seamLine, gap: b.lineGap[seam], g0: g0, dir: dir, vertex: b.pole, bridge: true,
		base: vHeld, baseAt: at, baseWiden: widen, arc: arc}, nil
}

// errBridgeTouch is D5 row 31's text: a ball of radius rho touches the corner sphere at p.
func errBridgeTouch(rho float64, p r3.Vec, rStar float64) error {
	return fmt.Errorf("%w: the sphere chain's ball of radius %g touches the corner sphere at %s, which is built only "+
		"above radius %g", decaderr.ErrUnsupported, rho, selectorquery.RenderVec(p), rStar)
}

// bridgeBaseAnchor encloses the base anchor V of a bridged junction (D1.4): where the corner sphere's seam circle with
// the canal's cylinder meets the base. In the plane Π through the corner's centre C2 normal to the cylinder's axis â
// it is a meeting of two circles, the corner sphere's (centre C2, radius R2) and the base's (centre
// S_Π = S + ((C2 − S)·â)·â, radius √(R_s² − ((C2 − S)·â)²)): with e1 from S_Π to C2, D = |C2 − S_Π| and
// t = (ρ_B² + D² − R2²)/(2D) the roots are S_Π + t·e1 ± w·e2, w = √(ρ_B² − t²). The root nearer held is taken; roots
// closer than 4·tol refuse. The result is the float image of that root and a bound of its distance from the exact V,
// the enclosure's own width plus 4·slack plus the circle seam's gap, as E2's edgeParam charges a seam's gap.
func bridgeBaseAnchor(sphere spherepipe.Base, c spherepipe.Corner, canal spherepipe.Wall, held r3.Vec, tol, gap,
	slack float64) (r3.Vec, float64, bool) {
	a, ok := ivecOf(canal.Dir).unit()
	if !ok {
		return r3.Vec{}, 0, false
	}
	c2, s := ivecOf(c.Centre), ivecOf(sphere.Centre)
	h := ivDot(c2.sub(s), a)
	sPi := s.add(a.scale(h))
	d := c2.sub(sPi)
	dd := ivDot(d, d)
	dl, ok := dd.Sqrt()
	if !ok || !(dl.Lo > 0) {
		return r3.Vec{}, 0, false
	}
	var e1 ivec
	for i := range e1 {
		if e1[i], ok = d[i].Div(dl); !ok {
			return r3.Vec{}, 0, false
		}
	}
	e2 := a.cross(e1)
	rhoB2 := intervaljet.Point(sphere.Radius).Sq().Sub(h.Sq())
	t, ok := rhoB2.Add(dd).Sub(intervaljet.Point(c.Radius).Sq()).Div(dl.Mul(intervaljet.Point(2)))
	if !ok {
		return r3.Vec{}, 0, false
	}
	w2 := rhoB2.Sub(t.Sq())
	if !(w2.Lo > 0) {
		return r3.Vec{}, 0, false
	}
	w, ok := w2.Sqrt()
	if !ok || !(2*w.Lo > proofbound.ProductUpper(4, tol)) {
		return r3.Vec{}, 0, false
	}
	var best ivec
	bestDist := math.Inf(1)
	foot := sPi.add(e1.scale(t))
	for _, sign := range []float64{1, -1} {
		x := foot.add(e2.scale(w.Mul(intervaljet.Point(sign))))
		if dist := ivecMid(x).Sub(held).Len(); dist < bestDist {
			best, bestDist = x, dist
		}
	}
	if math.IsInf(bestDist, 0) || math.IsNaN(bestDist) {
		return r3.Vec{}, 0, false
	}
	mid := ivecMid(best)
	half := 0.0
	for i, x := range [3]float64{mid.X, mid.Y, mid.Z} {
		half = proofbound.AbsSumUpper(half, intervaljet.Up(best[i].Hi-x), intervaljet.Up(x-best[i].Lo))
	}
	return mid, proofbound.AbsSumUpper(half, proofbound.ProductUpper(4, slack), gap), true
}

// ivecMid is the float midpoint of an interval vector.
func ivecMid(a ivec) r3.Vec {
	return r3.Vec{X: midpointOf(a[0]), Y: midpointOf(a[1]), Z: midpointOf(a[2])}
}

// checkBridges runs D1.5 and D1.6 for every bridged corner of a planned chain: per corner, ClearOf for every member
// over its station range (row 33), then CapBuried (row 31 when decided not buried, row 34 when undecided). It returns
// nil at once for a chain with no bridged member.
func checkBridges(ctx context.Context, ch sphereChain, rho float64) error {
	for _, m := range ch.members {
		b := m.bridge
		if b == nil {
			continue
		}
		pole, _ := b.corner.Pole()
		for j, o := range ch.members {
			u0, u1 := ch.memberRange(j)
			if !o.pipe.ClearOf(b.corner.Centre, b.corner.Radius, u0, u1) {
				return fmt.Errorf("%w: the sphere chain's ball meets the corner sphere at %s", decaderr.ErrUnsupported,
					selectorquery.RenderVec(pole))
			}
		}
		buried, decided, err := spherepipe.CapBuried(ctx, ch.sphere, b.corner, rho)
		if err != nil {
			return err
		}
		switch {
		case !decided:
			return fmt.Errorf("%w: the sphere chain cannot decide that its ball buries the corner sphere at %s",
				decaderr.ErrUnsupported, selectorquery.RenderVec(pole))
		case !buried:
			return errBridgeTouch(rho, pole, b.corner.RStar(ch.sphere))
		}
	}
	return nil
}
