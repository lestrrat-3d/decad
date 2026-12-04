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
func poleSeam(flat, capFace *topo.Face, scale float64) (clr.DegState, float64) {
	p, okP := readChainTagMode(flat, false)
	s, okS := capFace.Surface.(surfacegeom.Sphere)
	if !okP || !p.isPlane || p.reversed || !okS || capFace.Reversed {
		return clr.DegNo, 0
	}
	r2, err := s.Radius.In(units.Millimeter)
	if err != nil || !(r2 > 0) || math.IsInf(r2, 0) || !proofbound.FiniteVec(s.Center) {
		return clr.DegNo, 0
	}
	if recordErr := sphereIsRecord(capFace, s); recordErr != nil {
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
// the base and the corner sphere (E2 D5 step 5). A member that is no bridged corner keeps D7 row 7's text. When the
// ball of radius rho provably touches the corner sphere (kRegime), the member is a K member instead: its wall is the
// cap face, its spec the corner sphere's SphereWall, and the corner rides in cap.
func readBridgedMember(fp facetedrecord.Payload, e *topo.Edge, base *topo.Face, baseVerts map[int]struct{},
	faceIndex map[*topo.Face]int, sphere spherepipe.Base, rho, scale, slack float64) (chainMember, error) {
	capFace := otherFace(e, base)
	capSpec, okCap := chainWallOf(capFace)
	if !okCap {
		return chainMember{}, errSphereMember()
	}
	// The held chain is read and falsified first (E2 D5 step 5), so an off-tag chain keeps row 20's text.
	held, err := heldEdgeChain(fp, e, faceIndex[capFace], baseVerts)
	if err != nil {
		return chainMember{}, err
	}
	for _, v := range held {
		p, tol := fp.Verts[v], proofbound.AbsSumUpper(fp.VertexBound[v], slack)
		if math.Abs(p.Sub(sphere.Centre).Len()-sphere.Radius) > tol || math.Abs(wallDistance(capSpec, p)) > tol {
			return chainMember{}, errChainHeldEdge(p)
		}
	}
	b, ok, err := readBridge(fp, e, base, capFace, faceIndex, scale, slack)
	if err != nil {
		return chainMember{}, err
	}
	if !ok {
		return chainMember{}, errSphereMember()
	}
	if kRegime(b, sphere, rho) {
		return chainMember{edge: e, wall: capFace, spec: capSpec, held: held, cap: b}, nil
	}
	spec, ok := chainWallOf(b.flat)
	if !ok {
		return chainMember{}, errSphereMember()
	}
	m := chainMember{edge: e, wall: b.flat, spec: spec, bridge: b, held: held}
	return m, nil
}

// kRegime reports whether the ball of radius rho touches the corner sphere of b rather than burying it: the
// enclosure of δ = |P + r·n̂_F − S|² − (R_s + r)² has a positive lower end, with P the corner's pole widened by its
// bound and n̂_F the unit outward normal of the flat. δ > 0 is r < r*_F where the ball touching the flat at the pole
// cannot reach the base, and every bridged build has δ < 0 (CapBuried's chart includes the pole), so a corner that
// reads true here was never built before. An undecided enclosure reads false and keeps the bridged path.
func kRegime(b *bridgeCorner, sphere spherepipe.Base, rho float64) bool {
	pole, bound := b.corner.Pole()
	n, ok := ivecOf(b.corner.Normal).unit()
	if !ok || !proofbound.FiniteVec(pole) || math.IsInf(bound, 0) || math.IsNaN(bound) {
		return false
	}
	var p ivec
	for i, x := range [3]float64{pole.X, pole.Y, pole.Z} {
		p[i] = intervaljet.Interval{Lo: intervaljet.Down(x - bound), Hi: intervaljet.Up(x + bound)}
	}
	r := intervaljet.Point(rho)
	q := p.add(n.scale(r)).sub(ivecOf(sphere.Centre))
	reach := intervaljet.Point(sphere.Radius).Add(r)
	delta := ivDot(q, q).Sub(reach.Sq())
	return delta.Lo > 0
}

// readBridge runs D1.1 items 1-4's topology and tag identities for the sphere-sphere member of edge e whose cap is
// the face cap: the cap's one loop of three edges, the pole P where its seam arcs meet and the four edges there, the
// flat F, and the identities lineSeam for (F, Y_a) and (F, Y_b), circleSeam for (K, Y_a) and (K, Y_b) and poleSeam
// for (F, K). ok is false when item 1 or 2 does not hold; the caller then keeps E2 D7 row 7's text. It refuses D5
// row 29 when an identity of item 3 fails, and the "nearly tangent" text when one is undecided. The held pole must lie
// within its bound plus slack plus the identity's gap of the exact pole, else row 20. scale is the held mesh's
// coordinate scale; each identity reads the larger of it and the junction's own tag scale.
func readBridge(fp facetedrecord.Payload, e *topo.Edge, base, capFace *topo.Face, faceIndex map[*topo.Face]int,
	scale, slack float64) (*bridgeCorner, bool, error) {
	sph, ok := capFace.Surface.(surfacegeom.Sphere)
	if !ok || capFace.Reversed || !capFace.RetainedTag || capFace.TagDeparture != 0 {
		return nil, false, nil
	}
	// Not a tag record, or a radius that is no length: not a bridged corner (row 7), never an error of its own.
	r2, err := sph.Radius.In(units.Millimeter)
	if recordErr := sphereIsRecord(capFace, sph); recordErr != nil || err != nil {
		return nil, false, nil //nolint:nilerr // a tag that is no record is no bridged corner, not a refusal
	}
	if !(r2 > 0) || math.IsInf(r2, 0) || !proofbound.FiniteVec(sph.Center) {
		return nil, false, nil
	}
	// Item 1: one loop of three edges, e and the two seam edges.
	if len(capFace.Loops) != 1 || len(capFace.Loops[0].CoEdges) != 3 {
		return nil, false, nil
	}
	var seamEdge []*topo.Edge
	for _, ce := range capFace.Loops[0].CoEdges {
		if ce.Edge != e {
			seamEdge = append(seamEdge, ce.Edge)
		}
	}
	if len(seamEdge) != 2 || seamEdge[0] == seamEdge[1] {
		return nil, false, nil
	}
	b := &bridgeCorner{cap: capFace}
	var vertex [2]*topo.Vertex // V_a and V_b
	var pole *topo.Vertex
	for i, s := range seamEdge {
		if len(s.Faces) != 2 || s.Start == nil || s.End == nil || s.Start == s.End {
			return nil, false, nil
		}
		y := otherFace(s, capFace)
		if y == nil || y == base || !y.RetainedTag || y.Reversed || !isCylinderFace(y) {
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
	if (vertex[0] != e.Start || vertex[1] != e.End) && (vertex[0] != e.End || vertex[1] != e.Start) {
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
	if flat == nil || flat != otherFace(lineEdge[1], b.walls[1]) || flat == capFace || flat == base {
		return nil, false, nil
	}
	if at := edgesAt(flat, pole); len(at) != 2 || !slices.Contains(at, lineEdge[0]) || !slices.Contains(at, lineEdge[1]) {
		return nil, false, nil
	}
	if at := edgesAt(capFace, pole); len(at) != 2 {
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
		state, gap := circleSeam(capFace, y, max(scale, junctionScale(capFace, y)))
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
	state, gap := poleSeam(flat, capFace, max(scale, junctionScale(flat, capFace)))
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
	loops, err := boundaryLoops(fp.Tris, facetsOfFace(fp.FaceOf, faceIndex[capFace]))
	if err == nil && len(loops) != 1 {
		return nil, false, nil
	}
	if err != nil {
		return nil, false, nil //nolint:nilerr // a cap whose facets form no boundary loop is no bridged corner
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
	capSpec, _ := chainWallOf(capFace)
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

// readBridges finishes every bridged corner and every K member of the chain after its members are read (D3): an open
// chain refuses D5 row 28 for a bridged corner and its own text for a K member; a K member and a bridged corner on
// corner spheres that meet or are one sphere refuse the mixed-corner text; a flat that walls another member refuses row
// 30; each corner's two cylinder walls must be its two chain neighbours' walls, whose held midpoints sign the seams'
// directions into their faces (D1.3), and a bridged corner's cap angle at the pole must lie below π, else row 29.
func (ch *sphereChain) readBridges(fp facetedrecord.Payload) error {
	n := len(ch.members)
	for _, m := range ch.members {
		switch {
		case m.bridge != nil && !ch.closed:
			return fmt.Errorf("%w: a sphere chain that buries a corner sphere is built only when it closes",
				decaderr.ErrUnsupported)
		case m.cap != nil && !ch.closed:
			return fmt.Errorf("%w: a sphere chain with a corner sphere member is built only when it closes",
				decaderr.ErrUnsupported)
		}
	}
	// checkBridges runs ClearOf of every member against each bridged corner's sphere, and a K member's balls touch their
	// own corner sphere, so a K member and a bridged corner on spheres that meet or are one could never pass it. The
	// float test only refuses: a rounding miss at exact touching falls through to ClearOf, which decides soundly.
	for _, k := range ch.members {
		if k.cap == nil {
			continue
		}
		for _, o := range ch.members {
			if o.bridge == nil {
				continue
			}
			if k.cap.corner.Centre.Sub(o.bridge.corner.Centre).Len() <= k.cap.corner.Radius+o.bridge.corner.Radius {
				return fmt.Errorf("%w: a sphere chain whose corner sphere at %s has both a corner sphere member and a "+
					"bridged corner is not built", decaderr.ErrUnsupported, selectorquery.RenderVec(k.cap.corner.Centre))
			}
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
			b = m.cap
		}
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
		// capAngleDecided guards CapBuried, which a K member never calls.
		if m.bridge != nil && !capAngleDecided(b.corner) {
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
	arc := b.seamArcs[seam]
	vHeld := arc[len(arc)-1]
	at, widen, err := readBridgeAnchor(fp.Verts[vHeld], fp.VertexBound[vHeld], sphere, b.corner, canal.spec, seam,
		b.circleGap[seam], slack)
	if err != nil {
		return spherepipe.Junction{}, chainSeam{}, err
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

// capAt reads the junction of members prev and next as a K member's junction with its canal neighbour: the K member's
// corner and the index of its seam, the position of the canal's wall in the corner's walls.
func capAt(prev, next chainMember) (*bridgeCorner, int, bool) {
	c, canal := prev.cap, next
	if c == nil {
		c, canal = next.cap, prev
	}
	if c == nil || canal.cap != nil || canal.bridge != nil {
		return nil, 0, false
	}
	for i, w := range c.walls {
		if w == canal.wall {
			return c, i, true
		}
	}
	return nil, 0, false
}

// kSliverLow bounds the seam arc from q to the pole below by the chord between their images on the sphere.
// Deduct the pole bound, q's radial offset and the rounding slacks from the measured chord.
func kSliverLow(q, pole, centre r3.Vec, radius, poleBound, slack float64) float64 {
	radialOffset := math.Abs(q.Sub(centre).Len() - radius)
	return q.Sub(pole).Len() - proofbound.AbsSumUpper(poleBound, radialOffset, slack, slack)
}

// capCornerBeforePole reports whether the window corner q lies strictly between the wall contact and the pole
// on the seam arc.
func capCornerBeforePole(seam chainSeam, wall, q, pole r3.Vec) bool {
	toQ, toP := seamArcPos(seam, wall, q), seamArcPos(seam, wall, pole)
	return toQ*toP > 0 && math.Abs(toQ) < math.Abs(toP)
}

// capJunction builds the junction of a K member and its canal neighbour on the circle seam (K, Y) (D1.4), with the
// seam's anchor V and the sliver rule. The link's vertex must be the corner's base anchor V of that seam, the last
// vertex of its held seam arc, which is also the seam's edge vertex E_J; the junction's ball is the root of the two
// circles in the seam's plane on E_J's side (spherepipe.CircleJunction).
//
// Q_J stands r/32 of arc beyond W_J along the seam, toward the pole P. The arc from Q_J to P must exceed D1.7's
// d_min = max(4·(β(P) + slack), r/64), and Q_J must lie between W_J and P, else the sliver text. The chord's lower
// bound deducts P's bound, Q_J's radial offset e_Q and two rounding slacks from the float chord length.
func capJunction(fp facetedrecord.Payload, l sphereLink, prev, next chainMember, c *bridgeCorner, seam int,
	sphere spherepipe.Base, rho, slack float64) (spherepipe.Junction, chainSeam, error) {
	arc := c.seamArcs[seam]
	vHeld := arc[len(arc)-1]
	if l.kind != seamCircle || heldIndex(fp, l.at) != vHeld {
		return spherepipe.Junction{}, chainSeam{}, errSphereMember()
	}
	sm, err := readChainSeam(fp, l, prev, next, sphere, slack)
	if err != nil {
		return spherepipe.Junction{}, chainSeam{}, err
	}
	jn, err := chainJunction(prev, next, sm, rho, fp.Verts[sm.vertex])
	if err != nil {
		return spherepipe.Junction{}, chainSeam{}, err
	}
	canal := prev
	if prev.cap != nil {
		canal = next
	}
	pole, poleBound := c.corner.Pole()
	dMin := max(proofbound.ProductUpper(4, proofbound.AbsSumUpper(fp.VertexBound[c.pole], slack)), rho/64)
	chord := kSliverLow(jn.Corner, pole, c.corner.Centre, c.corner.Radius, poleBound, slack)
	if !capCornerBeforePole(sm, jn.Wall, jn.Corner, pole) || !(chord >= dMin) {
		return spherepipe.Junction{}, chainSeam{}, fmt.Errorf("%w: the sphere chain's corner sphere member at %s is "+
			"too short at radius %g to build", decaderr.ErrUnsupported, selectorquery.RenderVec(pole), rho)
	}
	at, widen, err := readBridgeAnchor(fp.Verts[vHeld], fp.VertexBound[vHeld], sphere, c.corner, canal.spec, seam,
		c.circleGap[seam], slack)
	if err != nil {
		return spherepipe.Junction{}, chainSeam{}, err
	}
	sm.capAnchor, sm.base, sm.baseAt, sm.baseWiden = true, vHeld, at, widen
	return jn, sm, nil
}

// errBridgeTouch is D5 row 31's text: a ball of radius rho touches the corner sphere at p.
func errBridgeTouch(rho float64, p r3.Vec, rStar float64) error {
	return fmt.Errorf("%w: the sphere chain's ball of radius %g touches the corner sphere at %s, which is built only "+
		"above radius %g", decaderr.ErrUnsupported, rho, selectorquery.RenderVec(p), rStar)
}

// readBridgeAnchor reads a bridged junction's base anchor V (D1.3, D1.4) from the held V, held, with its bound beta:
// the held V must lie within beta plus slack of the base, of the corner sphere and of the canal's cylinder, else D7
// row 20. Those three surface checks are V's whole falsifier. The corner sphere and the cylinder are tangent along
// the seam, so a correct held V can lie farther from the exact V than beta, and a point check against the exact V
// would refuse a correct mesh. V is then chosen from the tags alone (bridgeBaseAnchor), with its widening, so the held
// V never picks it; an undecided choice refuses D7 row 12 at the corner's pole. seam (0 or 1) is the seam the junction
// lies on. readBridgedMember and readBridge make the same surface checks along the held edge and the seam arcs; this
// one states D1.3's falsifier at V where V is read.
func readBridgeAnchor(held r3.Vec, beta float64, sphere spherepipe.Base, c spherepipe.Corner, canal spherepipe.Wall,
	seam int, gap, slack float64) (r3.Vec, float64, error) {
	tol := proofbound.AbsSumUpper(beta, slack)
	capSpec := spherepipe.Wall{Kind: spherepipe.SphereWall, Point: c.Centre, Radius: c.Radius}
	onBase := math.Abs(held.Sub(sphere.Centre).Len()-sphere.Radius) <= tol
	if !onBase || !(math.Abs(wallDistance(capSpec, held)) <= tol) || !(math.Abs(wallDistance(canal, held)) <= tol) {
		return r3.Vec{}, 0, errChainHeldEdge(held)
	}
	at, widen, ok := bridgeBaseAnchor(sphere, c, canal, seam, tol, gap, slack)
	if !ok {
		pole, _ := c.Pole()
		return r3.Vec{}, 0, errBridgeBall(pole)
	}
	return at, widen, nil
}

// bridgeBaseAnchor encloses the base anchor V of a bridged junction (D1.4): where the corner sphere's seam circle with
// the canal's cylinder meets the base. In the plane Π through the corner's centre C2 normal to the cylinder's axis â
// it is a meeting of two circles, the corner sphere's (centre C2, radius R2) and the base's (centre
// S_Π = S + ((C2 − S)·â)·â, radius √(R_s² − ((C2 − S)·â)²)): with e1 from S_Π to C2, D = |C2 − S_Π| and
// t = (ρ_B² + D² − R2²)/(2D) the roots are S_Π + t·e1 ± w·e2, w = √(ρ_B² − t²); roots closer than 4·tol refuse. V is
// the root firstRootSide picks, from the tags alone. The result is the float image of that root and a bound of its
// distance from the exact V, the enclosure's own width plus 4·slack plus the circle seam's gap, as E2's edgeParam
// charges a seam's gap.
func bridgeBaseAnchor(sphere spherepipe.Base, c spherepipe.Corner, canal spherepipe.Wall, seam int, tol, gap,
	slack float64) (r3.Vec, float64, bool) {
	a, ok := ivecOf(canal.Dir).unit()
	if !ok {
		return r3.Vec{}, 0, false
	}
	sigma, ok := firstRootSide(sphere, c, canal.Dir, seam, slack)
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
	best := sPi.add(e1.scale(t)).add(e2.scale(w.Mul(intervaljet.Point(sigma))))
	mid := ivecMid(best)
	if !proofbound.FiniteVec(mid) {
		return r3.Vec{}, 0, false
	}
	half := 0.0
	for i, x := range [3]float64{mid.X, mid.Y, mid.Z} {
		half = proofbound.AbsSumUpper(half, intervaljet.Up(best[i].Hi-x), intervaljet.Up(x-best[i].Lo))
	}
	return mid, proofbound.AbsSumUpper(half, proofbound.ProductUpper(4, slack), gap), true
}

// firstRootSide picks which root of bridgeBaseAnchor is the base anchor V of the junction on seam (0 or 1), from the
// tags alone (D1.4): the root the seam arc reaches first from the pole P, leaving P along the cap's tangent û of that
// seam (D1.3). P lies outside the base, so the seam circle's arc inside the base has both roots as its ends and its
// midpoint on the line from C2 toward S_Π, and turning from P toward û the first root comes before that midpoint.
// Turning about n̂ × û, that root is S_Π + t·e1 + σ·w·e2 with σ the sign of â·(n̂ × û), because e1 × e2 = â. With
// û ∝ ĝ × n̂ signed so that û·ĝ′ < 0 (ĝ′ the other seam's direction), n̂ × û = ±ĝ, and ĝ is ±â, so |â·(n̂ × û)| is
// one to rounding. It is false when the pole lies within its bound plus 4·slack of the base (the slack covers the
// rounding of the float distance), when |û·ĝ′| is at most bridgeAngleTol, or when |â·(n̂ × û)| is at most one half;
// capAngleDecided has already refused a chain whose û are undecided.
func firstRootSide(sphere spherepipe.Base, c spherepipe.Corner, axis r3.Vec, seam int, slack float64) (float64, bool) {
	pole, bound := c.Pole()
	band := proofbound.AbsSumUpper(bound, proofbound.ProductUpper(4, slack))
	if !(pole.Sub(sphere.Centre).Len()-sphere.Radius > band) {
		return 0, false
	}
	n, ok0 := c.Normal.Normalize()
	g, ok1 := c.Out[seam].Normalize()
	other, ok2 := c.Out[1-seam].Normalize()
	u, ok3 := g.Cross(n).Normalize()
	a, ok4 := axis.Normalize()
	if !ok0 || !ok1 || !ok2 || !ok3 || !ok4 {
		return 0, false
	}
	du := u.Dot(other)
	if !(math.Abs(du) > bridgeAngleTol) {
		return 0, false
	}
	if du > 0 {
		u = u.Scale(-1)
	}
	s := a.Dot(n.Cross(u))
	if !(math.Abs(s) > 0.5) {
		return 0, false
	}
	return math.Copysign(1, s), true
}

// ivecMid is the float midpoint of an interval vector.
func ivecMid(a ivec) r3.Vec {
	return r3.Vec{X: midpointOf(a[0]), Y: midpointOf(a[1]), Z: midpointOf(a[2])}
}

// seamGap is the round-off gap of the circle seam where the corner sphere meets the cylinder wall y: the stored gap for
// the corner's two walls Y_a and Y_b, circleSeam's own for any other cylinder (the corner sphere touches the chain's
// third cylinder on a circle too). ok is false when circleSeam does not prove the identity. scale is the held mesh's
// coordinate scale; y must be a cylinder wall.
func (b *bridgeCorner) seamGap(y *topo.Face, scale float64) (float64, bool) {
	for i, w := range b.walls {
		if w == y {
			return b.circleGap[i], true
		}
	}
	state, gap := circleSeam(b.cap, y, max(scale, junctionScale(b.cap, y)))
	return gap, state == clr.DegYes
}

// clearOfSeam reports whether canal member o stays clear of the corner sphere over [u0, u1] by Member.ClearOfSeam,
// with seamGap of its cylinder wall. Any member that is no cylinder wall, the bridged members' flats included,
// returns false.
func (b *bridgeCorner) clearOfSeam(o chainMember, scale float64, u0, u1 intervaljet.Interval) bool {
	if o.spec.Kind != spherepipe.CylinderWall {
		return false
	}
	gap, ok := b.seamGap(o.wall, scale)
	return ok && o.pipe.ClearOfSeam(b.corner.Centre, b.corner.Radius, gap, u0, u1)
}

// checkBridges runs D1.5 and D1.6 for every bridged corner of a planned chain: per corner, ClearOf for every member
// over its station range, or ClearOfSeam where ClearOf fails, for a canal member whose cylinder wall meets the corner
// sphere on a proven circle seam (the corner's two walls with their stored gaps, any other cylinder with
// circleSeam's) (row 33), then CapBuried (row 31 when decided not buried, row 34 when undecided). It returns nil at once for a
// chain with no bridged member.
func checkBridges(ctx context.Context, ch sphereChain, rho float64) error {
	for _, m := range ch.members {
		b := m.bridge
		if b == nil {
			continue
		}
		pole, _ := b.corner.Pole()
		for j, o := range ch.members {
			u0, u1 := ch.memberRange(j)
			if !o.pipe.ClearOf(b.corner.Centre, b.corner.Radius, u0, u1) && !b.clearOfSeam(o, ch.scale, u0, u1) {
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

// anchorEdgeParam encloses member k's station parameter at junction jk's base anchor V: Param of V's float image
// widened by the angle V's error can turn about the member's axis (turnedParam). At a bridged corner's junction the
// seam anchor is the pole, so edgeParam's own root nearest it is not V; at a K member's junction V is the edge vertex
// E_J itself, on a circle seam that edgeParam's line roots do not read. A canal member turns about its cylinder's axis;
// a K member, a ring member on the base and the corner sphere, about the axis through S toward C2. A bridged member's
// own base piece reads no edge parameter, and a plane member has no anchor.
func (r *chainRewrite) anchorEdgeParam(k, jk int) (intervaljet.Interval, bool) {
	seam := r.ch.seams[jk]
	m := r.ch.members[k]
	var point, dir r3.Vec
	switch m.spec.Kind {
	case spherepipe.CylinderWall:
		point, dir = m.spec.Point, m.spec.Dir
	case spherepipe.SphereWall:
		point, dir = r.ch.sphere.Centre, m.spec.Point.Sub(r.ch.sphere.Centre)
	default:
		return intervaljet.Interval{}, false
	}
	axis, ok := ivecOf(dir).unit()
	if !ok {
		return intervaljet.Interval{}, false
	}
	return turnedParam(m.pipe, seam.baseAt, point, axis, seam.baseWiden)
}

// canalAnchorsOrdered checks D3's last condition for canal member k with a bridged junction: the parameters of V at
// its bridged ends lie strictly inside the member's station range and in station order. bridgeJunction checked the
// end beside its own junction; this checks the other ends, which are not built when the junction is read. It only
// refuses. When it does it returns the pole of the corner whose V fails, for D5 row 12's text.
func (ch sphereChain) canalAnchorsOrdered(k int) (r3.Vec, bool) {
	n := len(ch.members)
	m := ch.members[k]
	// An open chain has one seam fewer than members and no bridge (readBridges refuses one as row 28).
	if !ch.closed || m.bridge != nil {
		return r3.Vec{}, true
	}
	jPrev, jNext := (k+n-1)%n, k
	startBridge, endBridge := ch.seams[jPrev].bridge, ch.seams[jNext].bridge
	if !startBridge && !endBridge {
		return r3.Vec{}, true
	}
	pole := func(member int) r3.Vec {
		p, _ := ch.members[member].bridge.corner.Pole()
		return p
	}
	where := pole((k + n - 1) % n)
	if !startBridge {
		where = pole((k + 1) % n)
	}
	axis, ok := ivecOf(m.spec.Dir).unit()
	if !ok || m.spec.Kind != spherepipe.CylinderWall {
		return where, false
	}
	u0, u1 := ch.memberRange(k)
	param := func(jk int) (intervaljet.Interval, bool) {
		seam := ch.seams[jk]
		return turnedParam(m.pipe, seam.baseAt, m.spec.Point, axis, seam.baseWiden)
	}
	var lo, hi intervaljet.Interval
	if startBridge {
		if lo, ok = param(jPrev); !ok || !(u0.Hi < lo.Lo) || !(lo.Hi < u1.Lo) {
			return pole((k + n - 1) % n), false
		}
	}
	if endBridge {
		if hi, ok = param(jNext); !ok || !(u0.Hi < hi.Lo) || !(hi.Hi < u1.Lo) {
			return pole((k + 1) % n), false
		}
	}
	return where, !startBridge || !endBridge || lo.Hi < hi.Lo
}

// bridgeBoundary is the old boundary of bridged member k (D4.2): its sphere-sphere edge, the circle on the base and
// the corner sphere from V_a to V_b, over the member's row-0 station range. It has no wall piece: the flat corner
// takes a closed form (cornerAreas).
func (r *chainRewrite) bridgeBoundary(k int) (oldBoundary, error) {
	ch := r.ch
	n := len(ch.members)
	m := ch.members[k]
	sa, sb := ch.seams[(k+n-1)%n], ch.seams[k]
	b0, b1 := r.strips[k].rangeAt(0)
	curve, ok := ch.sphere.SmallCircle(m.bridge.corner.Centre, m.bridge.corner.Radius, sa.baseAt, sb.baseAt,
		max(sa.baseWiden, sb.baseWiden), b0, b1)
	if !ok {
		return oldBoundary{}, errWindow(r.faceIndex[m.wall])
	}
	return oldBoundary{base: curve}, nil
}

// canalWallPieces is canal member k's wall pieces when a junction of its is a bridge (D4.2), in station order: the
// seam arc on the corner sphere's circle from the junction's row-m parameter w0 to V's, the member's edge between its
// base anchors eu with identity parameters at a bridged end, and the next corner's seam arc to w1. ok is false when
// neither junction is a bridge.
func (r *chainRewrite) canalWallPieces(k int, eu [2]intervaljet.Interval, w0, w1 intervaljet.Interval) ([]wallPiece, bool) {
	ch := r.ch
	n := len(ch.members)
	jPrev, jNext := (k+n-1)%n, k
	startBridge, endBridge := ch.seams[jPrev].bridge, ch.seams[jNext].bridge
	if !startBridge && !endBridge {
		return nil, false
	}
	m := ch.members[k]
	var pieces []wallPiece
	a0, a1 := w0, w1
	if startBridge {
		pieces = append(pieces, wallPiece{curve: m.pipe.WallCircle(ch.members[jPrev].bridge.corner.Centre), u0: w0, u1: eu[0]})
		a0 = eu[0]
	}
	if endBridge {
		a1 = eu[1]
	}
	pieces = append(pieces, wallPiece{curve: m.pipe.Edge(eu[0], eu[1], a0, a1), u0: a0, u1: a1})
	if endBridge {
		pieces = append(pieces, wallPiece{curve: m.pipe.WallCircle(ch.members[(k+1)%n].bridge.corner.Centre), u0: eu[1],
			u1: w1})
	}
	return pieces, true
}

// cornerAreas encloses the areas bridged member k's rewrite removes beyond its base patch (D4.6), as the cap's lower
// and upper ends, then the flat corner's: the cap's by Gauss-Bonnet between its base vertices V_a and V_b, the flat
// corner's the polygon pole, W_Ja, T2 arc, W_Jb.
// The flat corner reads the strip's own junction vertices, whose exactBound is their distance from the exact W_J,
// and the pole's float image, so its widening is the largest of their bounds.
func (r *chainRewrite) cornerAreas(ctx context.Context, k int) ([4]float64, error) {
	ch := r.ch
	n := len(ch.members)
	m := ch.members[k]
	b := m.bridge
	sa, sb := ch.seams[(k+n-1)%n], ch.seams[k]
	capLo, capHi, ok := b.corner.CapArea(ch.sphere, sa.baseAt, sb.baseAt, max(sa.baseWiden, sb.baseWiden))
	if !ok {
		return [4]float64{}, bandRefusal(ctx, r.faceIndex[b.cap])
	}
	pole, poleBound := b.corner.Pole()
	s := r.strips[k]
	mr := len(r.rows) - 1
	wa, wb := s.grid[0][mr], s.grid[len(s.grid)-1][mr]
	widen := max(poleBound, r.exactBound[wa], r.exactBound[wb])
	flatLo, flatHi, ok := m.pipe.FlatCorner(pole, r.verts[wa], r.verts[wb], widen)
	if !ok {
		return [4]float64{}, bandRefusal(ctx, r.faceIndex[m.wall])
	}
	return [4]float64{capLo, capHi, flatLo, flatHi}, nil
}

// deleteCaps appends every facet of each bridged corner's cap face to r.removed, each facet once (D4.4). The cap's
// vertices drop in compact unless a kept facet uses them.
func (r *chainRewrite) deleteCaps() {
	for _, m := range r.ch.members {
		if m.bridge != nil {
			r.removed = append(r.removed, facetsOfFace(r.fp.FaceOf, r.faceIndex[m.bridge.cap])...)
		}
	}
}

// rebuildFlat triangulates bridged member k's flat again from its loops (D4.4): the held run from Q_J along seam a to
// P and along seam b to Q_J′ gives way to Q_J, W_J, the member's row-m vertices, W_J′ and Q_J′, the same sequence
// rebuildPlane gives. The flat's other loops are kept.
func (r *chainRewrite) rebuildFlat(plan *chainWindows, k int) error {
	ch := r.ch
	n := len(ch.members)
	mr := len(r.rows) - 1
	m := ch.members[k]
	g, ok := retainedPlane(m.wall)
	if !ok {
		return fmt.Errorf("%w: the sphere chain's plane wall changed kind", decaderr.ErrUnsupported)
	}
	fl, err := r.faceLoops(r.faceIndex[m.wall], &g)
	if err != nil {
		return err
	}
	jPrev, jNext := (k+n-1)%n, k
	s := r.strips[k]
	seq := []int{plan.corners[jPrev]}
	for i := range s.grid {
		seq = append(seq, s.grid[i][mr])
	}
	seq = append(seq, plan.corners[jNext])
	loops, err := r.cutFlatCorner(fl, m.bridge.pole, [2]chainSeam{ch.seams[jPrev], ch.seams[jNext]}, seq)
	if err != nil {
		return err
	}
	if err := r.retriangulate(g.n, loops, fl.group); err != nil {
		return err
	}
	r.removed = append(r.removed, fl.facets...)
	return nil
}

// cutFlatCorner returns fl's loops with the held run through the pole replaced by seq, which runs from the corner of
// seams[0] to the corner of seams[1] (D4.4). It reads r.verts, r.beta and r.slack only.
//
// The run is not between two held vertices, so neither locateBy nor replaceRun serves: both start and end at one
// vertex. Leaving P in each direction of the loop, the seam whose line holds the first vertex after P is the one
// walked there, and each seam takes exactly one direction. With dir = (Q_J − P)/|Q_J − P| and reach = |Q_J − P|, the
// last walked vertex must satisfy (v − P)·dir > reach + β(v) + slack, else errReach; a vertex within clipTol of reach
// asks for another window, and those before it drop. P and both dropped runs must be one contiguous run of the loop,
// which spliceRun replaces by seq, reversed unless seam 0 is the one walked backward.
func (r *chainRewrite) cutFlatCorner(fl faceLoops, pole int, seams [2]chainSeam, seq []int) ([][]int, error) {
	li, ok := fl.loopWith(pole)
	if !ok || len(seq) < 2 {
		return nil, errReach()
	}
	loop := fl.loops[li]
	n := len(loop)
	i0 := indexIn(loop, pole)
	onSeam := func(i int) func(int) bool {
		return func(v int) bool {
			return distToLine(r.verts[v], seams[i].g0, seams[i].dir) <= proofbound.AbsSumUpper(r.beta[v], r.slack)
		}
	}
	corner := [2]int{seq[0], seq[len(seq)-1]}
	p := r.verts[pole]
	var stepOf [2]int
	var dropped [2][]int
	for _, step := range []int{1, -1} {
		first := loop[((i0+step)%n+n)%n]
		which := -1
		for i := range 2 {
			if !onSeam(i)(first) {
				continue
			}
			if which >= 0 {
				return nil, errReach()
			}
			which = i
		}
		if which < 0 || stepOf[which] != 0 {
			return nil, errReach()
		}
		stepOf[which] = step
		chain := walk(loop, i0, step, onSeam(which))
		dir := r.verts[corner[which]].Sub(p)
		reach := dir.Len()
		if !(reach > 0) {
			return nil, errReach()
		}
		dir = dir.Scale(1 / reach)
		last := chain[len(chain)-1]
		if !(r.verts[last].Sub(p).Dot(dir) > reach+proofbound.AbsSumUpper(r.beta[last], r.slack)) {
			return nil, errReach()
		}
		for _, v := range chain {
			a := r.verts[v].Sub(p).Dot(dir)
			if math.Abs(a-reach) <= clipTol {
				return nil, errWindowMoves
			}
			if a < reach {
				dropped[which] = append(dropped[which], v)
			}
		}
	}
	set := map[int]bool{pole: true}
	for _, vs := range dropped {
		for _, v := range vs {
			set[v] = true
		}
	}
	repl := slices.Clone(seq)
	if stepOf[0] != -1 {
		slices.Reverse(repl)
	}
	loops := slices.Clone(fl.loops)
	if err := spliceRun(loops, set, repl); err != nil {
		return nil, err
	}
	return loops, nil
}

// bridgeBox is the reach box of bridged corner b (D4.5): the hull of every vertex of every facet of b.cap, the list
// deleteCaps removes, and of the points exact, grown by the largest bound of those facet vertices plus slack. Every
// point of the true cap lies within its facet's bound of a held cap facet, which lies in the hull of its vertices.
func (r *chainRewrite) bridgeBox(b *bridgeCorner, exact []r3.Vec) facetBox {
	var pts []r3.Vec
	bound := 0.0
	for _, t := range facetsOfFace(r.fp.FaceOf, r.faceIndex[b.cap]) {
		for _, v := range r.fp.Tris[t] {
			pts = append(pts, r.verts[v])
			bound = max(bound, r.beta[v])
		}
	}
	pts = append(pts, exact...)
	if len(pts) == 0 {
		return facetBox{}
	}
	box := facetBox{lo: pts[0], hi: pts[0]}
	for _, p := range pts[1:] {
		box = box.join(facetBox{lo: p, hi: p})
	}
	g := proofbound.AbsSumUpper(bound, r.slack)
	pad := r3.Vec{X: g, Y: g, Z: g}
	return facetBox{lo: box.lo.Sub(pad), hi: box.hi.Add(pad)}
}

// bridgeBoxes is the bridge box of every bridged member, from the float images of the corner's pole, its two base
// anchors and its two junctions' wall contacts (D4.5).
func (r *chainRewrite) bridgeBoxes() []facetBox {
	ch := r.ch
	n := len(ch.members)
	var out []facetBox
	for k, m := range ch.members {
		b := m.bridge
		if b == nil {
			continue
		}
		jPrev, jNext := (k+n-1)%n, k
		pole, _ := b.corner.Pole()
		exact := []r3.Vec{pole, ch.seams[jPrev].baseAt, ch.seams[jNext].baseAt, ch.joins[jPrev].Wall, ch.joins[jNext].Wall}
		out = append(out, r.bridgeBox(b, exact))
	}
	return out
}

// capFaces holds the face index of every bridged corner's cap: the reach check exempts their facets, which the
// rewrite deletes, and the bridge boxes hold them.
func (r *chainRewrite) capFaces() map[int]bool {
	out := map[int]bool{}
	for _, m := range r.ch.members {
		if m.bridge != nil {
			out[r.faceIndex[m.bridge.cap]] = true
		}
	}
	return out
}
