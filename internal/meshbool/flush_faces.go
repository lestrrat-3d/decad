package meshbool

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/flushface"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// This file decides flush pairs (agent-docs/flush-contact-design.md §4.1–§4.5): two planar carrier faces of the two
// operands in one exact plane whose held outlines keep their arrangement under every move their vertex bounds allow.

// sqrt3Up is the float just above √3: the largest factor by which dropping the normal's largest axis shrinks a
// distance in the plane.
const sqrt3Up = 1.7320508075688776

// FlushFaces decides, once per face pair, whether two faces of the two operands of one attempt are a flush pair. Both
// prepared operands of an unshifted, unfixed live attempt share one value (AttachFlushFaces); the mesh pass reads it
// through flushPair and pairExact. It is read from the pair pass's serial consumer only.
type FlushFaces struct {
	ops    [2]*flushOperand
	budget *proofbound.WorkBudget
	// memo holds each decided pair's verdict, keyed by the global source ids of the first and the second operand's face.
	memo map[[2]int]pairVerdict
	// sides holds each operand's cap sides (AttachCapSides), sepMemo each decided separated pair keyed as memo is, and
	// inside whether an operand's held mesh lies in the half-space of one of its sides, keyed by operand and side index
	// (agent-docs/coplanar-contact-design.md §19).
	sides   [2][]CapSide
	sepMemo map[[2]int]separation
	inside  map[[2]int]bool
	// plane is the first operand's cap side of the separated cap pair SeparatedOperands found, nil until it finds one,
	// and planeReach that pair's reach.
	plane      *CapSide
	planeReach float64
	// planeLocal reports that one of the pair's sides was read from the faces near the other operand (§20.2).
	planeLocal  bool
	wallPair    bool
	carrierPair bool
	circleWall  *CircleWallTrial
	// union is set for a Union, the one operation that reads circle intervals on outline edges (flush §4.4.1).
	union bool
}

// pairVerdict is a face pair's admission: a flush verdict, or a separated cap pair (Separated, with Clear set too and
// Band the strip about the two outlines whose kept pieces take the pair's reach, §19.5).
type pairVerdict struct {
	flushface.Verdict
	Separated     bool
	StableOutline bool
	Band          *separatedBand
	// Charges holds the verdict's crossings of circle intervals with the carrier plane (flush §4.4.1), nil for a
	// face pair that needs none.
	Charges []*zoneCharge
}

// flushOperand is one operand's lazily read faces.
type flushOperand struct {
	bm *BoolMesh
	m  *topo.Mesh
	// planar reports whether a source face's true face is provably a plane (design Assumptions).
	planar func(*topo.Face) bool
	// analytic is set when the mesh publishes no per-vertex record, so its vertex bounds are faceted-vertex-bounds
	// §2.1's reading (design §4.3).
	analytic bool
	facetsOf map[int][]int
	faces    map[int]*flushFace
	// planes caches each face's record plane for carrierFacet.
	planes map[*topo.Face]*exactPlane
	// srcByFace maps a source face to its source id, filled on first use (srcOf).
	srcByFace map[*topo.Face]int
	// circles is set when the operation reads circle intervals (FlushFaces.union).
	circles bool
	// keptOutline holds the faces whose outline vertices read as an analytic operand's (CapSide.KeptOutline).
	keptOutline map[*topo.Face]struct{}
	// around lists the facets at each vertex for flatRing.
	around vertexFacets
}

// flushFace is one source face's reading. head fills src, facets, first and planar; the carrier and outline reads
// follow on demand.
type flushFace struct {
	src    int
	facets []int
	first  int
	planar bool
	// source is the face's record, nil when the mesh names none.
	source      *topo.Face
	carrierRead bool
	carrier     bool
	outlineRead bool
	outline     flushface.Outline
}

// AttachFlushFaces attaches one flush-pair memo to both prepared operands of an unshifted, unfixed live attempt. ma and
// mb are the tessellations bmA and bmB were prepared from; planarA and planarB report whether a source face of each is
// planar (agent-docs/flush-contact-design.md Assumptions). op is the operation: only a Union reads circle intervals.
// budget is charged once per facet read, exact sign, and box or crossing test.
func AttachFlushFaces(ma, mb *topo.Mesh, bmA, bmB *BoolMesh, planarA, planarB func(*topo.Face) bool,
	op OperationKind, budget *proofbound.WorkBudget) {
	ff := &FlushFaces{budget: budget, memo: map[[2]int]pairVerdict{}, union: op == OpUnion}
	ff.ops[0] = newFlushOperand(ma, bmA, planarA)
	ff.ops[1] = newFlushOperand(mb, bmB, planarB)
	ff.ops[0].circles, ff.ops[1].circles = ff.union, ff.union
	bmA.Flush, bmB.Flush = ff, ff
}

// SharedCarrierPlane reports whether two carrier faces shared an exact plane
// during the flush check, even if their outline arrangement was undecided.
func (ff *FlushFaces) SharedCarrierPlane() bool { return ff != nil && ff.carrierPair }

func newFlushOperand(m *topo.Mesh, bm *BoolMesh, planar func(*topo.Face) bool) *flushOperand {
	op := &flushOperand{bm: bm, m: m, planar: planar, analytic: m.VertexBound == nil,
		facetsOf: map[int][]int{}, faces: map[int]*flushFace{}, planes: map[*topo.Face]*exactPlane{}}
	for t, s := range bm.Src {
		op.facetsOf[s] = append(op.facetsOf[s], t)
	}
	return op
}

// flushVerdict is the admission of the faces of facet i of mx and facet j of my, which belong to different operands:
// a flush pair or a separated cap pair. A pair the operands share no memo for is neither.
func flushVerdict(mx, my *BoolMesh, i, j int) (pairVerdict, error) {
	ff := mx.Flush
	if ff == nil || my.Flush != ff || mx == my {
		return pairVerdict{}, nil
	}
	if ff.transverseSeam(mx, i, my, j) {
		verdict := flushface.Verdict{Clear: true, Cross: ff.planeReach}
		return pairVerdict{Verdict: verdict}, nil
	}
	return ff.pair(mx, i, my, j)
}

// transverseSeam reads coplanar facets leaving a certified separation plane.
// Their intersection has zero area: each facet meets the plane in at most
// one edge, and the two certified solids can meet only in the plane.
func (ff *FlushFaces) transverseSeam(mx *BoolMesh, i int, my *BoolMesh, j int) bool {
	if !ff.wallPair {
		return false
	}
	leaves := func(m *BoolMesh, t, sense int) bool {
		strict, on := false, false
		for _, vertex := range m.Tris[t] {
			sign := sense * sideOf(*ff.plane, m.Verts[vertex])
			if sign > 0 {
				return false
			}
			strict = strict || sign < 0
			on = on || sign == 0
		}
		return strict && on
	}
	sense := 1
	if mx != ff.ops[0].bm {
		sense = -1
	}
	return leaves(mx, i, sense) && leaves(my, j, -sense)
}

// flushPair reports whether facet i of mx and facet j of my lie on a flush pair of faces or a separated cap pair.
func flushPair(mx, my *BoolMesh, i, j int) (bool, error) {
	v, err := flushVerdict(mx, my, i, j)
	return v.Clear, err
}

// pairExact is the coplanar admission of facet i of ma and facet j of mb: both facets exact, or a flush pair
// (agent-docs/flush-contact-design.md §4.5).
func pairExact(ma, mb *BoolMesh, i, j int) (bool, error) {
	if ma.isExact(i) && mb.isExact(j) {
		return true, nil
	}
	return flushPair(ma, mb, i, j)
}

func (ff *FlushFaces) pair(mx *BoolMesh, i int, my *BoolMesh, j int) (pairVerdict, error) {
	var x, y int
	switch {
	case ff.ops[0].bm == mx && ff.ops[1].bm == my:
		x, y = i, j
	case ff.ops[0].bm == my && ff.ops[1].bm == mx:
		x, y = j, i
	default:
		return pairVerdict{}, nil
	}
	o0, o1 := ff.ops[0], ff.ops[1]
	key := [2]int{o0.bm.Src[x], o1.bm.Src[y]}
	if v, ok := ff.memo[key]; ok {
		return v, nil
	}
	fv, err := ff.decide(o0, key[0], o1, key[1])
	if err != nil {
		return pairVerdict{}, err
	}
	v := pairVerdict{Verdict: fv, StableOutline: fv.Clear && len(fv.Zones) == 0}
	if fv.Clear && len(fv.Zones) > 0 {
		v.Charges = zoneCharges([2]*flushOperand{o0, o1}, key, fv.Zones)
	}
	if !fv.Clear {
		// Outlines that need not keep their arrangement, such as two caps on one circle, are still admitted when the
		// operands lie on opposite sides of the faces' plane (agent-docs/coplanar-contact-design.md §19).
		sep, err := ff.separatedPair(key[0], key[1])
		if err != nil {
			return pairVerdict{}, err
		}
		if sep.ok {
			v = pairVerdict{Clear: true, Separated: true, Band: sep.band}
		}
	}
	if !v.Clear && ff.circleWall != nil {
		circle, err := ff.decideCircleWall(key)
		if err != nil {
			return pairVerdict{}, err
		}
		v.Verdict = circle
	}
	ff.memo[key] = v
	return v, nil
}

// decide reads faces sx of ox and sy of oy and decides whether they are a flush pair: both planar carrier faces, in
// one exact plane, with outlines that keep their arrangement (flushface.Clear).
func (ff *FlushFaces) decide(ox *flushOperand, sx int, oy *flushOperand, sy int) (flushface.Verdict, error) {
	fx, fy := ox.head(sx), oy.head(sy)
	if fx == nil || fy == nil || !fx.planar || !fy.planar {
		return flushface.Verdict{}, nil
	}
	// The cheap check first: the first facets share a plane (§4.5).
	pl := newFacetPlane(ox.bm, fx.first)
	for _, v := range oy.bm.Tris[fy.first] {
		if err := ff.budget.Step(); err != nil {
			return flushface.Verdict{}, err
		}
		if pl.side(oy.bm, v) != 0 {
			return flushface.Verdict{}, nil
		}
	}
	// A Union of two faces that point the same way also reads an untagged revolve face's plane from its record.
	joined := ff.union && sameFacing(ox.bm, fx.first, oy.bm, fy.first)
	for _, f := range [2]struct {
		op   *flushOperand
		face *flushFace
	}{{ox, fx}, {oy, fy}} {
		carrier, err := f.op.carrierOf(ff.budget, f.face)
		if err != nil {
			return flushface.Verdict{}, err
		}
		if !carrier && joined {
			carrier, err = f.op.onDenotedPlane(ff.budget, f.face)
		}
		if err != nil || !carrier {
			return flushface.Verdict{}, err
		}
	}
	ff.carrierPair = true
	for _, f := range [2]struct {
		op   *flushOperand
		face *flushFace
	}{{ox, fx}, {oy, fy}} {
		if err := f.op.readOutline(ff.budget, f.face); err != nil {
			return flushface.Verdict{}, err
		}
	}
	ax, ay := fx.outline, fy.outline
	if !joined {
		ax, ay = withoutCircles(ax), withoutCircles(ay)
	}
	return flushface.Clear(ff.budget, ax, ay)
}

// sameFacing reports whether the outward normals of facet i of mx and facet j of my, which lie in one plane, point
// the same way: the sign of their exact dot product.
func sameFacing(mx *BoolMesh, i int, my *BoolMesh, j int) bool {
	return ratDot(facetNormal(mx, i), facetNormal(my, j)).Sign() > 0
}

// facetNormal is the exact cross product of facet t's edges, along its outward normal.
func facetNormal(bm *BoolMesh, t int) [3]*big.Rat {
	tri := bm.Tris[t]
	o := ratVec(bm.Verts[tri[0]])
	return ratCross(ratSub(ratVec(bm.Verts[tri[1]]), o), ratSub(ratVec(bm.Verts[tri[2]]), o))
}

// withoutCircles is o with no edge stating a circle, so only today's rule reads it.
func withoutCircles(o flushface.Outline) flushface.Outline {
	for _, e := range o.Edges {
		if e.Circle == nil {
			continue
		}
		edges := make([]flushface.Edge, len(o.Edges))
		for k, e := range o.Edges {
			e.Circle = nil
			edges[k] = e
		}
		return flushface.Outline{Edges: edges, Axis: o.Axis}
	}
	return o
}

// head returns face s's cheap reading, or nil when the operand holds no facet of it.
func (op *flushOperand) head(s int) *flushFace {
	if f, ok := op.faces[s]; ok {
		return f
	}
	facets := op.facetsOf[s]
	if len(facets) == 0 {
		return nil
	}
	f := &flushFace{src: s, facets: facets, first: facets[0]}
	if t := f.first; t < len(op.m.Source) && op.m.Source[t] != nil {
		f.source = op.m.Source[t]
		f.planar = op.planar(f.source)
	}
	op.faces[s] = f
	return f
}

// carrierOf reports whether f is a carrier face: planar, every facet carrier-exact, every corner in the first facet's
// plane (§4.1). It reads the face once.
func (op *flushOperand) carrierOf(budget *proofbound.WorkBudget, f *flushFace) (bool, error) {
	if f.carrierRead {
		return f.carrier, nil
	}
	carrier := false
	if f.planar {
		var err error
		carrier, err = op.bm.carrierFaceBy(f.facets, func(t int) bool {
			return op.bm.carrierFacet(op.m, t, nil, op.planes)
		}, budget.Step)
		if err != nil {
			return false, err
		}
	}
	// A face that carries a CapRecord lies in the plane the record denotes, which its float tag only approximates
	// where the level rounds: every corner must lie in that exact plane (agent-docs/flush-contact-design.md §4.1).
	if carrier && f.source.CapRecord != nil {
		var err error
		carrier, err = op.onCapRecord(budget, f)
		if err != nil {
			return false, err
		}
	}
	f.carrierRead, f.carrier = true, carrier
	return carrier, nil
}

// onCapRecord reports whether every corner of face f lies exactly in the plane its CapRecord denotes (capRecordPlane).
// It charges one step per distinct corner.
func (op *flushOperand) onCapRecord(budget *proofbound.WorkBudget, f *flushFace) (bool, error) {
	pl := capRecordPlane(f.source)
	if pl == nil {
		return false, nil
	}
	tested := make(map[int]struct{}, len(f.facets)+2)
	for _, t := range f.facets {
		for _, v := range op.bm.Tris[t] {
			if _, done := tested[v]; done {
				continue
			}
			tested[v] = struct{}{}
			if err := budget.Step(); err != nil {
				return false, err
			}
			if !pl.holds(op.bm.Verts[v]) {
				return false, nil
			}
		}
	}
	return true, nil
}

// onDenotedPlane reports whether f is a Plane face whose revolve record names one exact plane
// (agent-docs/coplanar-contact-design.md §17.1) that every facet lies in exactly. It charges one step per facet.
func (op *flushOperand) onDenotedPlane(budget *proofbound.WorkBudget, f *flushFace) (bool, error) {
	if !f.planar || f.source.Denoted == nil {
		return false, nil
	}
	if _, plane := f.source.Surface.(surfacegeom.Plane); !plane {
		return false, nil
	}
	pl := denotedPlane(f.source.Denoted)
	if pl == nil {
		return false, nil
	}
	for _, t := range f.facets {
		if err := budget.Step(); err != nil {
			return false, err
		}
		tri := op.bm.Tris[t]
		if op.m.Source[t] != f.source || !pl.holds(op.bm.Verts[tri[0]], op.bm.Verts[tri[1]], op.bm.Verts[tri[2]]) {
			return false, nil
		}
	}
	return true, nil
}

// capRecordPlane is the exact plane face's CapRecord denotes, {B(O + u·U + v·V + z·N) + t} with B and t the linear
// part and translation of its Xform, every held value read as an exact rational: z is the denoted level ZDenoted where
// the producer records one, and otherwise the held level Z when the face states a zero axial displacement. It is nil
// for a face with no record, a displaced face with no denoted level, a non-finite value, or a zero normal (B·U)×(B·V).
func capRecordPlane(face *topo.Face) *exactPlane {
	rec := face.CapRecord
	if rec == nil {
		return nil
	}
	z := rec.ZDenoted
	if z == nil {
		if !face.HasAxialDelta || face.AxialDelta != 0 {
			return nil
		}
		if z = proof.FloatRat(rec.Z); z == nil {
			return nil
		}
	}
	b := rec.Xform.Basis()
	var vecs [8][3]*big.Rat
	for i, v := range []r3.Vec{rec.Frame.U(), rec.Frame.V(), rec.Frame.N(), rec.Frame.Origin(), b.EX, b.EY, b.EZ,
		rec.Xform.Translation()} {
		for k, c := range [3]float64{v.X, v.Y, v.Z} {
			if vecs[i][k] = proof.FloatRat(c); vecs[i][k] == nil {
				return nil
			}
		}
	}
	apply := func(a [3]*big.Rat) [3]*big.Rat {
		var out [3]*big.Rat
		for k := range out {
			out[k] = new(big.Rat)
			for j := range 3 {
				out[k].Add(out[k], new(big.Rat).Mul(vecs[4+j][k], a[j]))
			}
		}
		return out
	}
	n := ratCross(apply(vecs[0]), apply(vecs[1]))
	if n[0].Sign() == 0 && n[1].Sign() == 0 && n[2].Sign() == 0 {
		return nil
	}
	var local [3]*big.Rat
	for k := range local {
		local[k] = new(big.Rat).Add(vecs[3][k], new(big.Rat).Mul(z, vecs[2][k]))
	}
	o := apply(local)
	for k := range o {
		o[k].Add(o[k], vecs[7][k])
	}
	return &exactPlane{o: o, n: n}
}

// outlineEdge is one held outline edge (a, b) of a face, walked in its facet's order, and the neighbour face g its
// twin facet belongs to.
type outlineEdge struct {
	a, b     int
	g        int
	line     bool
	straight bool
	monotone r3.Vec
	ruling   r3.Vec
	circle   *flushface.Circle
}

// readOutline reads carrier face f's outline (§4.3): its edges, which are straight and which line edges, and each
// outline vertex's radius ρ.
func (op *flushOperand) readOutline(budget *proofbound.WorkBudget, f *flushFace) error {
	if f.outlineRead {
		return nil
	}
	bm := op.bm
	edges, err := op.heldOutline(budget, f)
	if err != nil {
		return err
	}
	pl := newFacetPlane(bm, f.first)
	n, _ := bm.Norms[f.first].Vec().Normalize()
	axis := dropAxis(n)
	// Each neighbour's relation to f's plane is read once.
	type neighbour struct {
		straight, off bool
		plane         facetPlane
		monotone      r3.Vec
		ruling        r3.Vec
		circle        *flushface.Circle
	}
	seen := map[int]neighbour{}
	var normal [3]*big.Rat
	for e := range edges {
		g := edges[e].g
		nb, ok := seen[g]
		if !ok {
			var err error
			nb.straight, nb.off, err = op.neighbourOf(budget, f, pl, n, g)
			if err != nil {
				return err
			}
			if nb.off {
				nb.plane = newFacetPlane(bm, op.faces[g].first)
			}
			if gf := op.head(g); !nb.straight && gf != nil {
				// A cylinder neighbour whose rulings run exactly along f's plane meets it on one ruling
				// (agent-docs/flush-contact-design.md §4.9).
				if axis, ok := rulingAxis(gf.source); ok {
					if normal[0] == nil {
						normal = planeNormal(pl)
					}
					nb.straight = ratDot(normal, axis).Sign() == 0
					if nb.straight {
						nb.ruling, _ = ratVecFloat(axis)
					}
				}
				if !nb.straight {
					nb.monotone, _ = monotoneAxis(gf.source)
				}
			}
			if op.circles {
				nb.circle = op.rimCircle(f, op.faces[g])
			}
			seen[g] = nb
		}
		a, b := edges[e].a, edges[e].b
		edges[e].monotone, edges[e].ruling = nb.monotone, nb.ruling
		edges[e].straight = nb.straight
		edges[e].circle = nb.circle
		edges[e].line = bm.VertexBound[a] == 0 && bm.VertexBound[b] == 0
		if !edges[e].line && nb.off {
			if _, err := budget.StepN(2); err != nil {
				return err
			}
			edges[e].line = nb.plane.side(bm, a) == 0 && nb.plane.side(bm, b) == 0
		}
	}
	incident := map[int][]int{}
	for e, oe := range edges {
		incident[oe.a] = append(incident[oe.a], e)
		incident[oe.b] = append(incident[oe.b], e)
	}
	_, kept := op.keptOutline[f.source]
	rho := make(map[int]float64, len(incident))
	for v, at := range incident {
		if err := budget.Step(); err != nil {
			return err
		}
		rho[v] = op.radius(f, v, at, edges, axis, kept)
	}
	out := flushface.Outline{Axis: axis, Edges: make([]flushface.Edge, len(edges))}
	for e, oe := range edges {
		out.Edges[e] = flushface.Edge{A: bm.Verts[oe.a], B: bm.Verts[oe.b], RA: rho[oe.a], RB: rho[oe.b],
			Line: oe.line, Straight: oe.straight, Monotone: oe.monotone,
			Ruling: oe.ruling, W: max(bm.VertexBound[oe.a], bm.VertexBound[oe.b]), Circle: oe.circle}
	}
	f.outline, f.outlineRead = out, true
	return nil
}

// heldOutline returns face f's held outline edges: each facet edge whose twin belongs to another face, walked in its
// facet's order.
func (op *flushOperand) heldOutline(budget *proofbound.WorkBudget, f *flushFace) ([]outlineEdge, error) {
	bm := op.bm
	var edges []outlineEdge
	for _, t := range f.facets {
		for k := range 3 {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			twin, ok := bm.TwinFacet(t, k)
			if !ok {
				return nil, fmt.Errorf(`%w: a flush face's held edge has no twin facet`, decaderr.ErrBooleanFailed)
			}
			if g := bm.Src[twin]; g != f.src {
				edges = append(edges, outlineEdge{a: bm.Tris[t][k], b: bm.Tris[t][(k+1)%3], g: g})
			}
		}
	}
	return edges, nil
}

// neighbourOf reads neighbour face g of carrier face f, whose plane is pl with float unit normal n. straight reports
// that f and g are planar and g's true plane provably differs from f's: g is a carrier face with a corner of its first
// facet off pl (off), or g's Plane tag has a unit normal farther than its stated departure, padded, from both n and −n.
func (op *flushOperand) neighbourOf(budget *proofbound.WorkBudget, f *flushFace, pl facetPlane, n r3.Vec, g int) (bool, bool, error) {
	gf := op.head(g)
	if gf == nil || !f.planar || !gf.planar {
		return false, false, nil
	}
	carrier, err := op.carrierOf(budget, gf)
	if err != nil {
		return false, false, err
	}
	if carrier {
		for _, v := range op.bm.Tris[gf.first] {
			if err := budget.Step(); err != nil {
				return false, false, err
			}
			if pl.side(op.bm, v) != 0 {
				return true, true, nil
			}
		}
	}
	return tagLeavesPlane(gf.source, n), false, nil
}

// tagLeavesPlane reports whether face g's Plane tag proves g's true plane differs from a plane with float unit normal
// n: the tag's unit normal lies farther from both n and −n than NormalBound + TagDeparture, padded by a relative 1e-9
// and an absolute 1e-12 that cover the rounding of both float normals and of the distances.
func tagLeavesPlane(g *topo.Face, n r3.Vec) bool {
	if g == nil {
		return false
	}
	tag, ok := g.Surface.(surfacegeom.Plane)
	if !ok {
		return false
	}
	m, ok := tag.Frame.N().Normalize()
	if !ok {
		return false
	}
	departure := proofbound.AbsSumUpper(g.NormalBound, g.TagDeparture)
	if !(departure >= 0) || math.IsInf(departure, 0) {
		return false
	}
	pad := proofbound.AbsSumUpper(departure, proofbound.ProductUpper(departure, 1e-9), 1e-12)
	return m.Sub(n).Len() > pad && m.Add(n).Len() > pad
}

// radius is outline vertex v of face f's ρ (§4.3). at lists the outline edges that meet v. kept marks a face whose
// outline vertices read as an analytic operand's (CapSide.KeptOutline, agent-docs/coplanar-contact-design.md §20.1).
// A corner takes the smaller of §4.3's radius and seamRadius.
func (op *flushOperand) radius(f *flushFace, v int, at []int, edges []outlineEdge, axis int, kept bool) float64 {
	bm := op.bm
	beta := bm.VertexBound[v]
	if beta == 0 {
		return 0
	}
	if op.analytic || kept {
		return beta
	}
	if len(at) != 2 {
		return math.Inf(1)
	}
	e1, e2 := edges[at[0]], edges[at[1]]
	if e1.g == e2.g {
		return beta
	}
	width := func(e outlineEdge) float64 {
		if e.line {
			return 0
		}
		return max(bm.VertexBound[e.a], bm.VertexBound[e.b])
	}
	w := proofbound.AbsSumUpper(width(e1), width(e2))
	if w == 0 {
		return 0
	}
	weak := math.Inf(1)
	if sinLo := projectedSinLower(bm, e1, e2, axis); sinLo > 0 && !math.IsInf(sinLo, 0) {
		weak = proofbound.ProductUpper(proofbound.DivUpper(w, sinLo), sqrt3Up)
	}
	return min(weak, op.seamRadius(f, v, e1.g, e2.g))
}

// seamRadius bounds how far corner v of face f's outline lies from its true point, the true corner, from the seam
// between the two neighbour faces g1 and g2 that meet f at v (agent-docs/flush-contact-design.md §4.3): the held
// facet edges with a facet of g1 on one side and one of g2 on the other. The true seam lies within w, the largest
// bound of those edges' vertices, of the held seam, and ends at the true corner, which lies in f's plane. Every seam
// vertex but v lies farther than w from the plane, so the true corner lies within w of a point of a seam segment from
// v whose own distance from the plane is at most w: within w·(1 + |m − v|/h_m) of v, where m is that segment's other
// end and h_m its distance from the plane. It is +Inf when the seam does not give that reading.
func (op *flushOperand) seamRadius(f *flushFace, v, g1, g2 int) float64 {
	bm := op.bm
	tri := bm.Tris[f.first]
	o := ratVec(bm.Verts[tri[0]])
	n := ratCross(ratSub(ratVec(bm.Verts[tri[1]]), o), ratSub(ratVec(bm.Verts[tri[2]]), o))
	if ratIsZero(n) {
		return math.Inf(1)
	}
	at := func(p int) *big.Rat { return ratDot(n, ratSub(ratVec(bm.Verts[p]), o)) }
	if at(v).Sign() != 0 {
		return math.Inf(1)
	}
	var segs [][2]int
	w := 0.0
	for _, t := range op.facetsOf[g1] {
		for k := range 3 {
			twin, ok := bm.TwinFacet(t, k)
			if !ok || bm.Src[twin] != g2 {
				continue
			}
			a, b := bm.Tris[t][k], bm.Tris[t][(k+1)%3]
			segs = append(segs, [2]int{a, b})
			w = max(w, bm.VertexBound[a], bm.VertexBound[b])
		}
	}
	wUp := proofbound.AbsSumUpper(w, proofbound.ProductUpper(w, 1e-9))
	if len(segs) == 0 || proofbound.IsNonFinite(wUp) {
		return math.Inf(1)
	}
	norm := ratDot(n, n)
	wr := new(big.Rat).SetFloat64(wUp)
	beyond := new(big.Rat).Mul(new(big.Rat).Mul(wr, wr), norm)
	ratio, touches := 0.0, false
	for _, seg := range segs {
		for k, p := range seg {
			if p != v {
				s := at(p)
				if new(big.Rat).Mul(s, s).Cmp(beyond) <= 0 {
					return math.Inf(1)
				}
				continue
			}
			touches = true
			m := seg[1-k]
			h := at(m)
			if h.Sign() == 0 {
				return math.Inf(1)
			}
			d := ratSub(ratVec(bm.Verts[m]), ratVec(bm.Verts[v]))
			r2 := new(big.Rat).Quo(new(big.Rat).Mul(ratDot(d, d), norm), new(big.Rat).Mul(h, h))
			up, _ := r2.Float64()
			ratio = max(ratio, math.Nextafter(math.Sqrt(math.Nextafter(up, math.Inf(1))), math.Inf(1)))
		}
	}
	if !touches || proofbound.IsNonFinite(ratio) {
		return math.Inf(1)
	}
	return proofbound.ProductUpper(wUp, proofbound.AbsSumUpper(1, ratio))
}

// projectedSinLower is a lower bound of the sine of the angle between the two edges projected to the plane that drops
// axis: their exact projected cross product, rounded down, over the product of their rounded-up projected lengths,
// rounded down.
func projectedSinLower(bm *BoolMesh, e1, e2 outlineEdge, axis int) float64 {
	d1 := ratSub2(bm.Verts[e1.b], bm.Verts[e1.a], axis)
	d2 := ratSub2(bm.Verts[e2.b], bm.Verts[e2.a], axis)
	cr := new(big.Rat).Sub(new(big.Rat).Mul(d1[0], d2[1]), new(big.Rat).Mul(d1[1], d2[0]))
	crLo, _ := new(big.Rat).Abs(cr).Float64()
	crLo = math.Nextafter(crLo, 0)
	den := proofbound.ProductUpper(ratLenUpper(d1), ratLenUpper(d2))
	if !(crLo > 0) || !(den > 0) || math.IsInf(den, 0) {
		return 0
	}
	return math.Nextafter(crLo/den, 0)
}

// ratSub2 is q − p projected to the plane that drops axis, exactly.
func ratSub2(q, p r3.Vec, axis int) [2]*big.Rat {
	qc, pc := [3]float64{q.X, q.Y, q.Z}, [3]float64{p.X, p.Y, p.Z}
	var out [2]*big.Rat
	k := 0
	for i := range 3 {
		if i == axis {
			continue
		}
		out[k] = new(big.Rat).Sub(new(big.Rat).SetFloat64(qc[i]), new(big.Rat).SetFloat64(pc[i]))
		k++
	}
	return out
}

// ratLenUpper is an upper bound of the length of an exact 2D vector.
func ratLenUpper(d [2]*big.Rat) float64 {
	s := new(big.Rat).Add(new(big.Rat).Mul(d[0], d[0]), new(big.Rat).Mul(d[1], d[1]))
	f, _ := s.Float64()
	return proofbound.UpRound(math.Sqrt(math.Nextafter(f, math.Inf(1))))
}

// dropAxis is the index of n's largest component.
func dropAxis(n r3.Vec) int {
	ax, ay, az := math.Abs(n.X), math.Abs(n.Y), math.Abs(n.Z)
	switch {
	case ax >= ay && ax >= az:
		return 0
	case ay >= az:
		return 1
	}
	return 2
}
