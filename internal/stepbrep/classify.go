package stepbrep

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stepread"
	"github.com/lestrrat-3d/r3"
)

// FaceShape is the shape of a face's loops that Classify recognises.
type FaceShape int

const (
	ShapePlane       FaceShape = iota // a planar face: outer loop and holes
	ShapeBand                         // a cylinder or cone wall all the way round: two circular bounds
	ShapeLadder                       // a cylinder or cone wall: one bound of two arcs and lines
	ShapeWholeSphere                  // a sphere bounded by a VERTEX_LOOP
	ShapeSphereCap                    // a sphere cap bounded by arcs of one circle
	ShapeSpherePatch                  // a sphere patch of great-circle arcs about a pole
	ShapeTorusRing                    // a whole torus
	ShapeTorusBand                    // a torus band between two whole parallels
	ShapeTorusPatch                   // a torus patch of two parallel runs and two meridians
	ShapeTorusHorn                    // a horn torus patch closing at its apex
	ShapeTorusBend                    // a pipe bend between two whole tube circles
	ShapeConeFan                      // a cone wall that ends in its tip: one bound of an arc and two lines
	ShapeConeCut                      // a cone wall that planes along its axis cut: bounds of circles and hyperbolas
)

// LoopKind is the loop entity a bound names.
type LoopKind int

const (
	LoopEdges  LoopKind = iota // an EDGE_LOOP
	LoopPoly                   // a POLY_LOOP
	LoopVertex                 // a VERTEX_LOOP
)

// OrientedEdge is an edge of a loop as the loop walks it.
type OrientedEdge struct {
	Edge     int  // position in Topology.Edges
	Reversed bool // walked from the EDGE_CURVE's end vertex to its start
}

// Loop is one bound of a face. Edges are in walk order after the ORIENTED_EDGE and FACE_BOUND reversals, as loopEdges
// applies them; a POLY_LOOP or VERTEX_LOOP has none.
type Loop struct {
	Bound int // FACE_BOUND or FACE_OUTER_BOUND entity id
	Outer bool
	Kind  LoopKind
	Edges []OrientedEdge
}

// FaceClass is a face's classification, decided from its vertex points and curve entities only, never from chord
// samples (agent-docs/format-io-design.md "Received faces and edges").
type FaceClass struct {
	Kind  SurfaceKind
	Shape FaceShape
	// Sense is the face's same_sense: false when its normal points against the surface's.
	Sense bool
	// Loops are the face's bounds in list order. A planar face's outer bound is its FACE_OUTER_BOUND, else the one
	// proven to have the largest area (I3).
	Loops []Loop
	// Arcs are a ladder's two CIRCLE edges in walk order. A fan's CIRCLE edge is the first, and the second is the
	// line walked next, which ends at the tip.
	Arcs [2]OrientedEdge
	// CapCircle is a cap's CIRCLE entity and CapSign is +1 when the cap's axis â is that circle's axis and −1 when it
	// is the reverse: the cap lies round â, on the left of the walk seen from outside.
	CapCircle int
	CapSign   int
	// PatchComplement selects the other side of the fan about the vertex-sum pole.
	PatchComplement bool
	// RunA is a torus face's first parallel run in walk order whose predecessor is a meridian; M1 is the meridian
	// walked next after it and M2 the other meridian, or M1 itself for a band's seam.
	RunA   []OrientedEdge
	M1, M2 OrientedEdge
}

// classifyEdge is an edge as Classify reads it: its vertex points in walk order, its circle and the reader's float
// sweep about the circle's axis, but no samples.
type classifyEdge struct {
	OrientedEdge
	entity int
	walked walkedEdge
}

// Classify returns the classification of t.Faces[face]. A face whose loops are not one of the shapes FaceShape lists
// is decaderr.ErrUnsupported, as is an unresolved relative angle. Entities the walk did not check are ErrMalformed
// when they are not what they claim.
func Classify(m *stepread.Model, t Topology, face int) (FaceClass, error) {
	return classify(context.Background(), m, t, face, nil)
}

// classify is Classify under ctx, which only the ranking of a plane face's unmarked bounds polls. It keeps in read, when
// that is not nil, the vertex points and circle of every edge it walks.
func classify(ctx context.Context, m *stepread.Model, t Topology, face int, read map[int]edgeSampling) (FaceClass, error) {
	if m == nil || face < 0 || face >= len(t.Faces) {
		return FaceClass{}, fmt.Errorf("%w: no such face", decaderr.ErrDegenerate)
	}
	scale, positions, err := t.geometry(m)
	if err != nil {
		return FaceClass{}, err
	}
	r := &reader{m: m, scale: scale}
	c := &classifier{r: r, positions: positions, read: read}
	f := m.Entities[t.Faces[face].Entity]
	surface, err := r.entity(f.Params[2], "surface")
	if err != nil {
		return FaceClass{}, err
	}
	sense, _ := f.Params[3].(stepread.Enum)
	class := FaceClass{Kind: t.Faces[face].Kind, Sense: sense != "F"}
	bounds, _ := f.Params[1].(stepread.List)
	walked := make([][]classifyEdge, len(bounds))
	for i, bv := range bounds {
		loop, edges, err := c.loop(bv)
		if err != nil {
			return FaceClass{}, err
		}
		class.Loops = append(class.Loops, loop)
		walked[i] = edges
	}
	switch class.Kind {
	case SurfacePlane:
		return c.plane(ctx, t, f, class)
	case SurfaceCylinder, SurfaceCone:
		return c.wall(f, surface, class, walked)
	case SurfaceSphere:
		return c.sphere(f, surface, class, walked)
	default:
		return c.torus(f, surface, class, walked)
	}
}

type classifier struct {
	r         *reader
	positions map[int]int
	// read, when not nil, takes the vertex points and circle of every edge loop walks.
	read map[int]edgeSampling
}

// loop reads one bound into its Loop and, for an EDGE_LOOP, its edges with the reader's float sweeps.
func (c *classifier) loop(boundValue stepread.Value) (Loop, []classifyEdge, error) {
	bound, err := c.r.entity(boundValue, "bound")
	if err != nil {
		return Loop{}, nil, err
	}
	if (bound.Name != faceOuterBound && bound.Name != entityFaceBound) || len(bound.Params) < 3 {
		return Loop{}, nil, fmt.Errorf("%w: #%d is not a face bound", ErrMalformed, bound.ID)
	}
	out := Loop{Bound: bound.ID, Outer: bound.Name == faceOuterBound}
	loop, err := c.r.entity(bound.Params[1], "loop")
	if err != nil {
		return Loop{}, nil, err
	}
	switch loop.Name {
	case entityPolyLoop:
		out.Kind = LoopPoly
		return out, nil, nil
	case entityVertexLoop:
		out.Kind = LoopVertex
		return out, nil, nil
	case entityEdgeLoop:
	default:
		return Loop{}, nil, fmt.Errorf("%w: #%d is a %s, not a loop", ErrMalformed, loop.ID, loop.Name)
	}
	if len(loop.Params) < 2 {
		return Loop{}, nil, fmt.Errorf("%w: #%d has no edges", ErrMalformed, loop.ID)
	}
	refs, _ := loop.Params[1].(stepread.List)
	if err := c.r.loopCloses(loop.ID, refs); err != nil {
		return Loop{}, nil, err
	}
	var edges []classifyEdge
	for _, ev := range refs {
		oe, err := c.r.entity(ev, "oriented edge")
		if err != nil {
			return Loop{}, nil, err
		}
		if oe.Name != entityOrientedEdge || len(oe.Params) < 5 {
			return Loop{}, nil, fmt.Errorf("%w: #%d is not an ORIENTED_EDGE", ErrMalformed, oe.ID)
		}
		edge, err := c.r.entity(oe.Params[3], "edge")
		if err != nil {
			return Loop{}, nil, err
		}
		position, ok := c.positions[edge.ID]
		if !ok && c.positions != nil {
			return Loop{}, nil, fmt.Errorf("%w: edge #%d is not in the topology", ErrMalformed, edge.ID)
		}
		w, err := c.r.edgeEnds(edge)
		if err != nil {
			return Loop{}, nil, err
		}
		if c.read != nil {
			c.read[edge.ID] = edgeSampling{points: w.points, circle: w.circle, hyperbola: w.hyperbola}
		}
		e := classifyEdge{OrientedEdge{Edge: position}, edge.ID, w}
		if orientation, _ := oe.Params[4].(stepread.Enum); orientation == "F" {
			e.Reversed, e.walked = true, w.reversed()
		}
		edges = append(edges, e)
	}
	if orientation, _ := bound.Params[2].(stepread.Enum); orientation == "F" {
		slices.Reverse(edges)
		for i := range edges {
			edges[i].Reversed, edges[i].walked = !edges[i].Reversed, edges[i].walked.reversed()
		}
	}
	for _, e := range edges {
		out.Edges = append(out.Edges, e.OrientedEdge)
	}
	return out, edges, nil
}

// edgeEnds is an EDGE_CURVE from its start vertex to its end vertex with no samples between: its two vertex points,
// for a circle the circle and the sweep circleSamples gives it, and for a hyperbola its branch.
func (r *reader) edgeEnds(edge stepread.Entity) (walkedEdge, error) {
	if edge.Name != "EDGE_CURVE" || len(edge.Params) < 5 {
		return walkedEdge{}, fmt.Errorf("%w: #%d is not an EDGE_CURVE", ErrMalformed, edge.ID)
	}
	start, err := r.vertexPosition(edge.Params[1])
	if err != nil {
		return walkedEdge{}, err
	}
	end, err := r.vertexPosition(edge.Params[2])
	if err != nil {
		return walkedEdge{}, err
	}
	w := walkedEdge{id: edge.ID, points: []r3.Vec{start, end}}
	w.from, w.to = edgeVertices(edge)
	curve, err := edgeCurve(r.m, edge.Params[3])
	if err != nil {
		return walkedEdge{}, err
	}
	switch curve.Name {
	case entityLine:
		return w, nil
	case entityCircle:
	case entityHyperbola:
		w.hyperbola, err = r.hyperbolaEdge(edge, curve, start, end)
		return w, err
	default:
		return walkedEdge{}, fmt.Errorf("%w: an edge is a %s, and only lines, circles and hyperbolas are read", decaderr.ErrUnsupported, nameOf(curve))
	}
	geom, err := r.circleGeometry(curve)
	if err != nil {
		return walkedEdge{}, err
	}
	sameSense, _ := edge.Params[4].(stepread.Enum)
	w.circle, w.sweep = &geom, circleSweep(geom, start, end, sameSense != "F")
	return w, nil
}

// vertexPosition is the position of a VERTEX_POINT in millimetres.
func (r *reader) vertexPosition(v stepread.Value) (r3.Vec, error) {
	return r.vertexAt(v, r.scale)
}

// vertexInFileUnits is the position of a VERTEX_POINT as the file states it.
func (r *reader) vertexInFileUnits(v stepread.Value) (r3.Vec, error) {
	return r.vertexAt(v, 1)
}

func (r *reader) vertexAt(v stepread.Value, scale float64) (r3.Vec, error) {
	e, err := r.entity(v, "vertex")
	if err != nil {
		return r3.Vec{}, err
	}
	if e.Name != entityVertexPoint || len(e.Params) < 2 {
		return r3.Vec{}, fmt.Errorf("%w: #%d is not a VERTEX_POINT", ErrMalformed, e.ID)
	}
	return r.pointAt(e.Params[1], scale)
}

// circleSweep is the signed sweep circleSamples gives an arc from start to end, computed the same way: a full turn
// when the ends coincide to within 1e-9·max(1, radius), and otherwise the counter-clockwise angle between them, or
// its clockwise complement when sameSense is false.
func circleSweep(c circleGeom, start, end r3.Vec, sameSense bool) float64 {
	if fullTurn(c, start, end) {
		if !sameSense {
			return -2 * math.Pi
		}
		return 2 * math.Pi
	}
	ccw := math.Mod(c.f.angle(end)-c.f.angle(start)+4*math.Pi, 2*math.Pi)
	if sameSense {
		return ccw
	}
	return -(2*math.Pi - ccw)
}

// fullTurn is circleSamples's rule for an arc that goes all the way round.
func fullTurn(c circleGeom, start, end r3.Vec) bool {
	return end.Sub(start).Len() < 1e-9*math.Max(1, c.radius)
}

func (c *classifier) plane(ctx context.Context, t Topology, f stepread.Entity, class FaceClass) (FaceClass, error) {
	class.Shape = ShapePlane
	hasOuter := slices.ContainsFunc(class.Loops, func(l Loop) bool { return l.Outer })
	outers := 0
	for i := range class.Loops {
		if class.Loops[i].Kind == LoopVertex {
			return FaceClass{}, fmt.Errorf("%w: face #%d is a plane bounded by a VERTEX_LOOP", decaderr.ErrUnsupported, f.ID)
		}
		if class.Loops[i].Outer {
			outers++
		}
	}
	if !hasOuter && len(class.Loops) > 0 {
		at, err := c.largestLoop(ctx, t, f, class.Loops)
		if err != nil {
			return FaceClass{}, err
		}
		class.Loops[at].Outer, outers = true, 1
	}
	if outers != 1 {
		return FaceClass{}, fmt.Errorf("%w: face #%d has %d outer bounds", ErrMalformed, f.ID, outers)
	}
	return class, nil
}

// largestLoop is the index of the plane loop whose area is proven larger than every other's: the outline of a face that
// marks none. The areas are D3's, as planeArea sums them, exact for straight loops and enclosed for arcs, so the order
// of the bounds decides nothing. An order that is not proven is decaderr.ErrUnsupported.
func (c *classifier) largestLoop(ctx context.Context, t Topology, f stepread.Entity, loops []Loop) (int, error) {
	if len(loops) == 1 {
		return 0, nil
	}
	g := &measureGeometry{t: t, c: c, budget: proofbound.NewWorkBudget(ctx)}
	normal, err := g.planeNormal(f)
	if err != nil {
		return 0, err
	}
	areas := make([]proofbound.RatInterval, len(loops))
	at := 0
	for i, loop := range loops {
		if err := ctx.Err(); err != nil {
			return 0, err
		}
		if areas[i], err = g.loopArea(normal, loop); err != nil {
			return 0, err
		}
		if areas[i].Lo.Cmp(areas[at].Lo) > 0 {
			at = i
		}
	}
	for i := range areas {
		if i != at && areas[at].Lo.Cmp(areas[i].Hi) <= 0 {
			return 0, fmt.Errorf("%w: no bound of face #%d is proven to enclose the others", decaderr.ErrUnsupported, f.ID)
		}
	}
	return at, nil
}

// wall classifies a cylinder or cone face as a band, a ladder, a fan or a cut cone.
func (c *classifier) wall(f, surface stepread.Entity, class FaceClass, walked [][]classifyEdge) (FaceClass, error) {
	if len(surface.Params) < 3 {
		return FaceClass{}, fmt.Errorf("%w: #%d is not a %s", ErrMalformed, surface.ID, surface.Name)
	}
	axis, err := c.exactPlacementAxis(surface.Params[1])
	if err != nil {
		return FaceClass{}, err
	}
	if cut, ok, err := c.cut(f, surface, class, walked, axis); ok || err != nil {
		return cut, err
	}
	refuse := func() (FaceClass, error) {
		return FaceClass{}, fmt.Errorf("%w: face #%d is not a band or a ladder of its %s", decaderr.ErrUnsupported, f.ID, surface.Name)
	}
	allCircles := func(edges []classifyEdge) bool {
		return len(edges) > 0 && !slices.ContainsFunc(edges, func(e classifyEdge) bool { return e.walked.circle == nil })
	}
	switch len(walked) {
	case 2:
		for _, edges := range walked {
			if !allCircles(edges) {
				return refuse()
			}
			turn, err := c.turnsAbout(edges, ratVec3{}, axis)
			if err != nil {
				return FaceClass{}, err
			}
			if turn == 0 {
				return refuse()
			}
		}
		class.Shape = ShapeBand
		return class, nil
	case 1:
		fan, ok, err := c.fan(surface, class, walked[0])
		if err != nil {
			return FaceClass{}, err
		}
		if ok {
			// A cone fan is read from its edges alone, so they must lie on the cone the face states.
			if err := c.r.boundsOnSurface(f, surface); err != nil {
				return FaceClass{}, err
			}
			return fan, nil
		}
		var arcs []classifyEdge
		for _, e := range walked[0] {
			if e.walked.circle != nil {
				arcs = append(arcs, e)
			}
		}
		if len(arcs) != 2 || len(walked[0]) < 3 {
			return refuse()
		}
		// One arc per height: the two circle centres lie at different heights along the axis.
		o0, err := c.exactCircleCentre(arcs[0].entity)
		if err != nil {
			return FaceClass{}, err
		}
		o1, err := c.exactCircleCentre(arcs[1].entity)
		if err != nil {
			return FaceClass{}, err
		}
		if dotRat(subRat(o1, o0), axis).Sign() == 0 {
			return refuse()
		}
		class.Shape = ShapeLadder
		class.Arcs = [2]OrientedEdge{arcs[0].OrientedEdge, arcs[1].OrientedEdge}
		return class, nil
	}
	return refuse()
}

// fan classifies a cone face whose one bound is an arc and two lines that meet on the axis, as tipFan reads it. ok is
// false where the bound is not that.
func (c *classifier) fan(surface stepread.Entity, class FaceClass, edges []classifyEdge) (FaceClass, bool, error) {
	if class.Kind != SurfaceCone || len(edges) != 3 {
		return FaceClass{}, false, nil
	}
	at := slices.IndexFunc(edges, func(e classifyEdge) bool { return e.walked.circle != nil })
	if at < 0 {
		return FaceClass{}, false, nil
	}
	to, from := edges[(at+1)%3], edges[(at+2)%3]
	if to.walked.circle != nil || from.walked.circle != nil {
		return FaceClass{}, false, nil
	}
	f, err := c.r.placement(surface.Params[1])
	if err != nil {
		return FaceClass{}, false, err
	}
	d := to.walked.points[1].Sub(f.o)
	if to.walked.points[1] != from.walked.points[0] || d.Sub(f.z.Scale(d.Dot(f.z))).Len() >= 1e-9 {
		return FaceClass{}, false, nil
	}
	class.Shape = ShapeConeFan
	class.Arcs = [2]OrientedEdge{edges[at].OrientedEdge, to.OrientedEdge}
	return class, true, nil
}

// sphere classifies a sphere face as whole, a great-circle patch or a cap.
func (c *classifier) sphere(f, surface stepread.Entity, class FaceClass, walked [][]classifyEdge) (FaceClass, error) {
	if len(surface.Params) < 3 {
		return FaceClass{}, fmt.Errorf("%w: #%d is not a %s", ErrMalformed, surface.ID, surface.Name)
	}
	frame, err := c.r.placement(surface.Params[1])
	if err != nil {
		return FaceClass{}, err
	}
	rad, ok := surface.Params[2].(stepread.Number)
	radius := float64(rad) * c.r.scale
	if !ok || !(radius > 0) || math.IsInf(radius, 0) {
		return FaceClass{}, fmt.Errorf("%w: #%d has no positive radius", ErrMalformed, surface.ID)
	}
	if len(class.Loops) != 1 {
		return FaceClass{}, fmt.Errorf("%w: face #%d is a sphere face with %d bounds", decaderr.ErrUnsupported, f.ID, len(class.Loops))
	}
	switch class.Loops[0].Kind {
	case LoopVertex:
		class.Shape = ShapeWholeSphere
		return class, nil
	case LoopPoly:
		return FaceClass{}, fmt.Errorf("%w: face #%d is a sphere cap bounded by a POLY_LOOP, which is not measured", decaderr.ErrUnsupported, f.ID)
	}
	edges := walked[0]
	ws := make([]walkedEdge, len(edges))
	for i, e := range edges {
		ws[i] = e.walked
	}
	outward := 1.0
	if !class.Sense {
		outward = -1
	}
	if greatCircleLoop(ws, frame.o, radius) {
		if _, complement, _, ok := spherePatchPole(ws, frame.o, radius, outward); ok {
			class.Shape, class.PatchComplement = ShapeSpherePatch, complement
			return class, nil
		}
	}
	capped, err := c.sphereCap(f, class, edges, radius)
	if err == nil {
		return capped, nil
	}
	// A seam walked out and back is left out of a loop refused as written (cutSeam).
	at, rest, ok := cutSeam(ws, radius)
	if !ok {
		return FaceClass{}, err
	}
	rim := make([]classifyEdge, len(rest))
	for i, k := range rest {
		rim[i] = edges[k]
	}
	capped, rimErr := c.sphereCap(f, class, rim, radius)
	if rimErr != nil {
		return FaceClass{}, err
	}
	circle := rim[0].walked.circle
	if !seamEntersCap(ws[at], circle.f.o, circle.f.z.Scale(float64(capped.CapSign)), radius) {
		return FaceClass{}, err
	}
	return capped, nil
}

// sphereCap classifies a sphere face whose edges are arcs of one circle that together go once round it.
func (c *classifier) sphereCap(f stepread.Entity, class FaceClass, edges []classifyEdge, radius float64) (FaceClass, error) {
	eps := 1e-7 * math.Max(1, radius)
	first := edges[0].walked.circle
	for _, e := range edges {
		w := e.walked
		if w.circle == nil {
			return FaceClass{}, fmt.Errorf("%w: face #%d is a sphere cap bounded by a line, which is not measured", decaderr.ErrUnsupported, f.ID)
		}
		if w.circle.f.o.Sub(first.f.o).Len() > eps || math.Abs(w.circle.radius-first.radius) > eps {
			return FaceClass{}, fmt.Errorf("%w: the edges of face #%d do not lie on one circle", decaderr.ErrUnsupported, f.ID)
		}
	}
	axis, err := c.exactCircleAxis(edges[0].entity)
	if err != nil {
		return FaceClass{}, err
	}
	turn, err := c.turnsAbout(edges, ratVec3{}, axis)
	if err != nil {
		return FaceClass{}, err
	}
	if turn == 0 {
		return FaceClass{}, fmt.Errorf("%w: the loop of face #%d does not go once round its circle", decaderr.ErrUnsupported, f.ID)
	}
	if !class.Sense {
		turn = -turn
	}
	circle, err := c.circleOf(edges[0].entity)
	if err != nil {
		return FaceClass{}, err
	}
	class.Shape, class.CapCircle, class.CapSign = ShapeSphereCap, circle.ID, turn
	return class, nil
}

// torus classifies a torus face as torusRows does, from the edges' vertex points and float sweeps.
func (c *classifier) torus(f, surface stepread.Entity, class FaceClass, walked [][]classifyEdge) (FaceClass, error) {
	if len(class.Loops) != 1 || class.Loops[0].Kind != LoopEdges {
		return FaceClass{}, fmt.Errorf("%w: face #%d lies on a TOROIDAL_SURFACE with other than one edge loop", decaderr.ErrUnsupported, f.ID)
	}
	if len(surface.Params) < 4 {
		return FaceClass{}, fmt.Errorf("%w: #%d is not a %s", ErrMalformed, surface.ID, surface.Name)
	}
	frame, err := c.r.placement(surface.Params[1])
	if err != nil {
		return FaceClass{}, err
	}
	major, ok1 := surface.Params[2].(stepread.Number)
	minor, ok2 := surface.Params[3].(stepread.Number)
	t := torusGeom{f: frame, major: float64(major) * c.r.scale, minor: float64(minor) * c.r.scale}
	if !ok1 || !ok2 || !(t.major > 0) || !(t.minor > 0) || math.IsInf(t.major, 0) || math.IsInf(t.minor, 0) {
		return FaceClass{}, fmt.Errorf("%w: #%d has no positive radii", ErrMalformed, surface.ID)
	}
	eps := 1e-7 * math.Max(1, t.major+t.minor)
	edges := walked[0]
	ws := make([]walkedEdge, len(edges))
	for i, e := range edges {
		ws[i] = e.walked
	}
	kinds, err := t.classify(f, ws, eps)
	if err != nil {
		return FaceClass{}, err
	}
	start := -1
	for i := range edges {
		if kinds[i] == parallelEdge && kinds[(i+len(edges)-1)%len(edges)] == meridianEdge {
			start = i
			break
		}
	}
	refuse := func() (FaceClass, error) {
		return FaceClass{}, fmt.Errorf("%w: the loop of face #%d is not a ring, band, patch, horn patch or pipe bend of its torus", decaderr.ErrUnsupported, f.ID)
	}
	if start < 0 {
		return refuse()
	}
	type edgeRun struct {
		kind  edgeKind
		edges []classifyEdge
	}
	var runs []edgeRun
	for k := range edges {
		i := (start + k) % len(edges)
		if n := len(runs); n > 0 && runs[n-1].kind == kinds[i] {
			runs[n-1].edges = append(runs[n-1].edges, edges[i])
			continue
		}
		runs = append(runs, edgeRun{kind: kinds[i], edges: []classifyEdge{edges[i]}})
	}
	walks := func(run []classifyEdge) []walkedEdge {
		out := make([]walkedEdge, len(run))
		for i, e := range run {
			out[i] = e.walked
		}
		return out
	}
	oriented := func(run []classifyEdge) []OrientedEdge {
		out := make([]OrientedEdge, len(run))
		for i, e := range run {
			out[i] = e.OrientedEdge
		}
		return out
	}
	switch {
	case len(runs) == 4 && len(runs[1].edges) == 1 && len(runs[3].edges) == 1:
		a, b, m1, m2 := walks(runs[0].edges), walks(runs[2].edges), runs[1].edges[0], runs[3].edges[0]
		wholeA := len(a) == 1 && whole(a[0], eps)
		wholeB := len(b) == 1 && whole(b[0], eps)
		anyWhole := slices.ContainsFunc(slices.Concat(a, b, []walkedEdge{m1.walked, m2.walked}), func(e walkedEdge) bool { return whole(e, eps) })
		switch {
		case !anyWhole:
			class.Shape = ShapeTorusPatch
		case wholeA && wholeB && a[0].id != b[0].id && m1.entity == m2.entity:
			class.Shape = ShapeTorusBand
		case wholeA && wholeB && a[0].id == b[0].id && whole(m1.walked, eps) && m1.entity == m2.entity:
			class.Shape = ShapeTorusRing
		case t.pipeBend(a, b, m1.walked, m2.walked, eps):
			class.Shape = ShapeTorusBend
		default:
			return refuse()
		}
		if deltaA, deltaB := t.aboutAxis(a), t.aboutAxis(b); deltaA == 0 || math.Abs(deltaA+deltaB) > 1e-9*math.Max(1, math.Abs(deltaA)) {
			return refuse()
		}
		class.RunA, class.M1, class.M2 = oriented(runs[0].edges), m1.OrientedEdge, m2.OrientedEdge
		return class, nil
	case len(runs) == 2 && len(runs[0].edges) == 1 && len(runs[1].edges) == 2:
		a, m1, m2 := walks(runs[0].edges), runs[1].edges[0], runs[1].edges[1]
		apex := m1.walked.points[len(m1.walked.points)-1]
		if whole(a[0], eps) || math.Abs(t.major-t.minor) > eps || t.axisDistance(apex) > eps || t.aboutAxis(a) == 0 {
			return refuse()
		}
		class.Shape = ShapeTorusHorn
		class.RunA, class.M1, class.M2 = oriented(runs[0].edges), m1.OrientedEdge, m2.OrientedEdge
		return class, nil
	}
	return refuse()
}

// ratVec3 is an exact point or direction in file units.
type ratVec3 [3]*big.Rat

func subRat(a, b ratVec3) ratVec3 {
	return ratVec3{new(big.Rat).Sub(a[0], b[0]), new(big.Rat).Sub(a[1], b[1]), new(big.Rat).Sub(a[2], b[2])}
}

func dotRat(a, b ratVec3) *big.Rat {
	out := new(big.Rat)
	for i := range a {
		out.Add(out, new(big.Rat).Mul(a[i], b[i]))
	}
	return out
}

func crossRat(a, b ratVec3) ratVec3 {
	return ratVec3{
		new(big.Rat).Sub(new(big.Rat).Mul(a[1], b[2]), new(big.Rat).Mul(a[2], b[1])),
		new(big.Rat).Sub(new(big.Rat).Mul(a[2], b[0]), new(big.Rat).Mul(a[0], b[2])),
		new(big.Rat).Sub(new(big.Rat).Mul(a[0], b[1]), new(big.Rat).Mul(a[1], b[0])),
	}
}

// exactCoords reads three finite coordinates exactly, in file units.
func exactCoords(v stepread.Value, id int) (ratVec3, error) {
	list, ok := v.(stepread.List)
	if !ok || len(list) != 3 {
		return ratVec3{}, fmt.Errorf("%w: #%d does not hold three coordinates", ErrMalformed, id)
	}
	var out ratVec3
	for i, x := range list {
		n, ok := x.(stepread.Number)
		if !ok || math.IsNaN(float64(n)) || math.IsInf(float64(n), 0) {
			return ratVec3{}, fmt.Errorf("%w: #%d has a coordinate that is not a finite number", ErrMalformed, id)
		}
		out[i] = proofarith.FloatRat(float64(n))
	}
	return out, nil
}

// exactPoint reads a CARTESIAN_POINT exactly, in file units.
func (c *classifier) exactPoint(v stepread.Value) (ratVec3, error) {
	e, err := c.r.entity(v, "point")
	if err != nil {
		return ratVec3{}, err
	}
	if e.Name != "CARTESIAN_POINT" || len(e.Params) < 2 {
		return ratVec3{}, fmt.Errorf("%w: #%d is not a CARTESIAN_POINT", ErrMalformed, e.ID)
	}
	return exactCoords(e.Params[1], e.ID)
}

// exactPlacementAxis reads an AXIS2_PLACEMENT_3D's axis exactly, unnormalised: (0, 0, 1) when it is unset.
func (c *classifier) exactPlacementAxis(v stepread.Value) (ratVec3, error) {
	e, err := c.r.entity(v, "placement")
	if err != nil {
		return ratVec3{}, err
	}
	if e.Name != entityAxis2Placement3D || len(e.Params) < 3 {
		return ratVec3{}, fmt.Errorf("%w: #%d is not an AXIS2_PLACEMENT_3D", ErrMalformed, e.ID)
	}
	if _, none := e.Params[2].(stepread.Null); none {
		return ratVec3{new(big.Rat), new(big.Rat), big.NewRat(1, 1)}, nil
	}
	d, err := c.r.entity(e.Params[2], "direction")
	if err != nil {
		return ratVec3{}, err
	}
	if d.Name != entityDirection || len(d.Params) < 2 {
		return ratVec3{}, fmt.Errorf("%w: #%d is not a DIRECTION", ErrMalformed, d.ID)
	}
	axis, err := exactCoords(d.Params[1], d.ID)
	if err != nil {
		return ratVec3{}, err
	}
	if axis[0].Sign() == 0 && axis[1].Sign() == 0 && axis[2].Sign() == 0 {
		return ratVec3{}, fmt.Errorf("%w: a placement has a zero axis", ErrMalformed)
	}
	return axis, nil
}

// circleOf is the CIRCLE entity an EDGE_CURVE runs along.
func (c *classifier) circleOf(edge int) (stepread.Entity, error) {
	e := c.r.m.Entities[edge]
	curve, err := edgeCurve(c.r.m, e.Params[3])
	if err != nil {
		return stepread.Entity{}, err
	}
	if curve.Name != entityCircle || len(curve.Params) < 3 {
		return stepread.Entity{}, fmt.Errorf("%w: #%d is not a CIRCLE", ErrMalformed, curve.ID)
	}
	return curve, nil
}

// exactCircleAxis is the unnormalised axis of the circle an EDGE_CURVE runs along, exactly.
func (c *classifier) exactCircleAxis(edge int) (ratVec3, error) {
	circle, err := c.circleOf(edge)
	if err != nil {
		return ratVec3{}, err
	}
	return c.exactPlacementAxis(circle.Params[1])
}

// exactCircleCentre is the centre of the circle an EDGE_CURVE runs along, exactly, in file units.
func (c *classifier) exactCircleCentre(edge int) (ratVec3, error) {
	circle, err := c.circleOf(edge)
	if err != nil {
		return ratVec3{}, err
	}
	placement, err := c.r.entity(circle.Params[1], "placement")
	if err != nil {
		return ratVec3{}, err
	}
	if placement.Name != entityAxis2Placement3D || len(placement.Params) < 2 {
		return ratVec3{}, fmt.Errorf("%w: #%d is not an AXIS2_PLACEMENT_3D", ErrMalformed, placement.ID)
	}
	return c.exactPoint(placement.Params[1])
}

// exactVertex is the point of an EDGE_CURVE's start (end false) or end vertex, exactly, in file units.
func (c *classifier) exactVertex(edge int, end bool) (ratVec3, error) {
	e := c.r.m.Entities[edge]
	param := e.Params[1]
	if end {
		param = e.Params[2]
	}
	vertex, err := c.r.entity(param, "vertex")
	if err != nil {
		return ratVec3{}, err
	}
	if vertex.Name != entityVertexPoint || len(vertex.Params) < 2 {
		return ratVec3{}, fmt.Errorf("%w: #%d is not a VERTEX_POINT", ErrMalformed, vertex.ID)
	}
	return c.exactPoint(vertex.Params[1])
}

// turnsAbout sums the edges' walk sweeps about axis (each circle's sweep counted with the sign of its axis against
// axis) and returns +1 or −1 when the sum encloses only 2π or only −2π, and 0 when it encloses only values far from
// both. A sum it cannot place is decaderr.ErrUnsupported. origin is a point of the axis, which only a hyperbola's sweep reads.
func (c *classifier) turnsAbout(edges []classifyEdge, origin, axis ratVec3) (int, error) {
	sum := proofbound.PointInterval(new(big.Rat))
	for _, e := range edges {
		var sweep proofbound.RatInterval
		var err error
		if e.walked.hyperbola != nil {
			sweep, err = c.hyperbolaSweep(e, origin, axis)
		} else {
			sweep, err = c.walkSweep(e, axis)
		}
		if err != nil {
			return 0, err
		}
		sum = proofbound.IntervalAdd(sum, sweep)
	}
	pi := proofbound.Interval(proofbound.PiLower, proofbound.PiUpper)
	threePi := proofbound.IntervalScale(pi, big.NewRat(3, 1))
	switch {
	case sum.Lo.Cmp(pi.Hi) > 0 && sum.Hi.Cmp(threePi.Lo) < 0:
		return 1, nil
	case sum.Hi.Cmp(new(big.Rat).Neg(pi.Hi)) < 0 && sum.Lo.Cmp(new(big.Rat).Neg(threePi.Lo)) > 0:
		return -1, nil
	case sum.Hi.Cmp(pi.Lo) < 0 && sum.Lo.Cmp(new(big.Rat).Neg(pi.Lo)) > 0:
		return 0, nil
	}
	return 0, fmt.Errorf("%w: the loop's turn about its axis is not resolved", decaderr.ErrUnsupported)
}

// walkSweep encloses a CIRCLE edge's sweep in walk direction about axis (D2): ±2π for a full turn by the reader's
// coincidence rule, otherwise the relative sweep from c(p) to c(q), counter-clockwise for same_sense and clockwise
// otherwise, negated when the walk reverses the edge and when the circle's axis points against axis.
func (c *classifier) walkSweep(e classifyEdge, axis ratVec3) (proofbound.RatInterval, error) {
	own, err := c.exactCircleAxis(e.entity)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	orientation := dotRat(own, axis).Sign()
	if orientation == 0 {
		return proofbound.RatInterval{}, fmt.Errorf("%w: a circle's axis is square to its loop's axis", decaderr.ErrUnsupported)
	}
	edge := c.r.m.Entities[e.entity]
	sameSense, _ := edge.Params[4].(stepread.Enum)
	sign := 1
	if e.Reversed {
		sign = -sign
	}
	if orientation < 0 {
		sign = -sign
	}
	var sweep proofbound.RatInterval
	ends := e.walked
	if e.Reversed {
		ends = ends.reversed()
	}
	if fullTurn(*ends.circle, ends.points[0], ends.points[1]) {
		sweep = proofbound.TwoPiInterval()
		if sameSense == "F" {
			sweep = proofbound.IntervalNeg(sweep)
		}
	} else {
		o, err := c.exactCircleCentre(e.entity)
		if err != nil {
			return proofbound.RatInterval{}, err
		}
		p, err := c.exactVertex(e.entity, false)
		if err != nil {
			return proofbound.RatInterval{}, err
		}
		q, err := c.exactVertex(e.entity, true)
		if err != nil {
			return proofbound.RatInterval{}, err
		}
		u, v := project(subRat(p, o), own), project(subRat(q, o), own)
		if sameSense == "F" {
			delta, err := relativeSweep(v, u, own)
			if err != nil {
				return proofbound.RatInterval{}, err
			}
			sweep = proofbound.IntervalNeg(delta)
		} else {
			if sweep, err = relativeSweep(u, v, own); err != nil {
				return proofbound.RatInterval{}, err
			}
		}
	}
	if sign < 0 {
		sweep = proofbound.IntervalNeg(sweep)
	}
	return sweep, nil
}

// project is w with its component along axis removed: w − (w·a)a/(a·a), exact for an unnormalised axis.
func project(w, axis ratVec3) ratVec3 {
	k := new(big.Rat).Quo(dotRat(w, axis), dotRat(axis, axis))
	return ratVec3{
		new(big.Rat).Sub(w[0], new(big.Rat).Mul(k, axis[0])),
		new(big.Rat).Sub(w[1], new(big.Rat).Mul(k, axis[1])),
		new(big.Rat).Sub(w[2], new(big.Rat).Mul(k, axis[2])),
	}
}

// relativeSweep encloses the counter-clockwise sweep about axis from the direction of u to the direction of v, both
// square to axis and neither zero: Δ = π + atan2(y, x) with y = −(u×v)·axis and x = −(u·v), which puts atan2's cut
// where u and v point the same way. u and v need not have unit length, since y and x scale together with them, but
// the axis enters y alone, so y is divided by an enclosure of |axis|. The enclosure is taken from Atan2Interval at
// the corners of the (y, x) box after refusing, with decaderr.ErrUnsupported, a box that meets the cut ray
// {y = 0, x ≤ 0}; a box clear of it gives an enclosure inside (0, 2π). A zero u or v is decaderr.ErrUnsupported (a vertex on its circle's axis).
func relativeSweep(u, v, axis ratVec3) (proofbound.RatInterval, error) {
	zero := func(w ratVec3) bool { return w[0].Sign() == 0 && w[1].Sign() == 0 && w[2].Sign() == 0 }
	if zero(u) || zero(v) {
		return proofbound.RatInterval{}, fmt.Errorf("%w: a vertex lies on its circle's axis", decaderr.ErrUnsupported)
	}
	y := proofbound.PointInterval(new(big.Rat).Neg(dotRat(crossRat(u, v), axis)))
	if norm2 := dotRat(axis, axis); norm2.Cmp(big.NewRat(1, 1)) != 0 {
		norm, ok := proofbound.IntervalSqrt(proofbound.PointInterval(norm2))
		if !ok {
			return proofbound.RatInterval{}, fmt.Errorf("%w: a circle's axis has no length", decaderr.ErrUnsupported)
		}
		if y, ok = proofbound.IntervalQuo(y, norm); !ok {
			return proofbound.RatInterval{}, fmt.Errorf("%w: a circle's axis has no length", decaderr.ErrUnsupported)
		}
	}
	x := proofbound.PointInterval(new(big.Rat).Neg(dotRat(u, v)))
	return sweepFromBox(y, x)
}

// sweepFromBox is π plus atan2Box(y, x): the hull of Atan2Interval at the corners of the box y × x, refusing a box
// that meets the cut ray {y = 0, x ≤ 0}.
func sweepFromBox(y, x proofbound.RatInterval) (proofbound.RatInterval, error) {
	angle, err := atan2Box(y, x)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	return proofbound.IntervalAdd(proofbound.Interval(proofbound.PiLower, proofbound.PiUpper), angle), nil
}

// atan2Box encloses atan2(y, x) over the box y × x by its corners, refusing a box that meets atan2's cut ray
// {y = 0, x ≤ 0}, where the corners would lie on both sides of the cut.
func atan2Box(y, x proofbound.RatInterval) (proofbound.RatInterval, error) {
	if y.Lo.Sign() <= 0 && y.Hi.Sign() >= 0 && x.Lo.Sign() <= 0 {
		return proofbound.RatInterval{}, fmt.Errorf("%w: a relative angle lies on its cut", decaderr.ErrUnsupported)
	}
	var lo, hi *big.Rat
	for _, yy := range [2]*big.Rat{y.Lo, y.Hi} {
		for _, xx := range [2]*big.Rat{x.Lo, x.Hi} {
			a := proofbound.Atan2Interval(yy, xx, false)
			if lo == nil || a.Lo.Cmp(lo) < 0 {
				lo = a.Lo
			}
			if hi == nil || a.Hi.Cmp(hi) > 0 {
				hi = a.Hi
			}
		}
	}
	return proofbound.Interval(lo, hi), nil
}
