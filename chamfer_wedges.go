package decad

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/orthoshell"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/sketch"
	"github.com/lestrrat-3d/units"
)

// maxWedgeEdges bounds the edges one wedge chamfer takes, which also bounds the distinct margins its tools need.
const maxWedgeEdges = 32

// wedgeClearance is what a convex edge's fit check asks to be solid behind both faces along the whole edge.
type wedgeClearance int

const (
	wedgeBlock wedgeClearance = iota // the d by d block
	wedgeBevel                       // the wedge itself, its legs a little longer than d
)

// wedge is one convex edge of an orthogonal solid in plain data: its ends a and b along an axis, the outward unit
// normals n1 and n2 of the two faces that meet at it, and the margins its tool reaches past both faces (m, the same for
// both so that the chamfer plane stays at 45 degrees) and past the ends (e0, e1), each distinct from every other tool's
// so that no two tools share a plane.
type wedge struct {
	a, b, n1, n2 r3.Vec
	m, e0, e1    float64
	// concave marks an edge whose wedge is added to the solid (the void behind it is filled) and not cut from it.
	concave bool
}

// flushEnds counts the ends of the wedge's tool that stop at the solid's own boundary and run on into nothing.
func (w wedge) flushEnds() int {
	n := 0
	if w.concave && w.e0 == 0 {
		n++
	}
	if w.concave && w.e1 == 0 {
		n++
	}
	return n
}

// chamferByWedges chamfers edges of the axis-square solid b by d (agent-docs/orthogonal-design.md B17):
// the chamfer of a convex edge removes the triangular wedge between the two faces and the plane that cuts d along each,
// so the result is b less the union of those wedges. Where three selected edges meet, it also removes what lies
// before the flat triangle through the points at which the chamfer lines of each two of them meet, as a CAD chamfer of
// those edges does. Each wedge is cut by a prism a little longer than the edge and a little taller than the wedge, and
// each corner by a four-faced tool (cornerTool), so that no face of a tool but its chamfer plane lies in a face of the
// solid, one Cut after another. handled is false, with no error, when the route does not apply: a receiver that is neither an axis-square
// mesh solid nor an exact Boolean result of one, an edge that is not a convex edge square to the axes between two such faces, or an edge
// whose neighbourhood holds material beyond the wedge, where a longer tool would cut more than the wedge, and the
// caller keeps its refusal.
func chamferByWedges(ctx context.Context, d *Document, b *Body, edges []*Edge, dmm float64, need wedgeClearance) (result *Body, handled bool, err error) {
	payload, ok := wedgeReceiver(ctx, b)
	if !ok || len(edges) == 0 || len(edges) > maxWedgeEdges || !(dmm > 0) || math.IsInf(dmm, 0) {
		return nil, false, nil
	}
	wedges := make([]wedge, 0, len(edges))
	for k, e := range edges {
		w, ok := orthogonalWedge(e, dmm, k)
		if !ok || w.concave == edges[0].IsConvex() {
			// A selection is all convex edges, cut, or all concave ones, filled.
			return nil, false, nil
		}
		if !wedgeFits(payload, &w, dmm, need) {
			return nil, false, nil
		}
		wedges = append(wedges, w)
	}
	op := meshbool.OpCut
	if wedges[0].concave {
		op = meshbool.OpUnion
	}
	// A tool with an end flush with the solid meets it by the shifted retry, which charges each Boolean its shift,
	// so the tools that run on into material go first, exact, and the flush ones last.
	slices.SortStableFunc(wedges, func(x, y wedge) int { return x.flushEnds() - y.flushEnds() })
	corners, ok := wedgeCorners(wedges, dmm)
	if !ok {
		return nil, false, nil
	}
	toolCtx, capture := privateConstructionContext(ctx)
	var tools []*Body
	defer func() { removeTools(ctx, tools) }()
	// The corner tools run on into material, so they go before the first wedge whose tool ends flush.
	flush := slices.IndexFunc(wedges, func(w wedge) bool { return w.flushEnds() != 0 })
	if flush < 0 {
		flush = len(wedges)
	}
	for k := range len(wedges) + 1 {
		if k == flush {
			for i, corner := range corners {
				tool, err := cornerTool(toolCtx, d, corner, dmm, i)
				if err != nil {
					return nil, false, err
				}
				tools = append(tools, tool)
			}
		}
		if k == len(wedges) {
			break
		}
		tool, err := buildWedgeTool(toolCtx, d, wedges[k], dmm)
		if err != nil {
			return nil, false, err
		}
		tools = append(tools, tool)
	}
	out, err := combineTools(ctx, d, OperationChamfer, b, op, tools, false, nil, capture)
	if err != nil {
		return nil, false, err
	}
	return out, true, nil
}

// wedgeCorner is a point where three selected edges meet, with the unit directions of the three edges from it.
type wedgeCorner struct {
	at   r3.Vec
	dirs [3]r3.Vec
}

// wedgeCorners lists the points where three selected edges meet as the edges of one octant: each edge's two faces are
// square to the other two edges, behind them at a convex corner and before them at a concave one. ok is false where
// such a corner has an edge shorter than d, or a tool that stops at it: the corner's tool would reach past what the
// wedges' fit checks read.
func wedgeCorners(wedges []wedge, d float64) ([]wedgeCorner, bool) {
	type end struct {
		w         wedge
		dir       r3.Vec
		extension float64
	}
	var points []r3.Vec
	ends := map[r3.Vec][]end{}
	for _, w := range wedges {
		along := w.b.Sub(w.a)
		axis, sign, ok := unitAxis(along.Scale(1 / along.Len()))
		if !ok {
			return nil, false
		}
		for k, p := range []r3.Vec{w.a, w.b} {
			if _, seen := ends[p]; !seen {
				points = append(points, p)
			}
			e := end{w: w, dir: unitVec(axis, sign), extension: w.e0}
			if k == 1 {
				e.dir, e.extension = unitVec(axis, -sign), w.e1
			}
			ends[p] = append(ends[p], e)
		}
	}
	var out []wedgeCorner
	for _, p := range points {
		at := ends[p]
		if len(at) != 3 {
			continue
		}
		octant := true
		for i, e := range at {
			s := -1.0
			if e.w.concave {
				s = 1
			}
			b, c := at[(i+1)%3].dir.Scale(s), at[(i+2)%3].dir.Scale(s)
			octant = octant && (e.w.n1 == b && e.w.n2 == c || e.w.n1 == c && e.w.n2 == b)
		}
		if !octant {
			continue
		}
		for _, e := range at {
			if e.extension == 0 || !(e.w.b.Sub(e.w.a).Len() >= d) {
				return nil, false
			}
		}
		out = append(out, wedgeCorner{at: p, dirs: [3]r3.Vec{at[0].dir, at[1].dir, at[2].dir}})
	}
	return out, true
}

// cornerTool builds the k-th corner's tool: four triangles whose first face is the plane through the three points d
// along two edges from the corner. In distances along the three edges, that face's corners are (d+t, d+t, −2t) and its
// turns, and the fourth point is (d−t)/2 along each. The other three faces then lie inside the three wedges, and the
// whole tool inside what the wedges' fit checks read, since t is at most d/4 and every margin at least d/2. t differs
// from one corner to the next, so that no two tools share a plane.
// A vertex that rounds is published with its distance from the exact point as its bound ([cornerVertex]), which the
// Boolean charges to the result.
func cornerTool(ctx context.Context, d *Document, c wedgeCorner, dmm float64, k int) (*Body, error) {
	t := dmm * (0.25 - float64(k)/256)
	rd, rt := proofarith.FloatRat(dmm), proofarith.FloatRat(t)
	far := new(big.Rat).Add(rd, rt)
	near := new(big.Rat).Mul(big.NewRat(-2, 1), rt)
	apex := new(big.Rat).Mul(big.NewRat(1, 2), new(big.Rat).Sub(rd, rt))
	verts := make([]r3.Vec, 4)
	bound := 0.0
	for i, s := range [][3]*big.Rat{{near, far, far}, {far, near, far}, {far, far, near}, {apex, apex, apex}} {
		p, off := cornerVertex(c, s)
		verts[i], bound = p, math.Max(bound, off)
	}
	tris := [][3]int{{0, 1, 2}, {0, 3, 1}, {1, 3, 2}, {2, 3, 0}}
	// The faces wind outward where the apex is behind the first one.
	if verts[1].Sub(verts[0]).Cross(verts[2].Sub(verts[0])).Dot(verts[3].Sub(verts[0])) > 0 {
		for i := range tris {
			tris[i][1], tris[i][2] = tris[i][2], tris[i][1]
		}
	}
	mesh, err := newOwnedMeshBody(ctx, verts, tris)
	if err != nil {
		return nil, err
	}
	return solidFromMeshSourceBoundary(ctx, d, mesh, d.producerID(ctx), bound, nil)
}

// cornerVertex is the float point nearest s along the corner's three edges from it, and an upper bound on its distance
// from the exact point: the sum of the three coordinates' exact errors, rounded up.
func cornerVertex(c wedgeCorner, s [3]*big.Rat) (r3.Vec, float64) {
	at := [3]float64{c.at.X, c.at.Y, c.at.Z}
	var out [3]float64
	off := new(big.Rat)
	for axis := range out {
		exact := proofarith.FloatRat(at[axis])
		for i, dir := range c.dirs {
			along := [3]float64{dir.X, dir.Y, dir.Z}[axis]
			exact.Add(exact, new(big.Rat).Mul(proofarith.FloatRat(along), s[i]))
		}
		out[axis], _ = exact.Float64()
		diff := new(big.Rat).Sub(proofarith.FloatRat(out[axis]), exact)
		off.Add(off, diff.Abs(diff))
	}
	bound, exact := off.Float64()
	if !exact {
		bound = math.Nextafter(bound, math.Inf(1))
	}
	return r3.NewVec(out[0], out[1], out[2]), bound
}

// wedgeReceiver returns the axis-square mesh the wedge checks read: the held mesh of a faceted solid, or the mesh of an
// exact Boolean result, a brep or stacked record, where that mesh is the body exactly. A plain prism or sweep keeps the
// answers of its own routes.
func wedgeReceiver(ctx context.Context, b *Body) (facetedPayload, bool) {
	switch bodyNode(b).ReadPayload().(type) {
	case facetedPayload:
		return orthogonalOperand(b)
	case brepPayload, stackedPrismPayload:
	default:
		return facetedPayload{}, false
	}
	payload, ok := orthogonalMeshOf(ctx, b)
	if !ok {
		return facetedPayload{}, false
	}
	if _, ok := orthoshell.FacetedPart(payload); !ok {
		return facetedPayload{}, false
	}
	return payload, true
}

// wedgeFits reports whether the wedge's tool cuts the wedge and no more. The tool's box holds nothing of the solid beyond
// the two faces or past the ends, so the part of the solid in the box is the part in the box's quadrant behind both faces,
// and the block d deep behind both faces along the whole edge is solid, so the wedge in it is material to remove.
func wedgeFits(payload facetedPayload, w *wedge, d float64, need wedgeClearance) bool {
	if w.concave {
		return concaveWedgeFits(payload, w, d)
	}
	length := w.b.Sub(w.a).Len()
	lo, hi := wedgeBox(*w, d)
	verts, tris := axisBox(lo, hi)
	inBox, boundBox, err := orthoshell.OverlapVolume(payload.Verts, payload.Tris, verts, tris)
	if err != nil {
		return false
	}
	// The quadrant of the box behind both faces: from the edge d plus the margin back, along the edge only its length.
	back := w.a.Sub(w.n1.Scale(d + w.m)).Sub(w.n2.Scale(d + w.m))
	far := w.b
	qlo, qhi := orderedCorners(back, far)
	qv, qt := axisBox(qlo, qhi)
	inQuadrant, boundQ, err := orthoshell.OverlapVolume(payload.Verts, payload.Tris, qv, qt)
	if err != nil || math.Abs(inBox-inQuadrant) > boundBox+boundQ+1e-9*math.Max(1, inBox) {
		return false
	}
	if need == wedgeBevel {
		return bevelSolid(payload, *w, d)
	}
	// The d by d block behind both faces along the whole edge is wholly solid.
	block := w.a.Sub(w.n1.Scale(d)).Sub(w.n2.Scale(d))
	blo, bhi := orderedCorners(block, w.b)
	bv, bt := axisBox(blo, bhi)
	inBlock, boundB, err := orthoshell.OverlapVolume(payload.Verts, payload.Tris, bv, bt)
	return err == nil && math.Abs(inBlock-d*d*length) <= boundB+1e-9*math.Max(1, d*d*length)
}

// wedgeSteps is the number of steps of the staircase that stands over a wedge's cross-section in bevelSolid.
const wedgeSteps = 32

// bevelSolid reports whether the solid holds all that a convex edge's chamfer removes, so that nothing inside the solid
// reaches the bevel. It reads a staircase prism that covers the wedge with legs d/256 longer than d, which a hole must
// clear by up to a further 1/wedgeSteps of that leg.
func bevelSolid(payload facetedPayload, w wedge, d float64) bool {
	leg := d + d/256
	step := leg / wedgeSteps
	// The cross-section's outline in the distances behind the two faces, from the edge.
	outline := [][2]float64{{0, 0}, {leg, 0}}
	for i := wedgeSteps - 1; i >= 0; i-- {
		height := leg - float64(i)*step
		outline = append(outline, [2]float64{float64(i+1) * step, height}, [2]float64{float64(i) * step, height})
	}
	outline[2][0] = leg
	n := len(outline)
	verts := make([]r3.Vec, 2*n)
	for i, p := range outline {
		at := w.n1.Scale(-p[0]).Add(w.n2.Scale(-p[1]))
		verts[i], verts[n+i] = w.a.Add(at), w.b.Add(at)
	}
	var tris [][3]int
	// Every corner of a staircase is in sight of the edge, so its two ends fan from there.
	for i := 1; i+1 < n; i++ {
		tris = append(tris, [3]int{0, i + 1, i}, [3]int{n, n + i, n + i + 1})
	}
	for i := range n {
		j := (i + 1) % n
		tris = append(tris, [3]int{i, j, n + j}, [3]int{i, n + j, n + i})
	}
	// The faces wind outward where the outline turns counterclockwise seen from the second end.
	if w.n1.Cross(w.n2).Dot(w.b.Sub(w.a)) < 0 {
		for i := range tris {
			tris[i][1], tris[i][2] = tris[i][2], tris[i][1]
		}
	}
	held, bound, err := orthoshell.OverlapVolume(payload.Verts, payload.Tris, verts, tris)
	// The staircase holds its square of wedgeSteps steps a side less the triangle of steps above it.
	volume := step * step * w.b.Sub(w.a).Len() * wedgeSteps * (wedgeSteps + 1) / 2
	return err == nil && math.Abs(held-volume) <= bound+1e-9*math.Max(1, volume)
}

// concaveWedgeFits reports whether the fill of a concave edge's tool adds the wedge and nothing else to the solid. In the
// tool's box, from m behind both faces to d plus m in front of them, the solid fills all that is behind a face and none
// of the (d+m)-square of void in front of both, along the whole edge, and each extension past an end is wholly solid, so
// the tool's end face lies in material, or wholly air. Each region is read cell by cell on its own: a total over the
// box would let a hole behind a face hide material in front of it.
func concaveWedgeFits(payload facetedPayload, w *wedge, d float64) bool {
	length := w.b.Sub(w.a).Len()
	dir := w.b.Sub(w.a).Scale(1 / length)
	corner := func(s, t, u float64) r3.Vec {
		return w.a.Add(w.n1.Scale(s)).Add(w.n2.Scale(t)).Add(dir.Scale(u))
	}
	read := func(lo, hi r3.Vec) (full, empty, ok bool) {
		l, h := orderedCorners(lo, hi)
		v, tr := axisBox(l, h)
		full, empty, err := orthoshell.BoxContent(payload.Verts, payload.Tris, v, tr)
		return full, empty, err == nil
	}
	far := d + w.m
	// Behind the first face, behind the second, and the void square in front of both.
	if full, _, ok := read(corner(-w.m, -w.m, 0), corner(0, far, length)); !ok || !full {
		return false
	}
	if full, _, ok := read(corner(0, -w.m, 0), corner(far, 0, length)); !ok || !full {
		return false
	}
	if _, empty, ok := read(corner(0, 0, 0), corner(far, far, length)); !ok || !empty {
		return false
	}
	// Past each end the box is wholly solid, and the tool runs on into it, or it is wholly air, as it is past a pocket's
	// mouth, and the tool stops flush at the end: the Union of a flush end is the shifted retry's contact
	// (agent-docs/gap-tolerance-design.md §5.2).
	for k, ext := range [][2]float64{{-w.e0, 0}, {length, length + w.e1}} {
		full, empty, ok := read(corner(-w.m, -w.m, ext[0]), corner(far, far, ext[1]))
		switch {
		case !ok:
			return false
		case full:
		case empty:
			if k == 0 {
				w.e0 = 0
			} else {
				w.e1 = 0
			}
		default:
			return false
		}
	}
	return true
}

// orderedCorners returns the componentwise least and greatest of two corners.
func orderedCorners(p, q r3.Vec) (lo, hi r3.Vec) {
	return r3.NewVec(math.Min(p.X, q.X), math.Min(p.Y, q.Y), math.Min(p.Z, q.Z)),
		r3.NewVec(math.Max(p.X, q.X), math.Max(p.Y, q.Y), math.Max(p.Z, q.Z))
}

// orthogonalWedge reads edge e, the k-th of the selection, as a wedge of a chamfer of distance d: a straight convex edge
// along a world axis between two faces whose outward normals are world axes square to it and to each other.
func orthogonalWedge(e *Edge, d float64, k int) (wedge, bool) {
	faces := e.Faces()
	if len(faces) != 2 {
		return wedge{}, false
	}
	a, b := e.Start().Position().Value, e.End().Position().Value
	dir := b.Sub(a)
	axis, _, ok := unitAxis(dir.Scale(1 / dir.Len()))
	if !ok || !(dir.Len() > 0) {
		return wedge{}, false
	}
	mid := a.Add(dir.Scale(0.5))
	var normals [2]r3.Vec
	for i, f := range faces {
		n, err := f.NormalAt(mid)
		if err != nil {
			return wedge{}, false
		}
		ax, sign, ok := unitAxis(n.Value)
		if !ok || ax == axis {
			return wedge{}, false
		}
		normals[i] = unitVec(ax, sign)
	}
	if normals[0].Dot(normals[1]) != 0 {
		return wedge{}, false
	}
	// Margins from half of d to d, distinct across the selection and across a tool's three, so a tool's faces are well
	// clear of the solid's and never in a plane of another tool's.
	margin := func(i int) float64 { return d * (0.5 + float64(i)/(2*3*maxWedgeEdges)) }
	return wedge{
		a: a, b: b, n1: normals[0], n2: normals[1],
		m: margin(3*k + 1), e0: margin(3*k + 2), e1: margin(3*k + 3), concave: !e.IsConvex(),
	}, true
}

// unitVec is the unit vector along axis with the sign.
func unitVec(axis int, sign float64) r3.Vec {
	var c [3]float64
	c[axis] = sign
	return r3.NewVec(c[0], c[1], c[2])
}

// wedgeBox is the axis-aligned box that holds the wedge's tool: from d plus the margin behind each face to the margin
// beyond it, and from the margin before the edge's start to the margin past its end.
func wedgeBox(w wedge, d float64) (lo, hi r3.Vec) {
	dir := w.b.Sub(w.a)
	dir = dir.Scale(1 / dir.Len())
	if w.concave {
		return orderedCorners(w.a.Sub(dir.Scale(w.e0)).Sub(w.n1.Scale(w.m)).Sub(w.n2.Scale(w.m)),
			w.b.Add(dir.Scale(w.e1)).Add(w.n1.Scale(d+w.m)).Add(w.n2.Scale(d+w.m)))
	}
	p := w.a.Sub(dir.Scale(w.e0)).Add(w.n1.Scale(w.m)).Add(w.n2.Scale(w.m))
	q := w.b.Add(dir.Scale(w.e1)).Sub(w.n1.Scale(d + w.m)).Sub(w.n2.Scale(d + w.m))
	return orderedCorners(p, q)
}

// axisBox is the closed outward triangle mesh of the box from lo to hi.
func axisBox(lo, hi r3.Vec) ([]r3.Vec, [][3]int) {
	v := []r3.Vec{
		{X: lo.X, Y: lo.Y, Z: lo.Z}, {X: hi.X, Y: lo.Y, Z: lo.Z}, {X: hi.X, Y: hi.Y, Z: lo.Z}, {X: lo.X, Y: hi.Y, Z: lo.Z},
		{X: lo.X, Y: lo.Y, Z: hi.Z}, {X: hi.X, Y: lo.Y, Z: hi.Z}, {X: hi.X, Y: hi.Y, Z: hi.Z}, {X: lo.X, Y: hi.Y, Z: hi.Z},
	}
	var tris [][3]int
	for _, q := range [][4]int{{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4}, {3, 7, 6, 2}, {0, 4, 7, 3}, {1, 2, 6, 5}} {
		tris = append(tris, [3]int{q[0], q[1], q[2]}, [3]int{q[0], q[2], q[3]})
	}
	return v, tris
}

// buildWedgeTool extrudes the wedge's tool: the triangle in the plane square to the edge with legs along the two faces'
// normals, from m1 and m2 past the faces to the chamfer plane's reach d plus the margin behind them, swept along the
// edge from e0 before its start to e1 past its end.
func buildWedgeTool(ctx context.Context, d *Document, w wedge, dmm float64) (*Body, error) {
	dir := w.b.Sub(w.a)
	length := dir.Len()
	dir = dir.Scale(1 / length)
	origin := w.a.Sub(dir.Scale(w.e0))
	frame, err := r3.NewFrame(origin, w.n1, w.n2)
	if err != nil {
		return nil, fmt.Errorf(`%w: a chamfer wedge's plane is degenerate: %s`, ErrDegenerate, err)
	}
	world := sketch.NewWorld()
	pl, err := world.CreatePlaneFromFrame(frame)
	if err != nil {
		return nil, err
	}
	s, err := world.CreateSketch(pl)
	if err != nil {
		return nil, err
	}
	corners := [][2]float64{{w.m, w.m}, {w.m, -dmm - w.m}, {-dmm - w.m, w.m}}
	if w.concave {
		corners = [][2]float64{{-w.m, -w.m}, {dmm + w.m, -w.m}, {-w.m, dmm + w.m}}
	}
	points := make([]*sketch.Point, len(corners))
	for i, c := range corners {
		points[i] = s.CreatePoint(c[0], c[1])
		s.Fix(points[i])
	}
	for i := range points {
		s.CreateLine(points[i], points[(i+1)%len(points)])
	}
	if _, err := s.Solve(ctx); err != nil {
		return nil, err
	}
	way := Along
	if frame.N().Dot(dir) < 0 {
		way = Against
	}
	return extrudeTool(ctx, d, s, s.Profiles()[0], Distance{D: units.Millimeters(length + w.e0 + w.e1), Dir: way}, extrudeSettings{})
}
