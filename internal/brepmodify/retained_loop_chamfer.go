package brepmodify

import (
	"context"
	"errors"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/chaintol"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/retainedblend"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/triangulation"
)

// RetainedLoopChamfer chamfers whole boundary loops of a retained planar face of a mesh Boolean result when the
// per-edge retained routes cannot: a loop whose corners are not tangent, such as a window of two lines and two
// arcs, or a loop mixed with others. Every loop is a closed chain of straight edges and circular arcs, or one
// circle, and every wall beside it is a retained plane normal to the face or a retained cylinder whose axis is
// normal to it. Each wall descends from the face, so the chamfer removes material.
//
// Each loop is cut from the body by a polyhedral cutter held exactly as a mesh solid, the way cutRims cuts
// a free-form rim with a lofted one. At depth s below the face the cutter's boundary is the loop moved by d - s into
// the face's material, a mitre at every corner, so the bevel is 45° and meets the wall at depth d. The cutter steps
// through cutterLayers sections, so at a corner joining a line and an arc the bevel patches meet along short straight
// rulings where the exact patches meet along a conic; the departure is a few microns for a millimetre setback. A
// lofted two-section cutter is not used: its twisted arc cells carry a facet bound that the Boolean's rim rule
// amplifies into the body's bound. The result is a Boolean Cut: faceted, with the Cut's own readings.
//
// It reports false, leaving the other routes in charge, for any receiver or selection it does not recognise.
// A recognised selection whose setback cannot be cut is refused as ErrUnsupported (the setback reaches the far end
// of a wall) or ErrDegenerate (the setback empties a loop, or crosses it over itself).
func RetainedLoopChamfer(ctx context.Context, env topo.Env, hooks Hooks, body *topo.Body, edges []*topo.Edge,
	d, dDelta float64, asym *Asymmetric) (Result, bool, error) {
	return loopChamfer(ctx, env, hooks, body, edges, d, dDelta, asym, false)
}

// loopChamfer is RetainedLoopChamfer. With slant it also takes the walls that slantedWall reads.
func loopChamfer(ctx context.Context, env topo.Env, hooks Hooks, body *topo.Body, edges []*topo.Edge,
	d, dDelta float64, asym *Asymmetric, slant bool) (Result, bool, error) {
	_, isFaceted := body.Payload.(facetedrecord.Payload)
	if !isFaceted || !body.Solid || asym != nil || dDelta != 0 ||
		!(d > 0) || len(edges) == 0 {
		return Result{}, false, nil
	}
	loops, ok := readChamferLoops(body, edges, slant)
	if !ok {
		return Result{}, false, nil
	}
	// A circle is a loop the retained rim route builds exactly, and a cutter of a large circle needs more chord
	// cells than a loft allows. Circles are chamfered first by that route, and the loops of lines and arcs are cut
	// from its result.
	var rims, rest []*topo.Edge
	var chains []*chamferLoop
	for _, l := range loops {
		if !l.circle {
			chains = append(chains, l)
		}
	}
	if len(chains) == 0 {
		return Result{}, false, nil
	}
	for _, e := range edges {
		if _, ok := e.Curve.(surfacegeom.Circle3); ok {
			rims = append(rims, e)
		} else {
			rest = append(rest, e)
		}
	}
	used := 0
	if len(rims) > 0 {
		fp, _, err := facetedrecord.SettledNear(ctx, body, facetedrecord.NearBlend(body, rims, d))
		if err != nil {
			return Result{}, true, err
		}
		node, recognized, err := retainedblend.Chamfer(ctx, env, body, fp, rims, d, dDelta, nil)
		if err != nil || !recognized {
			if err == nil {
				err = fmt.Errorf("%w: the retained rim route does not take the circles beside the loops", decaderr.ErrUnsupported)
			}
			return Result{}, true, err
		}
		used = 1
		body = node
		if edges, ok = carriedEdges(body, rest); !ok {
			return Result{}, true, fmt.Errorf("%w: the rim chamfer moved the edges of the loops beside it",
				decaderr.ErrUnsupported)
		}
		if chains, ok = readChamferLoops(body, edges, slant); !ok {
			return Result{}, true, fmt.Errorf("%w: the rim chamfer left the loops beside it unreadable",
				decaderr.ErrUnsupported)
		}
	} else {
		chains = loops
	}
	for _, l := range chains {
		if err := l.fits(d); err != nil {
			return Result{}, true, err
		}
		l.size = d
		if err := l.readEaten(ctx, d); err != nil {
			return Result{}, true, err
		}
		if err := l.wallsSettled(ctx, body, d); err != nil {
			return Result{}, true, err
		}
	}
	if err := ctx.Err(); err != nil {
		return Result{}, true, err
	}
	out, spent, err := cutLoops(ctx, env, hooks, body, chains, d, used)
	if err != nil {
		return Result{}, true, err
	}
	return Result{Body: out, Span: used + spent}, true, nil
}

// carriedEdges finds in body the edges of old, which an earlier chamfer left where they were: the edge with the same
// ends, in either order, and the same kind of curve.
func carriedEdges(body *topo.Body, old []*topo.Edge) ([]*topo.Edge, bool) {
	all := topobuild.Edges(body)
	out := make([]*topo.Edge, 0, len(old))
	at := func(a, b r3.Vec) bool { return a.Sub(b).Len() <= 1e-9 }
	for _, e := range old {
		var found *topo.Edge
		for _, c := range all {
			if c.Start == nil || c.End == nil || fmt.Sprintf("%T", c.Curve) != fmt.Sprintf("%T", e.Curve) {
				continue
			}
			same := at(c.Start.Position, e.Start.Position) && at(c.End.Position, e.End.Position) ||
				at(c.Start.Position, e.End.Position) && at(c.End.Position, e.Start.Position)
			if !same {
				continue
			}
			if found != nil {
				return nil, false
			}
			found = c
		}
		if found == nil {
			return nil, false
		}
		out = append(out, found)
	}
	return out, true
}

// pt2 is a point or vector in a face's plane.
type pt2 struct{ x, y float64 }

func (a pt2) add(b pt2) pt2       { return pt2{a.x + b.x, a.y + b.y} }
func (a pt2) sub(b pt2) pt2       { return pt2{a.x - b.x, a.y - b.y} }
func (a pt2) scale(s float64) pt2 { return pt2{a.x * s, a.y * s} }
func (a pt2) dot(b pt2) float64   { return a.x*b.x + a.y*b.y }
func (a pt2) cross(b pt2) float64 { return a.x*b.y - a.y*b.x }
func (a pt2) len() float64        { return math.Hypot(a.x, a.y) }
func (a pt2) unit() pt2           { return a.scale(1 / a.len()) }
func (a pt2) dist(b pt2) float64  { return a.sub(b).len() }
func (a pt2) leftNormal() pt2     { return pt2{-a.y, a.x} }

// loopSeg is one segment of a loop in walk order: a line from p0 to p1, or a circular arc about c of radius r from p0
// to p1, counter-clockwise when ccw.
type loopSeg struct {
	arc    bool
	p0, p1 pt2
	c      pt2
	r      float64
	ccw    bool
	// held marks a chord of an unselected edge's held mesh chain, read for a polygon alone: no cutter meets it.
	held bool
	// wall is the wall beside a line where that is not a retained plane normal to the face.
	wall loopWall
}

// chamferLoop is one selected loop of a planar face, read into the face's own plane.
type chamferLoop struct {
	segs []loopSeg
	// circle is set for a loop that is one full circle, whose only segment holds the centre and radius.
	circle bool
	// outer is set for the face's outer boundary, whose material lies inside the loop.
	outer bool
	// materialLeft is set when the face's material lies to the left of the walk.
	materialLeft bool
	// origin, u, v and n are the face's frame: n points out of the material.
	origin, u, v, n r3.Vec
	// depth is the smallest distance from the face to the far end of the loop's walls.
	depth float64
	// exact is set for a receiver whose faces carry their own exact surfaces and no retained tags, a prism.
	exact bool
	// face is the face the loop bounds, and edges[i] the edge segs[i] was read from, for the partial route's clearance
	// gate. The chords of one held chain share an edge.
	face  *topo.Face
	edges []*topo.Edge
	// relief is the radius of the disc about a concave run end's corner that the partial route's end clip also takes
	// from the cutter (endClipMesh), zero for none.
	relief float64
	// sagitta is the partial route's cutter chord sagitta on a finer retry (cutRunsFinerOnce), 0 for partialSagitta.
	sagitta float64
	// size is the setback, for the sections of a loop with a slanted wall (shift), and eaten the segments its sections use
	// up (readEaten). wallBound is how far the loop's held walls move the bevel from its true place (wallsSettled).
	// out moves every segment of a band's far section further out of the material (farSection).
	size      float64
	eaten     []eatenSeg
	wallBound float64
	out       float64
}

// chordSagitta is how far a chord of the partial route's cutter arcs may lie inside its circle, in millimetres.
func (l *chamferLoop) chordSagitta() float64 {
	if l.sagitta > 0 {
		return l.sagitta
	}
	return partialSagitta
}

// loopReading tells readChamferLoop which edges of a loop a cutter serves, for a loop of which only some are chamfered.
// A selected edge and the edge beside it must be exact lines or arcs between the face and a wall normal to it; any
// other edge is read for the loop's polygon alone, a held chain's chords for an edge of no exact curve.
type loopReading struct {
	selected map[*topo.Edge]bool
	// held reads the mesh chain of the face's boundary between an edge's end points.
	held *heldFace
}

// to2 reads a point of the face's plane.
func (l *chamferLoop) to2(p r3.Vec) pt2 {
	q := p.Sub(l.origin)
	return pt2{q.Dot(l.u), q.Dot(l.v)}
}

// to3 lifts a point of the face's plane to height h above the face along n.
func (l *chamferLoop) to3(p pt2, h float64) r3.Vec {
	return l.origin.Add(l.u.Scale(p.x)).Add(l.v.Scale(p.y)).Add(l.n.Scale(h))
}

// loopEps is how far from exactly normal a wall may lean and still count as normal: the retained tags are exact, so
// only the rounding of their normalisation is allowed.
const loopEps = 1e-12

// readChamferLoops reads edges as whole loops of retained planar faces. It reports false unless every edge lies in a
// whole selected loop of one face, every loop is a chain of lines and arcs or one circle, and every wall is a
// retained plane or cylinder normal to the face on the descending side, or with slant a wall that slantedWall reads.
func readChamferLoops(body *topo.Body, edges []*topo.Edge, slant bool) ([]*chamferLoop, bool) {
	selected := make(map[*topo.Edge]bool, len(edges))
	for _, e := range edges {
		selected[e] = true
	}
	var walls *topo.Body
	if slant {
		walls = body
	}
	var loops []*chamferLoop
	covered := map[*topo.Edge]bool{}
	for _, f := range topobuild.Faces(body) {
		plane, ok := f.Surface.(surfacegeom.Plane)
		if !ok || !retainedTag(f) {
			continue
		}
		for _, loop := range f.Loops {
			all, some := true, false
			for _, ce := range loop.CoEdges {
				all = all && selected[ce.Edge]
				some = some || selected[ce.Edge]
			}
			// A wall that meets the face holds some selected edges in a loop of its own; that loop is not selected.
			if !some || !all {
				continue
			}
			l, ok := readLoopWalls(walls, f, plane, loop, false, nil)
			if !ok {
				return nil, false
			}
			for _, ce := range loop.CoEdges {
				if covered[ce.Edge] {
					return nil, false
				}
				covered[ce.Edge] = true
			}
			loops = append(loops, l)
		}
	}
	if len(covered) != len(selected) {
		return nil, false
	}
	return loops, len(loops) > 0
}

// retainedTag reports whether f carries a retained tag read as the surface itself.
func retainedTag(f *topo.Face) bool {
	return f != nil && f.RetainedTag && f.TagDeparture == 0 && f.AxialDelta == 0 && retainedblend.TagIsRecord(f)
}

// readChamferLoop reads loop of the planar face f. A nil reading serves every edge of the loop.
func readChamferLoop(f *topo.Face, plane surfacegeom.Plane, loop *topo.Loop, exact bool,
	reading *loopReading) (*chamferLoop, bool) {
	return readLoopWalls(nil, f, plane, loop, exact, reading)
}

// readLoopWalls is readChamferLoop that, with a body, also takes beside a straight edge any plane wall that slantedWall
// reads in it.
func readLoopWalls(body *topo.Body, f *topo.Face, plane surfacegeom.Plane, loop *topo.Loop, exact bool,
	reading *loopReading) (*chamferLoop, bool) {
	n := plane.Frame.N()
	if f.Reversed {
		n = n.Scale(-1)
	}
	n, ok := n.Normalize()
	if !ok {
		return nil, false
	}
	u, ok := plane.Frame.U().Sub(n.Scale(plane.Frame.U().Dot(n))).Normalize()
	if !ok {
		return nil, false
	}
	l := &chamferLoop{exact: exact, outer: loop.Outer, origin: plane.Frame.Origin(), u: u, v: n.Cross(u), n: n, face: f}
	l.depth = math.Inf(1)
	for i, ce := range loop.CoEdges {
		e := ce.Edge
		if e == nil || e.Start == nil || e.End == nil {
			return nil, false
		}
		var slant loopWall
		exactEdge := reading == nil || reading.serves(loop, i)
		if exactEdge {
			// A prism's cap edge always meets its wall at a right angle. There e.Convex is only the rim's 2D turn, which
			// a concave circular wall clears, so the exact route does not require it.
			if (!e.Convex && !exact) || len(e.Faces) != 2 {
				return nil, false
			}
			wall := e.Faces[0]
			if wall == f {
				wall = e.Faces[1]
			}
			depth, ok := l.wallDepth(wall)
			if !ok && body != nil {
				slant, depth, ok = l.slantedWall(body, wall, e)
			}
			if !ok {
				return nil, false
			}
			l.depth = min(l.depth, depth)
		}
		from, to := e.Start.Position, e.End.Position
		if !ce.Forward {
			from, to = to, from
		}
		before := len(l.segs)
		switch c := e.Curve.(type) {
		case surfacegeom.Line3:
			l.segs = append(l.segs, loopSeg{p0: l.to2(from), p1: l.to2(to), wall: slant})
		case surfacegeom.Arc3:
			r, err := c.Radius.In(units.Millimeter)
			axis, ok := c.Axis.Normalize()
			if err != nil || !ok || !(r > 0) || math.Abs(axis.Dot(n)) < 1-loopEps {
				return nil, false
			}
			ccw := axis.Dot(n) > 0
			if !ce.Forward {
				ccw = !ccw
			}
			l.segs = append(l.segs, loopSeg{arc: true, p0: l.to2(from), p1: l.to2(to), c: l.to2(c.Center), r: r, ccw: ccw})
		case surfacegeom.Circle3:
			r, err := c.Radius.In(units.Millimeter)
			axis, ok := c.Axis.Normalize()
			if err != nil || !ok || !(r > 0) || len(loop.CoEdges) != 1 || math.Abs(axis.Dot(n)) < 1-loopEps {
				return nil, false
			}
			l.circle = true
			l.segs = append(l.segs, loopSeg{arc: true, p0: l.to2(from), p1: l.to2(from), c: l.to2(c.Center), r: r,
				ccw: (axis.Dot(n) > 0) == ce.Forward})
		default:
			if slant.held != nil {
				// The edge lies in the face and in a flat wall, so it is straight.
				l.segs = append(l.segs, loopSeg{p0: l.to2(from), p1: l.to2(to), wall: slant})
				break
			}
			if exactEdge {
				return nil, false
			}
			chain, ok := reading.held.chain(loop, from, to)
			if !ok {
				return nil, false
			}
			for k := 0; k+1 < len(chain); k++ {
				l.segs = append(l.segs, loopSeg{p0: l.to2(chain[k]), p1: l.to2(chain[k+1]), held: true})
			}
		}
		for range len(l.segs) - before {
			l.edges = append(l.edges, e)
		}
	}
	if len(l.segs) == 0 || math.IsInf(l.depth, 1) {
		return nil, false
	}
	if !l.circle && !l.closes() {
		return nil, false
	}
	for i, s := range l.segs {
		// A corner of an arc's cone and a bevel of another slope runs along no path the layers bound.
		next := l.segs[(i+1)%len(l.segs)]
		if s.wall.lean != next.wall.lean && (s.arc || next.arc || touches(s, next)) ||
			s.arc && next.wall.held != nil || next.arc && s.wall.held != nil {
			return nil, false
		}
	}
	l.materialLeft = l.outer == (l.signedArea() > 0)
	if l.circle {
		// A circle walked counter-clockwise has its inside on the left.
		l.materialLeft = l.outer == l.segs[0].ccw
	}
	return l, true
}

// closes reports whether each segment ends where the next begins.
func (l *chamferLoop) closes() bool {
	for i, s := range l.segs {
		next := l.segs[(i+1)%len(l.segs)]
		if s.p1.dist(next.p0) > 1e-6 {
			return false
		}
	}
	return true
}

// signedArea is the loop's area, positive when it runs counter-clockwise, with each arc taken as its true curve.
func (l *chamferLoop) signedArea() float64 {
	area := 0.0
	for _, s := range l.segs {
		area += s.p0.cross(s.p1) / 2
		if s.arc {
			// The arc's segment between its chord and itself.
			theta := s.sweep()
			sign := 1.0
			if !s.ccw {
				sign = -1
			}
			area += sign * s.r * s.r * (theta - math.Sin(theta)) / 2
		}
	}
	return area
}

// sweep is the unsigned angle an arc turns through.
func (s loopSeg) sweep() float64 {
	a0, a1 := math.Atan2(s.p0.y-s.c.y, s.p0.x-s.c.x), math.Atan2(s.p1.y-s.c.y, s.p1.x-s.c.x)
	theta := a1 - a0
	if !s.ccw {
		theta = -theta
	}
	for theta < 0 {
		theta += 2 * math.Pi
	}
	for theta >= 2*math.Pi {
		theta -= 2 * math.Pi
	}
	return theta
}

// isNormalTo reports whether the vector w is perpendicular to the unit vector n up to rounding.
func isNormalTo(w, n r3.Vec) bool {
	u, ok := w.Normalize()
	return ok && math.Abs(u.Dot(n)) <= loopEps
}

// wallDepth reads the wall beside a loop edge: a retained plane normal to the face or a retained cylinder whose axis
// is normal to it. It returns how far the wall reaches below the face.
func (l *chamferLoop) wallDepth(wall *topo.Face) (float64, bool) {
	if !l.exact && !retainedTag(wall) {
		return 0, false
	}
	switch s := wall.Surface.(type) {
	case surfacegeom.Plane:
		if !isNormalTo(s.Frame.N(), l.n) {
			return 0, false
		}
	case surfacegeom.Cylinder:
		axis, ok := s.Axis.Normalize()
		if !ok || math.Abs(axis.Dot(l.n)) < 1-loopEps {
			return 0, false
		}
	default:
		return 0, false
	}
	lowest := 0.0
	for _, loop := range wall.Loops {
		for _, ce := range loop.CoEdges {
			for _, v := range []*topo.Vertex{ce.Edge.Start, ce.Edge.End} {
				if v == nil {
					return 0, false
				}
				lowest = min(lowest, v.Position.Sub(l.origin).Dot(l.n))
			}
		}
	}
	return -lowest, lowest < 0
}

// fits refuses a setback that reaches the far end of a wall.
func (l *chamferLoop) fits(d float64) error {
	if d >= l.depth {
		return fmt.Errorf(`%w: the chamfer of %.6g mm reaches the far end of a %.6g mm wall`,
			decaderr.ErrUnsupported, d, l.depth)
	}
	return nil
}

// offsetCurve is a segment moved sideways: a line through p along the unit direction dir, or a circle.
type offsetCurve struct {
	arc    bool
	p, dir pt2
	c      pt2
	r      float64
}

// toward reports whether the material of an arc segment lies toward its centre.
func (l *chamferLoop) toward(s loopSeg) bool { return l.materialLeft == s.ccw }

// materialNormal is the unit direction into the face's material at the point p of the segment s.
func (l *chamferLoop) materialNormal(s loopSeg, p pt2) pt2 {
	if s.arc {
		out := p.sub(s.c).unit()
		if l.toward(s) {
			return out.scale(-1)
		}
		return out
	}
	m := s.p1.sub(s.p0).unit().leftNormal()
	if !l.materialLeft {
		m = m.scale(-1)
	}
	return m
}

// tangent is the unit walking direction of s at p.
func tangent(s loopSeg, p pt2) pt2 {
	if !s.arc {
		return s.p1.sub(s.p0).unit()
	}
	t := p.sub(s.c).unit().leftNormal()
	if !s.ccw {
		t = t.scale(-1)
	}
	return t
}

// moved is s moved by t into the face's material.
func (l *chamferLoop) moved(s loopSeg, t float64) (offsetCurve, error) {
	if !s.arc {
		m := l.materialNormal(s, s.p0)
		return offsetCurve{p: s.p0.add(m.scale(t)), dir: s.p1.sub(s.p0).unit()}, nil
	}
	r := s.r + t
	if l.toward(s) {
		r = s.r - t
	}
	if !(r > 0) {
		return offsetCurve{}, fmt.Errorf(`%w: a chamfer of %.6g mm empties a circular wall of radius %.6g mm`,
			decaderr.ErrDegenerate, math.Abs(t), s.r)
	}
	return offsetCurve{arc: true, c: s.c, r: r}, nil
}

// intersect lists where two offset curves meet.
func intersect(a, b offsetCurve) []pt2 {
	switch {
	case !a.arc && !b.arc:
		den := a.dir.cross(b.dir)
		if math.Abs(den) < 1e-12 {
			return nil
		}
		s := b.p.sub(a.p).cross(b.dir) / den
		return []pt2{a.p.add(a.dir.scale(s))}
	case !a.arc && b.arc:
		return lineCircle(a, b)
	case a.arc && !b.arc:
		return lineCircle(b, a)
	}
	d := b.c.sub(a.c)
	dist := d.len()
	if dist < 1e-12 || dist > a.r+b.r || dist < math.Abs(a.r-b.r) {
		// Circles that miss by rounding still touch: take the tangent point.
		if dist < 1e-12 {
			return nil
		}
		slack := 1e-9 * (a.r + b.r)
		if dist-(a.r+b.r) < slack && math.Abs(a.r-b.r)-dist < slack {
			return []pt2{a.c.add(d.scale(a.r / dist))}
		}
		return nil
	}
	x := (dist*dist + a.r*a.r - b.r*b.r) / (2 * dist)
	h := math.Sqrt(math.Max(0, a.r*a.r-x*x))
	dir := d.scale(1 / dist)
	mid := a.c.add(dir.scale(x))
	return []pt2{mid.add(dir.leftNormal().scale(h)), mid.sub(dir.leftNormal().scale(h))}
}

func lineCircle(line, circle offsetCurve) []pt2 {
	f := line.p.sub(circle.c)
	b := f.dot(line.dir)
	disc := b*b - (f.dot(f) - circle.r*circle.r)
	if disc < 0 {
		if -disc > 1e-9*circle.r*circle.r {
			return nil
		}
		disc = 0
	}
	root := math.Sqrt(disc)
	return []pt2{line.p.add(line.dir.scale(-b + root)), line.p.add(line.dir.scale(-b - root))}
}

// touchSine is the sine of the turn under which two segments count as tangent where they meet.
const touchSine = 1e-9

// turnSine is the sine of the turn between the unit directions a and b. Every reading against touchSine or
// minStraightTurn takes it: the conversions keep the products from fusing, so swapping a and b changes no bit.
func turnSine(a, b pt2) float64 { return math.Abs(float64(a.x*b.y) - float64(a.y*b.x)) }

// touches reports whether prev and next meet in a tangent junction, whose offset corner moves straight along the normal
// of prev. Where they turn by a sine under touchSine, that corner leaves the offset of next, and the true mitre, by
// no more than the setback times that sine each.
func touches(prev, next loopSeg) bool {
	tin, tout := tangent(prev, next.p0), tangent(next, next.p0)
	return turnSine(tin, tout) < touchSine && tin.dot(tout) > 0
}

// corner is where the segments before and after v, each moved by t into the material, meet: the mitre of the offset.
func (l *chamferLoop) corner(prev, next loopSeg, t float64) (pt2, error) {
	v := next.p0
	mIn := l.materialNormal(prev, v)
	if touches(prev, next) {
		// A tangent junction: the offset curves touch where the normals agree.
		return v.add(mIn.scale(l.shift(prev, t))), nil
	}
	a, err := l.moved(prev, l.shift(prev, t))
	if err != nil {
		return pt2{}, err
	}
	b, err := l.moved(next, l.shift(next, t))
	if err != nil {
		return pt2{}, err
	}
	best, bestDist := pt2{}, math.Inf(1)
	for _, p := range intersect(a, b) {
		if dist := p.dist(v); dist < bestDist {
			best, bestDist = p, dist
		}
	}
	far := max(math.Abs(l.shift(prev, t)), math.Abs(l.shift(next, t)))
	if math.IsInf(bestDist, 1) || bestDist > maxMitre*far+1e-9 {
		return pt2{}, fmt.Errorf(`%w: a chamfer of %.6g mm leaves a loop corner with no mitre`, decaderr.ErrDegenerate,
			math.Abs(t))
	}
	return best, nil
}

// section is a loop moved by t, ready to sketch.
type section struct {
	// points[i] is where segment i begins; the last segment ends at points[0].
	points []pt2
	// radii[i] is segment i's moved radius.
	radii []float64
}

// sectionAt moves the loop by t into the material.
func (l *chamferLoop) sectionAt(t float64) (section, error) {
	if l.circle {
		c, err := l.moved(l.segs[0], t)
		return section{points: []pt2{l.segs[0].c}, radii: []float64{c.r}}, err
	}
	if len(l.eaten) > 0 && t >= l.eaten[0].t {
		return l.eatenSection(t)
	}
	n := len(l.segs)
	sec := section{points: make([]pt2, n), radii: make([]float64, n)}
	for i, s := range l.segs {
		p, err := l.corner(l.segs[(i+n-1)%n], s, t)
		if err != nil {
			return section{}, err
		}
		sec.points[i] = p
		sec.radii[i] = l.movedRadius(s, t)
	}
	// A moved loop must keep its sense: a segment that has flipped end for end means the setback ate the segment.
	for i, s := range l.segs {
		a, b := sec.points[i], sec.points[(i+1)%n]
		if s.arc {
			continue
		}
		if b.sub(a).dot(s.p1.sub(s.p0)) <= 0 {
			return section{}, l.consumed(t)
		}
	}
	return sec, nil
}

// movedRadius is the radius of the arc segment s in the section at t, and 0 for a line.
func (l *chamferLoop) movedRadius(s loopSeg, t float64) float64 {
	switch {
	case !s.arc:
		return 0
	case l.toward(s):
		return s.r - l.shift(s, t)
	}
	return s.r + l.shift(s, t)
}

// consumed refuses the section at t for a straight segment it leaves no length.
func (l *chamferLoop) consumed(t float64) error {
	return fmt.Errorf(`%w: a chamfer of %.6g mm consumes a straight edge of its loop`, decaderr.ErrDegenerate, math.Abs(t))
}

// cutLoops cuts every loop from body with a cutter that reaches cutterOvershoot·d past the face and past the bevel's
// far end, under producer identities from env.Ref+first on. It returns the body and how many identities it used.
func cutLoops(ctx context.Context, env topo.Env, hooks Hooks, body *topo.Body, loops []*chamferLoop, d float64,
	first int) (*topo.Body, int, error) {
	// Every loop's cutter is built before any Cut.
	meshes := make([]cutterMesh, len(loops))
	for i, l := range loops {
		mesh, err := l.cutterMesh(ctx, d, cutterOvershoot*d, 0, 0)
		if err != nil {
			return nil, 0, err
		}
		meshes[i] = mesh
	}
	meshes, target, err := resolveCutters(ctx, env, hooks, body, loops, d, meshes)
	if err != nil {
		return nil, 0, err
	}
	// refusals[i] is the feature that stands in loop i's cutter. Where only clearCutter's second reading cleared a loop,
	// standing keeps the whole cutter and refused the refusal it stands under.
	refusals, refused := make([]error, len(loops)), make([]error, len(loops))
	standing := slices.Clone(meshes)
	anyRescued := false
	for i, l := range loops {
		mesh, rescued, blocked, err := l.clearCutter(ctx, body, meshes[i], d, target)
		if err != nil {
			return nil, 0, err
		}
		meshes[i] = mesh
		if rescued {
			anyRescued, refused[i] = true, blocked
			continue
		}
		standing[i], refusals[i], refused[i] = mesh, blocked, blocked
	}
	out, used, err := applyCutters(ctx, env, hooks, body, meshes, refusals, first)
	if err != nil && anyRescued && ctx.Err() == nil {
		// A narrower cutter whose Cut fails must not lose the body the whole one builds.
		return applyCutters(ctx, env, hooks, body, standing, refused, first)
	}
	return out, used, err
}

// applyCutters is cutLoops' Cuts. A non-nil refusal is left on the result for Document.Verify.
func applyCutters(ctx context.Context, env topo.Env, hooks Hooks, body *topo.Body, meshes []cutterMesh,
	refusals []error, first int) (*topo.Body, int, error) {
	used := 0
	next := func() topo.Env {
		step := topo.Env{Doc: env.Doc, Ref: env.Ref + provenance.Producer(first+used), Alloc: env.Alloc}
		used++
		return step
	}
	out := body
	var warnings opdiagnostic.CompositeSummaries
	var checks cutterChecks
	for _, blocked := range refusals {
		if blocked != nil {
			checks.add(func(context.Context) error { return blocked })
		}
	}
	var planes []topo.SplitPlane
	moved := false
	for _, mesh := range meshes {
		cutter, err := hooks.MeshSolid(ctx, next(), mesh.verts, mesh.tris, mesh.bound, mesh.rims)
		if err != nil {
			return nil, used, fmt.Errorf("%w: the loop chamfer's cutter: %v", decaderr.ErrUnsupported, err)
		}
		checks.carry(cutter)
		// The cutter's facets enter the result's bound with their own bound, so
		// the Cut allows it past the chain-depth gate.
		known := meshbool.SplitSurfaces{}
		addSplitSurfaces(known, cutter, mesh.rims)
		planes = append(planes, bevelPlanes(cutter, mesh.rims)...)
		cutCtx := allowCoarse(meshbool.WithSplitSurfaces(ctx, known), out)
		cutCtx = chaintol.With(cutCtx, max(chaintol.Of(cutCtx), mesh.bound))
		if out, err = hooks.Boolean(cutCtx, meshbool.OpCut, next(), out, cutter); err != nil {
			return nil, used, err
		}
		checks.carry(out)
		warnings.Add(out.OperationWarnings, 0)
		moved = moved || cutMoved(out)
	}
	if !moved {
		out.SplitPlanes = planes
	}
	checks.finish(out, body.Volume.Value.Base(), "loop chamfer")
	out.OperationWarnings = warnings.Records()
	return out, used, ctx.Err()
}

// resolveCutters picks the cutters' resolution before any Cut. It keeps the default ones when the Cut's chain-depth
// gate admits them all. A receiver held finer than a default cutter (small rounds beside a small bore) gets cutters
// built within its own mesh bound, so the result is not held coarser than the receiver. Where no such cutter can be
// built (its layers or triangles pass their ceilings), the default ones stand and the Cut allows their bound. It also
// returns the target the cutters were built for, 0 for the default ones.
func resolveCutters(ctx context.Context, env topo.Env, hooks Hooks, body *topo.Body, loops []*chamferLoop, d float64,
	coarse []cutterMesh) ([]cutterMesh, float64, error) {
	fp, ok := body.Payload.(facetedrecord.Payload)
	if !ok {
		return coarse, 0, nil
	}
	target := max(chaintol.Of(ctx), fp.MeshBound)
	if target <= 0 {
		return coarse, 0, nil
	}
	allowance := target
	if hooks.ChainTol != nil {
		allowance = max(allowance, hooks.ChainTol(env))
	}
	if admitted(ctx, body, coarse, allowance) {
		return coarse, 0, nil
	}
	fine := make([]cutterMesh, len(loops))
	for i, l := range loops {
		mesh, err := l.cutterMesh(ctx, d, cutterOvershoot*d, 0, target)
		if ctxErr := ctx.Err(); ctxErr != nil {
			return nil, 0, ctxErr
		}
		if errors.Is(err, decaderr.ErrUnsupported) {
			return coarse, 0, nil
		}
		if err != nil {
			return nil, 0, err
		}
		fine[i] = mesh
	}
	return fine, target, nil
}

// clearCutter returns whole, the loop's cutter, where it misses every facet of body but those of the loop's face and
// walls. Where a feature of another face stands in it (a taller wall beside an outer loop, a pin inside a hole), it
// returns the widest of a series of ever narrower bands along the loop that misses them all. Where none does, the series
// is read once more with the corners part way along a straight side taken by that side's ends (cornerFaces), and rescued
// is set on a cutter that only this reading clears. That reading tests corners anywhere on a face, so it takes every
// vertex bound of body and declines where one is missing. blocked is the first reading's refusal, non-nil both where
// neither reading finds a cutter, when whole stands and Document.Verify reports the feature, and beside a rescued cutter,
// for a caller that has to fall back to whole.
func (l *chamferLoop) clearCutter(ctx context.Context, body *topo.Body, whole cutterMesh, d, target float64) (
	mesh cutterMesh, rescued bool, blocked, err error) {
	// Every narrower band lies inside whole.
	reach := boxOfMesh(whole.verts, whole.tris).grown(whole.bound)
	fp, ok, err := facetedrecord.SettledNear(ctx, body, facetedrecord.InBox(reach.lo, reach.hi))
	if !ok || err != nil {
		return whole, false, nil, err
	}
	own := l.facesOf(body, l.edges)
	ends, cornered := false, false
	check := func(m cutterMesh) error {
		allowed := own
		if m.regions != nil && len(fp.VertexBound) == len(fp.Verts) && len(fp.FaceOf) == len(fp.Tris) {
			allowed, cornered = l.cornerFaces(body, fp, m, own, ends), true
		}
		return meshClearOf(ctx, fp, m.verts, m.tris, m.bound, allowed, "loop chamfer")
	}
	held := fp.MeshBound
	if l.readsWalls() && len(fp.VertexBound) == len(fp.Verts) {
		// The limit below asks what bounds hold beside the loop. check charges each facet its own.
		held = 0
		for i, p := range fp.Verts {
			if reach.meets(facetBox{lo: p, hi: p}) {
				held = max(held, fp.VertexBound[i])
			}
		}
	}
	// A cutter the first reading clears is the one taken, whatever the second would clear.
	for _, ends = range []bool{false, true} {
		if ends {
			settled, all, err := facetedrecord.SettledWhole(ctx, body)
			if err != nil {
				return cutterMesh{}, false, nil, err
			}
			if !all {
				break
			}
			fp = settled
		}
		first := check(whole)
		if ctxErr := ctx.Err(); ctxErr != nil {
			return cutterMesh{}, false, nil, ctxErr
		}
		if first == nil {
			return whole, ends, blocked, nil
		}
		if !ends {
			blocked = first
		}
		for band := cutterOvershoot * d; band/2 > 2*(held+band*bandSagitta); band /= 2 {
			// A band whose sections cross, or that meets the feature, gives way to a narrower one.
			m, err := l.cutterMesh(ctx, d, band/2, band, target)
			if err == nil {
				err = check(m)
			}
			if ctxErr := ctx.Err(); ctxErr != nil {
				return cutterMesh{}, false, nil, ctxErr
			}
			if err == nil {
				if !ends {
					return m, false, nil, nil
				}
				return m, true, blocked, nil
			}
		}
		if !cornered {
			break // no cutter read the corners, so the second reading would answer the same
		}
	}
	return whole, false, blocked, nil
}

// admitted reports whether the chain-depth gate takes every cutter, cut from body in order: each cutter's bound is
// within allowance, within the pair's chord tolerance, or within the bound an earlier cutter left in the result.
func admitted(ctx context.Context, body *topo.Body, meshes []cutterMesh, allowance float64) bool {
	share := booloperand.ChordShare(ctx, body)
	for _, m := range meshes {
		lo, hi := m.verts[0], m.verts[0]
		for _, v := range m.verts[1:] {
			lo = r3.NewVec(math.Min(lo.X, v.X), math.Min(lo.Y, v.Y), math.Min(lo.Z, v.Z))
			hi = r3.NewVec(math.Max(hi.X, v.X), math.Max(hi.Y, v.Y), math.Max(hi.Z, v.Z))
		}
		tol, _, ok := meshbool.PairChordFrom(share, meshbool.ChordOperand{Lo: lo, Hi: hi})
		if ok && m.bound > max(tol, allowance) {
			return false
		}
		allowance = max(allowance, m.bound)
	}
	return true
}

// allowCoarse lets a cut meet the facets body holds at their own bounds. The cutter meets only the face and the walls
// beside the loop, so its rims compose from the bounds those facets already carry; the chain-depth gate would
// otherwise compare them with a chord tolerance that follows the pair's size and refuse a face whose facets reach a
// coarse circle elsewhere (the saddle chamfer allows its walls' bounds the same way).
func allowCoarse(ctx context.Context, body *topo.Body) context.Context {
	fp, ok := body.Payload.(facetedrecord.Payload)
	if !ok {
		return ctx
	}
	return chaintol.With(ctx, max(chaintol.Of(ctx), fp.MeshBound))
}

const (
	// cutterLayers is how many equal steps the cutter takes from its top section to its bottom one. Between two
	// layers a corner joining a line and an arc is ruled along a straight line where the exact bevel curves; the
	// departure shrinks with the square of the step.
	cutterLayers = 6
	// cutterSagitta is how far a chord of a cutter arc may lie inside its circle, in millimetres. The cutter is a
	// polyhedron, held exactly, and every vertex carries this plus the layer departure as its bound.
	cutterSagitta = 0.002
	// maxCutterLayers caps the layers a cutter takes to meet its receiver's mesh
	// bound.
	maxCutterLayers = 256
	// loopCutterScale is how many times its reach past the loop the rectangle of an outer loop's cutter stands off it.
	loopCutterScale = 1.5
	// bandSagitta is the largest chord sagitta of a band cutter, as a share of its band.
	bandSagitta = 1.0 / 16
)

// cutterMesh is the triangles of a cutter and the bound every vertex carries.
type cutterMesh struct {
	verts []r3.Vec
	tris  [][3]int
	bound float64
	// rims names the record each triangle comes from, for a partial chamfer's cutter (partial_loop_cells.go).
	rims MeshRims
	// lean[i] is how triangle i's true face lies to the face's plane, for a partial chamfer's area (partial_loop_area.go).
	lean []lean
	// spaced is set when bound charges every arc chord and every mitre beside an arc of a partial chamfer's cutter, and
	// loose bounds what the tangent junctions of its section add to MeshRims.Place (touches).
	spaced bool
	loose  float64
	// regions[i] holds boxes about the part of a band cutter beside segment i, one for each layer and ring edge, for a
	// loop with a wall that slantedWall read (cornerFaces). The parts cover the band.
	regions [][]facetBox
}

// cutterRing samples a section as a closed polygon: its corners, and between the corners of an arc evenly spaced
// points. cells[i] is the number of pieces segment i is cut into, equal at every layer so that layers pair vertex for
// vertex.
func (l *chamferLoop) cutterRing(sec section, cells []int) []pt2 {
	n := len(l.segs)
	var ring []pt2
	for i, s := range l.segs {
		a, b := sec.points[i], sec.points[(i+1)%n]
		ring = append(ring, a)
		if !s.arc {
			continue
		}
		a0, delta := ringSweep(s, a, b)
		for k := 1; k < cells[i]; k++ {
			phi := a0 + delta*float64(k)/float64(cells[i])
			ring = append(ring, pt2{s.c.x + sec.radii[i]*math.Cos(phi), s.c.y + sec.radii[i]*math.Sin(phi)})
		}
	}
	return ring
}

// ringSweep is the azimuth of a about the centre of the arc segment s and the signed turn to b, the way s turns.
func ringSweep(s loopSeg, a, b pt2) (float64, float64) {
	a0, a1 := math.Atan2(a.y-s.c.y, a.x-s.c.x), math.Atan2(b.y-s.c.y, b.x-s.c.x)
	delta := a1 - a0
	if s.ccw {
		for delta <= 0 {
			delta += 2 * math.Pi
		}
	} else {
		for delta >= 0 {
			delta -= 2 * math.Pi
		}
	}
	return a0, delta
}

// spaceChords raises cells where a mitre widens the turn of a moved arc past what its chords hold within sagitta, over
// sections, the cutter's rings in order (chamferRun.spaceChords).
func (l *chamferLoop) spaceChords(cells []int, sections []section, sagitta float64) error {
	for i, s := range l.segs {
		if !s.arc || l.circle {
			continue
		}
		for k, sec := range sections {
			rho := sec.radii[i]
			for _, beside := range sections[max(k-1, 0):min(k+2, len(sections))] {
				rho = max(rho, beside.radii[i])
			}
			_, turn := ringSweep(s, sec.points[i], sec.points[(i+1)%len(l.segs)])
			var err error
			if cells[i], err = chordsFor(cells[i], turn, rho, sagitta); err != nil {
				return err
			}
		}
	}
	return nil
}

// cutterMesh builds the removed region of the loop as a closed polyhedron. At height h above the face the section is
// the loop moved by d + h into the material, in equal steps from an overshoot above the face to an overshoot below the
// bevel's far end, each at most over (boundedOvershoot). The outer boundary of a face bounds material inside it, so
// its cutter is the ring between a rectangle loopCutterScale times the cutter's reach off the loop and the moved loop;
// any other loop's cutter is the whole region inside the moved loop. With band > 0, which over MUST be less than, the
// cutter of either is the ring between the moved loop and the loop moved by band out of the material.
//
// The default cutter (target 0) takes cutterLayers layers and cutterSagitta chords. A fine cutter (target > 0) holds
// both its chord sagitta and its layer departure within target/2. Either way every vertex carries the sagitta plus
// the layer departure the shared closed form proves (chamferRun.layerDepartureWith): the ruling between rings at the
// loop's sharp corners beside an arc, and the twist of those arcs' cells, over the layers that meet the material.
func (l *chamferLoop) cutterMesh(ctx context.Context, d, over, band, target float64) (cutterMesh, error) {
	sagitta, loose, place := cutterSagitta, 0.0, 0.0
	// A cutter of lines alone is its own true solid, as a partial one is.
	arcs := slices.ContainsFunc(l.segs, func(s loopSeg) bool { return s.arc })
	joined, err := l.lineJoins(d+max(over, band), 0, len(l.segs), true)
	if err != nil {
		return cutterMesh{}, err
	}
	// A join charged for its walls' rounding can be far smaller than the rounding of the corners themselves.
	if arcs || len(l.eaten) > 0 || l.slanted() || joined > 0 {
		loose = 4 * touchSine * (d + max(over, band))
		// A corner lies within 8 times the offset of the loop's own (corner), so inside this box.
		reach, ends := l.box(8*(d+max(over, band))), 2*(d+over)
		var held []r3.Vec
		for _, p := range reach {
			held = append(held, l.to3(p, ends), l.to3(p, -ends))
		}
		place = l.placeBound(held, loose)
		if l.wallBound > 0 {
			place = proofbound.AbsSumUpper(place, l.wallBound)
		}
	}
	if joined > 0 {
		place = proofbound.AbsSumUpper(place, joined)
	}
	corners := l.box(8 * (d + max(over, band)))
	span := []r3.Vec{l.to3(corners[0], 2*(d+over)), l.to3(corners[2], -2*(d+over))}
	if turned := l.turnBound(span, d+max(over, band), 0, len(l.segs)); turned > 0 {
		place = proofbound.AbsSumUpper(place, turned)
	}
	if target > 0 {
		// The chords and the layers share what the corners' place leaves of the target.
		if place > 0 {
			target = (target - place) * (1 - 0x1p-40)
		}
		if target <= 0 {
			return cutterMesh{}, fmt.Errorf(`%w: the loop chamfer's cutter cannot hold its loop within its receiver's bound`,
				decaderr.ErrUnsupported)
		}
		sagitta = min(sagitta, target/2)
	}
	if band > 0 {
		sagitta = min(sagitta, band*bandSagitta)
	}
	cells := make([]int, len(l.segs))
	for i, s := range l.segs {
		cells[i] = 1
		if s.arc {
			var err error
			if cells[i], err = chordsFor(2, s.sweep(), s.r+d+over, sagitta); err != nil {
				return cutterMesh{}, err
			}
		}
	}
	// The cutter above the face and beyond the bevel's far end removes no
	// material; it only keeps the cutter's caps clear of the face and the walls.
	// Moving the loop on past its narrowest feature (a dart of width 2·d', a
	// convex round of radius r) crosses the moved loop over itself, so each
	// overshoot shrinks until its sections are simple rings.
	topOver, err := l.boundedOvershoot(d, d, over, cells, 1)
	if err != nil {
		return cutterMesh{}, err
	}
	bottomOver, err := l.boundedOvershoot(0, d, over, cells, -1)
	if err != nil {
		return cutterMesh{}, err
	}
	top, bottom := topOver, -(d + bottomOver)
	layers, departure, err := l.cutterLayersFor(d, top, bottom, sagitta, target)
	if err != nil {
		return cutterMesh{}, err
	}
	heights := make([]float64, layers+1)
	for k := range heights {
		heights[k] = top + (bottom-top)*float64(k)/float64(layers)
	}
	heights = l.eatenHeights(heights, d)
	layers = len(heights) - 1
	sections := make([]section, layers+1)
	for k := range heights {
		if sections[k], err = l.sectionAt(d + heights[k]); err != nil {
			return cutterMesh{}, err
		}
	}
	if err := l.spaceChords(cells, sections, sagitta); err != nil {
		return cutterMesh{}, err
	}
	var farSection section
	if band > 0 {
		if farSection, err = l.farSection(over, band); err != nil {
			return cutterMesh{}, err
		}
		if err := l.spaceChords(cells, []section{farSection}, sagitta); err != nil {
			return cutterMesh{}, err
		}
	}
	ringLen := 0
	for _, c := range cells {
		ringLen += c
	}
	// Each layer contributes two triangles per ring edge, and the caps about
	// two per ring vertex; a band's far ring adds as many again as the caps. A
	// cutter past the audit's triangle ceiling is refused before any ring is
	// built.
	tris := 2*ringLen*layers + 4*ringLen + 16
	if band > 0 {
		tris += 4 * ringLen
	}
	if tris > loftmesh.MaxLoftAuditTriangles {
		return cutterMesh{}, fmt.Errorf(`%w: the loop chamfer's cutter needs about %d triangles, more than %d`,
			decaderr.ErrUnsupported, tris, loftmesh.MaxLoftAuditTriangles)
	}
	rings := make([][]pt2, layers+1)
	for k := range rings {
		rings[k] = l.cutterRing(sections[k], cells)
		if !ringSimple(l.remaining(rings[k])) {
			return cutterMesh{}, fmt.Errorf(`%w: a chamfer of %.6g mm crosses its loop over itself`,
				decaderr.ErrDegenerate, d)
		}
	}
	var far []pt2
	if band > 0 {
		if far = l.cutterRing(farSection, cells); !ringSimple(far) {
			return cutterMesh{}, fmt.Errorf(`%w: the loop chamfer's cutter crosses itself beside its loop`,
				decaderr.ErrUnsupported)
		}
	} else if l.outer {
		margin := loopCutterScale * (d + over)
		if l.slanted() {
			// A slanted bevel moves out farther than the reach, and its mitres farther still.
			for _, s := range l.segs {
				margin = max(margin, maxMitre*math.Abs(l.shift(s, -over)))
			}
		}
		box := l.box(margin)
		far = box[:]
	}
	// Walk every ring counter-clockwise about the face's outward normal.
	ccw := ringArea(rings[0]) > 0
	if !ccw {
		for k := range rings {
			slices.Reverse(rings[k])
		}
	}
	if ringArea(far) < 0 {
		slices.Reverse(far)
	}
	if !arcs && (len(l.eaten) > 0 || l.slanted()) {
		sagitta = 0 // no chord stands for an arc
	}
	m := cutterMesh{bound: sagitta + departure, loose: loose}
	if m.rims.Place = place; place > 0 {
		m.bound = proofbound.AbsSumUpper(sagitta, departure, place)
	}
	// A plain loop of lines takes no chords either, where its edges prove a smaller bound than the sagitta.
	straight := !arcs && len(l.eaten) == 0 && !l.slanted()
	n := len(rings[0])
	add := func(p pt2, h float64) int {
		m.verts = append(m.verts, l.to3(p, h))
		return len(m.verts) - 1
	}
	idx := make([][]int, len(rings))
	for k, ring := range rings {
		idx[k] = make([]int, n)
		for j, p := range ring {
			switch {
			case len(l.eaten) == 0 || j == 0 || p != ring[j-1] && p != ring[0]:
				idx[k][j] = add(p, heights[k])
			case p == ring[0]:
				idx[k][j] = idx[k][0]
			default:
				idx[k][j] = idx[k][j-1]
			}
		}
	}
	// Side faces of the moved loop between consecutive layers: outward from the cutter's region, which for a filled
	// cutter is away from the loop's inside and for a ring is into it.
	// Each segment's facets, over every layer, stand for one true face: a flat bevel or a cone.
	segment := make([]int, 0, n)
	for i, c := range cells {
		for range c {
			segment = append(segment, i)
		}
		s, ok := l.bevelOf(i, d)
		m.rims.surface(i, s, ok)
	}
	m.rims.Planes = l.flatBevels(d)
	for k := range layers {
		for j := range n {
			from := j
			if !ccw {
				from = (2*n - 2 - j) % n
			}
			a, b := idx[k][j], idx[k][(j+1)%n]
			c, e := idx[k+1][(j+1)%n], idx[k+1][j]
			// A segment used up at one of the two layers leaves a triangle there, and nothing where it is gone at both.
			for _, t := range [2][3]int{{a, b, c}, {a, c, e}} {
				if t[0] == t[1] || t[1] == t[2] || t[2] == t[0] {
					continue
				}
				if !l.outer {
					t[1], t[2] = t[2], t[1]
				}
				m.tris = append(m.tris, t)
			}
			m.rims.part(segment[from], len(m.tris))
			m.rims.flat(!l.segs[segment[from]].arc, len(m.tris))
		}
	}
	// The far ring's walls face away from the moved loop: outward round an outer loop, inward in a hole.
	farTop, farBottom := make([]int, len(far)), make([]int, len(far))
	for c, p := range far {
		farTop[c], farBottom[c] = add(p, heights[0]), add(p, heights[layers])
	}
	if band > 0 && l.readsWalls() {
		m.regions = make([][]facetBox, len(l.segs))
		for j := range n {
			i := segment[j]
			if !ccw {
				i = segment[(2*n-2-j)%n]
			}
			next := (j + 1) % n
			for k := range layers {
				part := []r3.Vec{m.verts[idx[k][j]], m.verts[idx[k][next]], m.verts[idx[k+1][j]], m.verts[idx[k+1][next]]}
				for _, h := range heights[k : k+2] {
					part = append(part, l.to3(far[j], h), l.to3(far[next], h))
				}
				m.regions[i] = append(m.regions[i], boxOfPoints(part))
			}
		}
	}
	for c := range far {
		a, b := farTop[c], farTop[(c+1)%len(far)]
		cc, e := farBottom[(c+1)%len(far)], farBottom[c]
		if l.outer {
			m.tris = append(m.tris, [3]int{a, cc, b}, [3]int{a, e, cc})
		} else {
			m.tris = append(m.tris, [3]int{a, b, cc}, [3]int{a, cc, e})
		}
	}
	// A band's far wall bends along the arcs of its loop. An outer loop's is a rectangle.
	m.rims.flat(band <= 0 || !arcs, len(m.tris))
	capTris := func(layer int, up bool) error {
		ring, corners := rings[layer], idx[layer]
		if len(l.eaten) > 0 {
			ring, corners = distinct(ring), distinct(corners)
		}
		n := len(ring)
		pts := make([]triangulation.Point2, 0, n+len(far))
		for _, p := range ring {
			pts = append(pts, triangulation.Point2{U: p.x, V: p.y})
		}
		loop := make([]int, n)
		for j := range n {
			loop[j] = j
		}
		loops := [][]int{loop}
		farIdx := farTop
		if layer != 0 {
			farIdx = farBottom
		}
		if len(far) > 0 {
			other := make([]int, len(far))
			for j, p := range far {
				pts = append(pts, triangulation.Point2{U: p.x, V: p.y})
				other[j] = n + j
			}
			// The hole of the cap runs clockwise.
			if l.outer {
				slices.Reverse(loop)
				loops = [][]int{other, loop}
			} else {
				slices.Reverse(other)
				loops = [][]int{loop, other}
			}
		}
		tris, err := triangulation.Triangulate(ctx, pts, loops)
		if err != nil {
			return fmt.Errorf("%w: the loop chamfer's cutter cap: %v", decaderr.ErrUnsupported, err)
		}
		vertex := func(i int) int {
			if i < n {
				return corners[i]
			}
			return farIdx[i-n]
		}
		for _, t := range tris {
			a, b, c := vertex(t[0]), vertex(t[1]), vertex(t[2])
			if !up {
				b, c = c, b
			}
			m.tris = append(m.tris, [3]int{a, b, c})
		}
		return nil
	}
	if err := capTris(0, true); err != nil {
		return cutterMesh{}, err
	}
	if err := capTris(layers, false); err != nil {
		return cutterMesh{}, err
	}
	m.rims.part(-1, len(m.tris))
	m.rims.flat(true, len(m.tris))
	if straight {
		if bound, ok := l.straightBound(m.verts, d, over); ok && bound < m.bound {
			m.bound = bound
		} else if m.bound < l.roundingRoom(m.verts, d+max(over, band)) {
			// The sagitta says nothing of the corners, and a fine one can lie below their rounding.
			m.bound = max(m.bound, l.lineRound(rings, heights, d, 0, len(l.segs)))
		}
	}
	return m, nil
}

// boundedOvershoot is the overshoot, at most over, of the cutter past the
// section at t0 (the face at t0 = d, sense 1; the bevel's far end at t0 = 0,
// sense -1) whose sections at t0 + sense·k·overshoot/4, k = 1 to 4, are simple
// rings. It halves over until they are. The section at t0 itself must be a
// simple ring: otherwise the chamfer of size d crosses its loop over itself and
// is ErrDegenerate.
func (l *chamferLoop) boundedOvershoot(t0, d, over float64, cells []int, sense float64) (float64, error) {
	if !l.ringValidAt(t0, cells) {
		return 0, fmt.Errorf(`%w: a chamfer of %.6g mm crosses its loop over itself`, decaderr.ErrDegenerate, d)
	}
	for range maxOvershootHalvings {
		simple := true
		for k := 1; k <= 4 && simple; k++ {
			simple = l.ringValidAt(t0+sense*over*float64(k)/4, cells)
		}
		if simple {
			return over, nil
		}
		over /= 2
	}
	return 0, fmt.Errorf(`%w: the loop chamfer's cutter finds no clearance past its loop's narrowest feature`,
		decaderr.ErrUnsupported)
}

// maxOvershootHalvings bounds boundedOvershoot's search: 2^-10 of the cutter's
// first overshoot.
const maxOvershootHalvings = 10

// cutterLayersFor is how many layers a cutter of chord sagitta takes between the heights top and bottom, and their
// layer departure. The default cutter (target 0) takes cutterLayers. A fine cutter steps the layers up from
// cutterLayers until the departure is within target/2, up to maxCutterLayers.
func (l *chamferLoop) cutterLayersFor(d, top, bottom, sagitta, target float64) (int, float64, error) {
	if target <= 0 {
		dep, err := l.cutterDeparture(d, top, bottom, sagitta, cutterLayers)
		return cutterLayers, dep, err
	}
	for layers := cutterLayers; layers <= maxCutterLayers; layers++ {
		dep, err := l.cutterDeparture(d, top, bottom, sagitta, layers)
		if err != nil {
			return 0, 0, err
		}
		if dep <= target/2 {
			return layers, dep, nil
		}
	}
	return 0, 0, fmt.Errorf(`%w: the loop chamfer's cutter needs more than %d layers to hold its loop within %.3g mm`,
		decaderr.ErrUnsupported, maxCutterLayers, target)
}

// cutterDeparture is the layer departure the shared closed form proves (chamferRun.layerDepartureWith over the whole
// loop) for a cutter of chord sagitta built in the given number of layers between the heights top and bottom.
func (l *chamferLoop) cutterDeparture(d, top, bottom, sagitta float64, layers int) (float64, error) {
	run := chamferRun{loop: l, count: len(l.segs) + 1}
	// Only the layers that overlap the material band, -d ≤ h ≤ 0, meet the
	// body; the overshoot layers carry no departure that a contact reads.
	heights := make([]float64, layers+1)
	for k := range heights {
		heights[k] = top + (bottom-top)*float64(k)/float64(layers)
	}
	lo, hi := 0, layers
	for lo+1 <= layers && heights[lo+1] >= 0 {
		lo++
	}
	for hi-1 >= 0 && heights[hi-1] <= -d {
		hi--
	}
	return run.layerDepartureWith(d, heights[lo:hi+1], sagitta)
}

// ringValidAt reports whether the loop moved by t is a section whose sampled
// ring is simple.
func (l *chamferLoop) ringValidAt(t float64, cells []int) bool {
	sec, err := l.sectionAt(t)
	if err != nil {
		return false
	}
	return ringSimple(l.remaining(l.cutterRing(sec, cells)))
}

// ringSimple reports whether the closed polygon ring meets itself only where
// consecutive edges share their vertex: no two other edges cross or touch. The
// test only refuses: a ring it calls simple is then triangulated and meshed
// under their own checks.
func ringSimple(ring []pt2) bool {
	n := len(ring)
	if n < 3 {
		return false
	}
	for i := range n {
		a, b := ring[i], ring[(i+1)%n]
		for j := i + 1; j < n; j++ {
			if j == i+1 || (i == 0 && j == n-1) {
				continue
			}
			c, e := ring[j], ring[(j+1)%n]
			if segmentsMeet(a, b, c, e) {
				return false
			}
		}
	}
	return true
}

// segmentsMeet reports whether the closed segments ab and ce share a point.
// Its signs are exact, because on segments along nearly one line rounded signs
// are noise.
func segmentsMeet(a, b, c, e pt2) bool {
	if max(a.x, b.x) < min(c.x, e.x) || max(c.x, e.x) < min(a.x, b.x) ||
		max(a.y, b.y) < min(c.y, e.y) || max(c.y, e.y) < min(a.y, b.y) {
		return false
	}
	turn := func(p, q, r pt2) int { return proof.Orient2Sign(p.x, p.y, q.x, q.y, r.x, r.y) }
	d1, d2 := turn(a, b, c), turn(a, b, e)
	d3, d4 := turn(c, e, a), turn(c, e, b)
	if d1*d2 < 0 && d3*d4 < 0 {
		return true
	}
	onSegment := func(p, q, r pt2) bool {
		return math.Min(p.x, q.x) <= r.x && r.x <= math.Max(p.x, q.x) &&
			math.Min(p.y, q.y) <= r.y && r.y <= math.Max(p.y, q.y)
	}
	return (d1 == 0 && onSegment(a, b, c)) || (d2 == 0 && onSegment(a, b, e)) ||
		(d3 == 0 && onSegment(c, e, a)) || (d4 == 0 && onSegment(c, e, b))
}

// ringArea is the signed area of a closed polygon, positive when it runs counter-clockwise.
func ringArea(ring []pt2) float64 {
	area := 0.0
	for i, p := range ring {
		area += p.cross(ring[(i+1)%len(ring)]) / 2
	}
	return area
}

// box is the counter-clockwise rectangle that surrounds the loop by margin on every side.
func (l *chamferLoop) box(margin float64) [4]pt2 {
	lo, hi := pt2{math.Inf(1), math.Inf(1)}, pt2{math.Inf(-1), math.Inf(-1)}
	add := func(p pt2) {
		lo = pt2{math.Min(lo.x, p.x), math.Min(lo.y, p.y)}
		hi = pt2{math.Max(hi.x, p.x), math.Max(hi.y, p.y)}
	}
	for _, s := range l.segs {
		add(s.p0)
		add(s.p1)
		if s.arc {
			add(s.c.add(pt2{s.r, s.r}))
			add(s.c.sub(pt2{s.r, s.r}))
		}
	}
	lo, hi = lo.sub(pt2{margin, margin}), hi.add(pt2{margin, margin})
	return [4]pt2{lo, {hi.x, lo.y}, hi, {lo.x, hi.y}}
}

// serves reports whether the cutter of the partial route reads the edge at index i of loop as exact: a selected edge,
// and an edge beside one, which the run's end reads.
func (r *loopReading) serves(loop *topo.Loop, i int) bool {
	n := len(loop.CoEdges)
	for _, k := range []int{i, (i + 1) % n, (i + n - 1) % n} {
		if r.selected[loop.CoEdges[k].Edge] {
			return true
		}
	}
	return false
}
