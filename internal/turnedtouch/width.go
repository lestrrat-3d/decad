// Package turnedtouch bounds how deeply a round wire revolved about an axis can overlap a solid of revolution about the
// same line (agent-docs/verification-design.md §1.1, the touch within a width). Everything it decides, it decides in
// exact numbers on the two meridians.
package turnedtouch

import (
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveclearance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// placementStretch covers how far the two bodies' one placement, a rigid motion held in floats, stretches a length.
const placementStretch = 1 + 1e-9

// point is a point or a direction of a meridian, in exact numbers.
type point [2]*big.Rat

// Width returns w such that every point inside both bodies is within w of each body's boundary, and the two boundaries
// come within w of each other. It answers for one full solid of revolution with straight meridian edges, which may have
// been cut by a tool near its axis, and one round wire revolved about the same line through any angle, both placed by
// one motion. The solid may also be such a Revolve after Cuts by straight-edged prisms, which history records. ok is
// false for every other pair, and where the meridians alone put the width above limit, which is decided before the
// carriers are built.
func Width(ctx context.Context, history boolchain.Source, a, b *topo.Body, limit float64) (float64, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	for _, pair := range [][2]*topo.Body{{a, b}, {b, a}} {
		wire, okWire := wireOf(pair[1])
		if !okWire {
			continue
		}
		solid, okSolid, err := solidOf(budget, history, pair[0])
		if err != nil {
			return 0, false, err
		}
		if !okSolid {
			continue
		}
		return width(budget, solid, wire, limit)
	}
	return 0, false, ctx.Err()
}

// solid is a full solid of revolution, or a superset of the body: the body with what a tool cut from it filled back.
type solid struct {
	rp revolveplan.Payload
	// kept is the largest distance from the axis that the tool reaches. The body is the revolve beyond it.
	kept *big.Rat // squared
	// tools are the bodies that Cuts took from the Revolve after it was built. The body is the Revolve beyond them.
	tools []*topo.Body
}

type wire struct {
	rp     revolveplan.Payload
	circle sectionrecord.CircleSeg
}

// maxCuts bounds the chain of Cuts read back to its Revolve.
const maxCuts = 64

func solidOf(budget *proofbound.WorkBudget, history boolchain.Source, b *topo.Body) (solid, bool, error) {
	var tools []*topo.Body
	// Each Cut leaves a subset of its target, so the Revolve at the end of the chain holds the body. Any other step,
	// such as a move, has no producer here and ends the walk on a record that is not read.
	for history != nil && len(tools) < maxCuts {
		op, inputs, ok := boolchain.Expandable(history, b)
		if !ok || op != meshbool.OpCut || len(inputs) != 2 || b.PrivateShift != nil {
			break
		}
		if err := budget.Step(); err != nil {
			return solid{}, false, err
		}
		b, tools = inputs[0], append(tools, inputs[1])
	}
	if b.Kind != topo.BodySolid || !b.Solid {
		return solid{}, false, nil
	}
	switch p := b.Payload.(type) {
	case revolveplan.Payload:
		return solid{rp: p, kept: new(big.Rat), tools: tools}, p.Full, nil
	case revolvebore.Payload:
		rp := p.Candidate.Revolve
		kept, ok := reach(p.Candidate.Tool.Profile.Outer)
		// A post stands past an end of the Revolve, which this reading does not measure.
		return solid{rp: rp, kept: kept, tools: tools}, ok && rp.Full && p.Boss == nil, nil
	}
	return solid{}, false, nil
}

// farthest is a bound on how far from the Revolve's placed axis the tools reach. It takes tools that are prisms with
// straight edges, which lie within the hull of their corners, and reads each corner with its own stated bound.
func farthest(budget *proofbound.WorkBudget, rp revolveplan.Payload, tools []*topo.Body) (float64, bool, error) {
	u, v := rp.Frame.U(), rp.Frame.V()
	at := rp.Xform.Apply(rp.Frame.Origin().Add(u.Scale(rp.Ax.AU)).Add(v.Scale(rp.Ax.AV)))
	along := rp.Xform.ApplyDir(u.Scale(rp.Ax.DU).Add(v.Scale(rp.Ax.DV)))
	length := along.Dot(along)
	out := 0.0
	for _, tool := range tools {
		p, ok := tool.Payload.(prismrecord.Payload)
		if !ok || p.SectionDelta != 0 || !straight(p.Profile) || length == 0 {
			return 0, false, nil
		}
		corners := topobuild.Vertices(tool)
		if len(corners) == 0 {
			return 0, false, nil
		}
		for _, corner := range corners {
			if err := budget.Step(); err != nil {
				return 0, false, err
			}
			bound, err := corner.Bound.In(units.Millimeter)
			if err != nil || corner.WideBound() != nil {
				return 0, false, err
			}
			to := corner.Position.Sub(at)
			off := to.Sub(along.Scale(to.Dot(along) / length))
			// The last term covers the rounding of this reading itself.
			rounding := 1e-12 * (1 + math.Sqrt(at.Dot(at)) + math.Sqrt(corner.Position.Dot(corner.Position)))
			out = math.Max(out, proofbound.AbsSumUpper(math.Sqrt(off.Dot(off)), bound, rounding))
		}
	}
	return out, !proofbound.IsNonFinite(out), nil
}

func straight(profile momentinput.Profile) bool {
	for _, loop := range append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...) {
		for _, seg := range loop.Segments {
			if _, ok := seg.(sectionrecord.LineSeg); !ok {
				return false
			}
		}
	}
	return true
}

func wireOf(b *topo.Body) (wire, bool) {
	p, ok := b.Payload.(revolveplan.Payload)
	if !ok || b.Kind != topo.BodySolid || !b.Solid || len(p.Profile.Holes) != 0 || len(p.Profile.Outer.Segments) != 1 {
		return wire{}, false
	}
	c, ok := p.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok || math.Abs(c.TEnd-c.TStart) != 1 {
		return wire{}, false
	}
	return wire{rp: p, circle: c}, true
}

// reach is the largest squared distance from a section's origin that its loop of lines, circles and arcs comes to.
func reach(loop sectionrecord.LoopRecord) (*big.Rat, bool) {
	far := new(big.Rat)
	take := func(x *big.Rat) {
		if x.Cmp(far) > 0 {
			far = x
		}
	}
	for _, seg := range loop.Segments {
		switch s := seg.(type) {
		case sectionrecord.LineSeg:
			// The square of the distance is convex along a line, so an end holds the most.
			for _, t := range []float64{s.TStart, s.TEnd} {
				p, ok := along(s, t)
				if !ok {
					return nil, false
				}
				take(dot(p, p))
			}
		case sectionrecord.ArcSeg:
			// No point of the arc is farther than its centre's distance plus its radius.
			r := math.Hypot(s.Start.U-s.Center.U, s.Start.V-s.Center.V)
			x := proofbound.AbsSumUpper(math.Abs(s.Center.U), math.Abs(s.Center.V), r, r*1e-12)
			q := proofarith.FloatRat(x)
			if q == nil {
				return nil, false
			}
			take(new(big.Rat).Mul(q, q))
		default:
			return nil, false
		}
	}
	return far, len(loop.Segments) > 0
}

func along(s sectionrecord.LineSeg, t float64) (point, bool) {
	a, b := at(s.Start.U, s.Start.V), at(s.End.U, s.End.V)
	q := proofarith.FloatRat(t)
	if a[0] == nil || a[1] == nil || b[0] == nil || b[1] == nil || q == nil {
		return point{}, false
	}
	d := sub(b, a)
	return point{new(big.Rat).Add(a[0], new(big.Rat).Mul(d[0], q)), new(big.Rat).Add(a[1], new(big.Rat).Mul(d[1], q))}, true
}

func at(u, v float64) point { return point{proofarith.FloatRat(u), proofarith.FloatRat(v)} }

func sub(p, q point) point {
	return point{new(big.Rat).Sub(p[0], q[0]), new(big.Rat).Sub(p[1], q[1])}
}

func dot(p, q point) *big.Rat {
	return new(big.Rat).Add(new(big.Rat).Mul(p[0], q[0]), new(big.Rat).Mul(p[1], q[1]))
}

func cross(p, q point) *big.Rat {
	return new(big.Rat).Sub(new(big.Rat).Mul(p[0], q[1]), new(big.Rat).Mul(p[1], q[0]))
}

// axisIndex is the coordinate a unit vector lies along, for a vector that lies along one exactly.
func axisIndex(v r3.Vec) (int, bool) {
	c := [3]float64{v.X, v.Y, v.Z}
	found, n := 0, 0
	for i, x := range c {
		switch math.Abs(x) {
		case 0:
		case 1:
			found, n = i, n+1
		default:
			return 0, false
		}
	}
	return found, n == 1
}

// line is a Revolve's axis where its plane's axes and its direction in them lie along coordinate axes: the coordinate
// the line runs along and its two fixed coordinates.
type line struct {
	along  int
	others [3]*big.Rat
}

// meridian reads a Revolve's section points as distance from the axis and level along it, both exact. side is the sign
// that makes the distance of the section's own points positive; it is taken from the first point read off the axis.
type meridian struct {
	line   line
	origin [3]*big.Rat
	u, v   r3.Vec
	radial int
	side   int
}

func meridianOf(rp revolveplan.Payload) (*meridian, bool) {
	ax := rp.Ax
	if rp.OutlineDelta() != 0 || rp.SectionWhole || rp.SurfaceResult || rp.OriginRest != (r3.Vec{}) ||
		ax.AUBound != 0 || ax.AVBound != 0 || ax.DUBound != 0 || ax.DVBound != 0 {
		return nil, false
	}
	u, v := rp.Frame.U(), rp.Frame.V()
	iu, okU := axisIndex(u)
	iv, okV := axisIndex(v)
	if !okU || !okV || iu == iv {
		return nil, false
	}
	m := &meridian{u: u, v: v}
	switch {
	case ax.DU == 0 && math.Abs(ax.DV) == 1:
		m.line.along, m.radial = iv, iu
	case ax.DV == 0 && math.Abs(ax.DU) == 1:
		m.line.along, m.radial = iu, iv
	default:
		return nil, false
	}
	o := rp.Frame.Origin()
	for i, x := range []float64{o.X, o.Y, o.Z} {
		if m.origin[i] = proofarith.FloatRat(x); m.origin[i] == nil {
			return nil, false
		}
	}
	base, ok := m.local(at(ax.AU, ax.AV))
	if !ok {
		return nil, false
	}
	m.line.others = base
	m.line.others[m.line.along] = new(big.Rat)
	return m, true
}

// local is the section point p in the body's own coordinates, before its placement.
func (m *meridian) local(p point) ([3]*big.Rat, bool) {
	var out [3]*big.Rat
	if p[0] == nil || p[1] == nil {
		return out, false
	}
	for i := range out {
		out[i] = new(big.Rat).Set(m.origin[i])
	}
	for k, axis := range []r3.Vec{m.u, m.v} {
		i, _ := axisIndex(axis)
		sign := []float64{axis.X, axis.Y, axis.Z}[i]
		out[i].Add(out[i], new(big.Rat).Mul(p[k], proofarith.FloatRat(sign)))
	}
	return out, true
}

// read is p as (distance from the axis, level). It refuses a point across the axis from the ones read before.
func (m *meridian) read(p point) (point, bool) {
	l, ok := m.local(p)
	if !ok {
		return point{}, false
	}
	rho := new(big.Rat).Sub(l[m.radial], m.line.others[m.radial])
	if s := rho.Sign(); s != 0 {
		if m.side == 0 {
			m.side = s
		} else if s != m.side {
			return point{}, false
		}
	}
	return point{rho.Abs(rho), l[m.line.along]}, true
}

func sameLine(a, b line) bool {
	if a.along != b.along {
		return false
	}
	for i := range a.others {
		if a.others[i].Cmp(b.others[i]) != 0 {
			return false
		}
	}
	return true
}

type edge struct{ a, b point }

// edges reads the solid's meridian: closed loops of straight edges.
func edges(profile momentinput.Profile, m *meridian) ([]edge, bool) {
	var out []edge
	for _, loop := range append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...) {
		first := len(out)
		for _, seg := range loop.Segments {
			s, ok := seg.(sectionrecord.LineSeg)
			if !ok {
				return nil, false
			}
			p, okP := along(s, s.TStart)
			q, okQ := along(s, s.TEnd)
			if !okP || !okQ {
				return nil, false
			}
			a, okA := m.read(p)
			b, okB := m.read(q)
			if !okA || !okB {
				return nil, false
			}
			out = append(out, edge{a, b})
		}
		for i := first; i < len(out); i++ {
			next := i + 1
			if next == len(out) {
				next = first
			}
			if out[i].b[0].Cmp(out[next].a[0]) != 0 || out[i].b[1].Cmp(out[next].a[1]) != 0 {
				return nil, false
			}
		}
	}
	return out, len(out) > 2
}

// inside reports whether c, which lies on no edge, is inside the loops: an odd number of edges cross the ray from c
// toward a greater distance from the axis.
func inside(edges []edge, c point) bool {
	odd := false
	for _, e := range edges {
		if (e.a[1].Cmp(c[1]) > 0) == (e.b[1].Cmp(c[1]) > 0) {
			continue
		}
		// The edge meets c's level at a distance beyond c's where cross has the sign of the edge's rise.
		if cross(sub(e.b, e.a), sub(c, e.a)).Sign() == sub(e.b, e.a)[1].Sign() {
			odd = !odd
		}
	}
	return odd
}

// width reads the two meridians: the solid's loops P and the wire's disc D, centre c and radius r.
//
// Let c lie outside P. An edge within r of c is taken only where its line's nearest point to c is on the edge and both
// of its ends are at least r from c, so the edge holds the whole chord that its line cuts from D. Let a be the distance
// of c to that line and K the part of D on c's side of every such line. K is convex, holds c and has no point of P's
// boundary inside it, so it is outside P. Every point x of both P and D therefore lies past one such line, by s with
// 0 < s <= r-a. Its foot on the line is on the edge, so x is within s of P's boundary; and x is at least a+s from c, so
// it is within r-a-s of D's boundary. Both are at most r-a <= (r^2-a^2)/r. The same edge meets the circle, or passes it
// by a-r where a > r, so the two boundaries come that close. Filling the solid's cut back and revolving the wire fully
// only adds points, so the bound holds for the two bodies.
func width(budget *proofbound.WorkBudget, s solid, w wire, limit float64) (float64, bool, error) {
	ms, okS := meridianOf(s.rp)
	mw, okW := meridianOf(w.rp)
	if !okS || !okW || s.rp.Xform != w.rp.Xform || !sameLine(ms.line, mw.line) {
		return 0, false, nil
	}
	centre, okC := mw.read(at(w.circle.Center.U, w.circle.Center.V))
	radius, err := w.circle.Radius.In(units.Millimeter)
	if err != nil {
		return 0, false, err
	}
	r := proofarith.FloatRat(radius)
	loops, okE := edges(s.rp.Profile, ms)
	if !okC || !okE || r == nil || r.Sign() <= 0 || centre[0].Cmp(r) <= 0 {
		return 0, false, nil
	}
	if inside(loops, centre) {
		return 0, false, nil
	}
	rr := new(big.Rat).Mul(r, r)
	depth := new(big.Rat)  // the largest (r^2-a^2)/r of the edges within r
	gap := (*big.Rat)(nil) // the least (a^2-r^2)/(2r) of the edges beyond r, at most its distance past the circle
	crossing := false
	for _, e := range loops {
		if err := budget.Step(); err != nil {
			return 0, false, err
		}
		if e.a[0].Sign() == 0 && e.b[0].Sign() == 0 {
			continue // the axis is no boundary of the solid, and D stays clear of it
		}
		d, to := sub(e.b, e.a), sub(centre, e.a)
		length := dot(d, d)
		if length.Sign() == 0 {
			return 0, false, nil
		}
		foot := dot(to, d)
		onEdge := foot.Sign() >= 0 && foot.Cmp(length) <= 0
		fromA, fromB := dot(to, to), dot(sub(centre, e.b), sub(centre, e.b))
		x := cross(d, to)
		lineSq := new(big.Rat).Quo(new(big.Rat).Mul(x, x), length)
		distSq := lineSq
		if !onEdge {
			distSq = fromA
			if fromB.Cmp(fromA) < 0 {
				distSq = fromB
			}
		}
		if distSq.Sign() == 0 {
			return 0, false, nil // c lies on the boundary
		}
		if distSq.Cmp(rr) > 0 {
			past := new(big.Rat).Quo(new(big.Rat).Sub(distSq, rr), new(big.Rat).Add(r, r))
			if gap == nil || past.Cmp(gap) < 0 {
				gap = past
			}
			continue
		}
		if !onEdge || fromA.Cmp(rr) < 0 || fromB.Cmp(rr) < 0 {
			return 0, false, nil
		}
		crossing = true
		if over := new(big.Rat).Quo(new(big.Rat).Sub(rr, distSq), r); over.Cmp(depth) > 0 {
			depth = over
		}
	}
	k := depth
	if !crossing {
		if gap == nil {
			return 0, false, nil
		}
		k = gap
	}
	// The boundaries come together at a point no nearer the axis than c's distance less r and k, which the solid's cut
	// must not reach.
	nearest := new(big.Rat).Sub(new(big.Rat).Sub(centre[0], r), k)
	if nearest.Sign() <= 0 || new(big.Rat).Mul(nearest, nearest).Cmp(s.kept) <= 0 {
		return 0, false, nil
	}
	held, _ := k.Float64()
	if k.Sign() > 0 {
		held = math.Nextafter(held, math.Inf(1)) * placementStretch
	}
	// The width is at least this, whatever the carriers add.
	if held > limit {
		return 0, false, nil
	}
	ca, okA, err := revolveclearance.BuildRevolveClearanceCarriers(budget, s.rp)
	if err != nil || !okA {
		return 0, false, err
	}
	cb, okB, err := revolveclearance.BuildRevolveClearanceCarriers(budget, w.rp)
	if err != nil || !okB {
		return 0, false, err
	}
	da, db := ca.Delta, cb.Delta
	out := math.Max(math.Max(2*da, 2*db), proofbound.AbsSumUpper(held, da, db))
	if len(s.tools) > 0 {
		far, ok, err := farthest(budget, s.rp, s.tools)
		if err != nil || !ok {
			return 0, false, err
		}
		// The point where the boundaries meet must stay beyond every tool.
		beyond, _ := nearest.Float64()
		if !(beyond > proofbound.AbsSumUpper(far, da, db, 1e-9*(1+far))) {
			return 0, false, nil
		}
	}
	if proofbound.IsNonFinite(out) {
		return 0, false, nil
	}
	return out, true, nil
}
