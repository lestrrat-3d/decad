package turnedoutline

import (
	"context"
	"errors"
	"math"
	"slices"

	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/boolupstream"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/revolveboretess"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Result is what Boolean found: the body, or that the two parts are proven to share nothing.
type Result struct {
	Body  *topo.Body
	Empty bool
}

// Boolean does op on two round parts about one line (agent-docs/prism-boolean-design.md Part M). It answers false, never
// an error of its own, where either is no such part, where they stand on different lines, or where the result is none
// that turned or extruded records state. apartAllowed admits a result of several solids, kept apart
// (booleandispatch.Hooks.Inset): the second shape of such a record is built with it unset.
func Boolean(ctx context.Context, op meshbool.OperationKind, env topo.Env, a, b *topo.Body, apartAllowed bool) (Result, bool, error) {
	x, ok := read(a)
	if !ok {
		return Result{}, false, ctx.Err()
	}
	y, ok := read(b)
	if !ok || x.axis != y.axis {
		return Result{}, false, ctx.Err()
	}
	g := gridOf(x, y)
	budget := proofbound.NewWorkBudget(ctx)
	inX, err := g.fill(budget, x.rects)
	if err != nil {
		return Result{}, false, err
	}
	inY, err := g.fill(budget, y.rects)
	if err != nil {
		return Result{}, false, err
	}
	// Two parts that fill the same cells are one solid twice. The routes that keep an operand state it with its own
	// readings and names, which no record built here repeats.
	if slices.Equal(inX.in, inY.in) {
		return Result{}, false, ctx.Err()
	}
	out := newMask(inX.nr, inX.nz)
	for c := range out.in {
		switch op {
		case meshbool.OpUnion:
			out.in[c] = inX.in[c] || inY.in[c]
		case meshbool.OpCut:
			out.in[c] = inX.in[c] && !inY.in[c]
		case meshbool.OpIntersect:
			out.in[c] = inX.in[c] && inY.in[c]
		default:
			return Result{}, false, nil
		}
	}
	if !slices.Contains(out.in, true) {
		return Result{Empty: true}, op == meshbool.OpIntersect && apart(inX, inY), ctx.Err()
	}
	if op == meshbool.OpCut && slices.Equal(out.in, inX.in) || !out.plain() {
		return Result{}, false, ctx.Err()
	}
	pieces := out.pieces()
	if len(pieces) > 1 && !apartAllowed || len(pieces) > apartrecord.MaxParts || thin(g, out) {
		return Result{}, false, ctx.Err()
	}
	body, err := build(ctx, op, env, g, pieces, x, y, a, b)
	if errors.Is(err, decaderr.ErrUnsupported) || err == nil && body == nil {
		return Result{}, false, ctx.Err()
	}
	return Result{Body: body}, err == nil, err
}

// thin reports a wall of the result, or a slot in it, narrower than twice the mesher's floor (tessellation's section
// clearance: 1e-9 of the section's span and four ulps of its largest coordinate). No mesh of the record reads it, and
// the ordinary result's own mesh may not be free of a gap shift, so a later operation could lose an answer. A step that
// narrow keeps the record: Tessellate and later operations read the kept mesh.
func thin(g grid, out mask) bool {
	rFar, zFar := g.r[len(g.r)-1], math.Max(math.Abs(g.z[0]), math.Abs(g.z[len(g.z)-1]))
	far := math.Max(rFar, zFar)
	floor := 2 * (1e-9*math.Hypot(rFar, g.z[len(g.z)-1]-g.z[0]) + 4*(math.Nextafter(far, math.Inf(1))-far))
	// closed says that the low end of a line bounds an empty run too: the axis closes a bore, and nothing lies below a
	// part.
	narrow := func(at []float64, lines int, closed bool, in func(line, k int) bool) bool {
		n := len(at) - 1
		for line := range lines {
			for k, end := 0, 0; k < n; k = end {
				for end = k + 1; end < n && in(line, end) == in(line, k); end++ {
				}
				// A run of material is a wall wherever it is. A run of empty cells is a slot between two of material.
				if at[end]-at[k] <= floor && (in(line, k) || (closed || k > 0) && end < n) {
					return true
				}
			}
		}
		return false
	}
	return narrow(g.r, out.nz, true, func(j, i int) bool { return out.at(i, j) }) ||
		narrow(g.z, out.nr, false, func(i, j int) bool { return out.at(i, j) })
}

// build makes the body of one piece, or keeps several as solids that are apart. A nil body with no error is a miss.
func build(ctx context.Context, op meshbool.OperationKind, env topo.Env, g grid, pieces []mask,
	x, y part, a, b *topo.Body) (*topo.Body, error) {
	if len(pieces) == 1 {
		return buildPiece(ctx, env, g, pieces[0], x, y)
	}
	scratch := env
	scratch.Alloc = revolveboretess.ScratchAlloc{}
	var joined *topo.Body
	for n, piece := range pieces {
		body, err := buildPiece(ctx, scratch, g, piece, x, y)
		if err != nil || body == nil {
			return nil, err
		}
		// An extruded piece takes its operand faces' names here; a turned one states them in its record.
		if err := boolupstream.Attach(ctx, op, body, a, b); err != nil {
			return nil, err
		}
		if joined == nil {
			joined = body
			continue
		}
		into := scratch
		if n == len(pieces)-1 {
			into = env
		}
		next, ok, err := apartrecord.Union(ctx, into, joined, body)
		if err != nil || !ok {
			return nil, err
		}
		joined = next
	}
	return joined, nil
}

func buildPiece(ctx context.Context, env topo.Env, g grid, piece mask, x, y part) (*topo.Body, error) {
	corners := piece.corners()
	// A bare prism takes its faces' names from the operands afterwards, which drops every name of a curved wall that two
	// operand walls lie near. Such a wall is stated by a turned record.
	if len(corners) == 4 && x.prism != nil && !crowdedWall(g, corners, x, y) {
		lo, hi := corners[0], corners[2]
		if p, ok := extruded(*x.prism, g.r[lo[0]], g.r[hi[0]], g.z[lo[1]], g.z[hi[1]]); ok {
			return prismrecord.Build(ctx, env, p, freeform.NewFreeformWork())
		}
	}
	return turned(ctx, env, g, corners, x, y)
}

// wallNear is how far apart, as a part of one plus the radius, two curved walls still read as one to the generic
// reader of names (boolupstream admits 1e-9 of one plus both radii), with room to spare.
const wallNear = 1e-6

// crowdedWall reports that two operand walls lie along or near one curved wall of the rectangle with these corners, two
// of the parts' or two of one part's.
func crowdedWall(g grid, corners [][2]int, x, y part) bool {
	z0, z1 := g.z[corners[0][1]], g.z[corners[2][1]]
	for _, r := range []float64{g.r[corners[0][0]], g.r[corners[2][0]]} {
		if r == 0 {
			continue // the axis
		}
		n := 0
		for _, e := range slices.Concat(x.edges, y.edges) {
			if e.wall && math.Abs(e.at-r) <= wallNear*(1+r) && e.lo < z1 && z0 < e.hi {
				n++
			}
		}
		if n > 1 {
			return true
		}
	}
	return false
}

// extruded is the prism in like's frame about like's circle, from radius r0 to r1 and height z0 to z1.
func extruded(like prismrecord.Payload, r0, r1, z0, z1 float64) (prismrecord.Payload, bool) {
	outer, ok := circle(like.Profile.Outer)
	if !ok {
		return prismrecord.Payload{}, false
	}
	k, sign, ok := unit(like.Frame.N())
	if !ok {
		return prismrecord.Payload{}, false
	}
	o := like.Frame.Origin()
	origin := [3]float64{o.X, o.Y, o.Z}[k]
	l0, ok0 := sum(sign*z0, -sign*origin)
	l1, ok1 := sum(sign*z1, -sign*origin)
	if !ok0 || !ok1 {
		return prismrecord.Payload{}, false
	}
	ring := func(r float64, ccw bool) sectionrecord.LoopRecord {
		c := sectionrecord.CircleSeg{Center: outer.Center, Radius: units.Millimeters(r), CCW: ccw, TEnd: 1}
		if !ccw {
			c.TStart, c.TEnd = 1, 0
		}
		return sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{c}}
	}
	profile := momentinput.Profile{Outer: ring(r1, true)}
	if r0 > 0 {
		profile.Holes = []sectionrecord.LoopRecord{ring(r0, false)}
	}
	return prismrecord.Payload{Profile: profile, Frame: like.Frame, Xform: like.Xform,
		Z0: math.Min(l0, l1), Z1: math.Max(l0, l1)}, true
}

// turned is the full turn of the outline through the grid points corners, its walls named after the operand faces they
// lie on.
func turned(ctx context.Context, env topo.Env, g grid, corners [][2]int, x, y part) (*topo.Body, error) {
	points := make([]sectionrecord.Point2, len(corners))
	for i, c := range corners {
		points[i] = sectionrecord.Point2{U: g.r[c[0]], V: g.z[c[1]]}
	}
	segs := make([]sectionrecord.CurveSegment, len(points))
	names := make([][]provenance.Ref, len(points))
	for i, p := range points {
		q := points[(i+1)%len(points)]
		segs[i] = sectionrecord.LineSeg{Start: p, End: q, TEnd: 1}
		wall := p.U == q.U
		if wall && p.U == 0 {
			continue
		}
		at, lo, hi := p.U, math.Min(p.V, q.V), math.Max(p.V, q.V)
		if !wall {
			at, lo, hi = p.V, math.Min(p.U, q.U), math.Max(p.U, q.U)
		}
		for _, e := range slices.Concat(x.edges, y.edges) {
			if e.wall != wall || e.at != at || !(e.lo < hi && lo < e.hi) {
				continue
			}
			for _, ref := range e.names {
				if !slices.Contains(names[i], ref) {
					names[i] = append(names[i], ref)
				}
			}
		}
		if len(names[i]) == 0 {
			return nil, nil //nolint:nilnil // no operand face states this wall, so the caller misses
		}
	}
	k, at := x.axis.k, x.axis.at
	var origin, along, across [3]float64
	origin[(k+1)%3], origin[(k+2)%3] = at[0], at[1]
	along[k], across[(k+1)%3] = 1, 1
	vec := func(c [3]float64) r3.Vec { return r3.NewVec(c[0], c[1], c[2]) }
	frame, err := r3.NewFrame(vec(origin), vec(across), vec(along))
	if err != nil {
		return nil, nil //nolint:nilnil,nilerr // as above
	}
	profile := momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: segs}}
	work := freeform.NewFreeformWork()
	ax, side, err := revolveplan.ResolveAxisSide(ctx, profile, revolveaxis.Line2{DV: 1}, work)
	if err != nil {
		return nil, err
	}
	phi0, phi1, den := 0.0, 2*math.Pi, revolveangle.FullTurn()
	// The resolved axis takes a radius within its snap tolerance for the axis itself, which would close a thin bore. The
	// record states the outline only where every nonzero radius stays clear of that.
	for _, p := range points {
		if p.U != 0 && !(p.U > ax.SnapTol) {
			return nil, nil //nolint:nilnil // the caller misses
		}
	}
	if side < 0 {
		phi0, phi1 = -phi1, -phi0
		den.Phi0, den.Phi1 = den.Phi1.Neg(), den.Phi0.Neg()
	}
	return revolveplan.Build(ctx, env, revolveplan.Payload{
		Profile: profile, Frame: frame, Ax: ax, Phi0: phi0, Phi1: phi1, Full: true, Den: den,
		Xform: x.axis.xform, RadialProof: ax.RadialProof, SourceSideOrigins: [][][]provenance.Ref{names},
	}, work)
}
