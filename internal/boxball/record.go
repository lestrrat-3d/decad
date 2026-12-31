// Package boxball builds the union, difference and common part of a box and a ball centred on a box edge or corner,
// and the cut of the ball by a box that covers one of its octants.
package boxball

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/contactbox"
	"github.com/lestrrat-3d/decad/internal/contactround"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// kind says which solid a Payload records.
type kind uint8

const (
	joined  kind = iota // the box and the ball
	notched             // the box less the ball
	overlap             // the part the box and the ball share
	bitten              // the ball less the octant of a box
)

// Payload records the proven supports and source faces of a centred Boolean.
type Payload struct {
	lo, hi, center [3]float64
	ballLo, ballHi [3]float64
	inward         [3]int // ±1 along an axis from a cut support, 0 along a shared edge
	radius         float64
	supports       int
	kind           kind
	faces          [3][2]*topo.Face
	sphere         *topo.Face
}

// Transform returns the placement of the recorded box and ball.
func (p Payload) Transform() r3.Transform { return r3.Identity() }

// Placed rebuilds an unchanged record. Other placements use the ordinary Boolean.
func (p Payload) Placed(ctx context.Context, env topo.Env, t r3.Transform) (*topo.Body, error) {
	if t != r3.Identity() {
		return nil, fmt.Errorf("%w: a moved box and ball use their ordinary mesh Boolean", decaderr.ErrUnsupported)
	}
	return p.build(ctx, env)
}

// ProvesSimple holds because the planar and spherical patches meet only on their shared rims.
func (p Payload) ProvesSimple(context.Context) bool { return true }

// Union tries the centred join in either operand order.
func Union(ctx context.Context, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	return either(ctx, env, a, b, joined)
}

// Intersect tries the centred common part in either operand order.
func Intersect(ctx context.Context, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	return either(ctx, env, a, b, overlap)
}

func either(ctx context.Context, env topo.Env, a, b *topo.Body, k kind) (*topo.Body, bool, error) {
	src, ok := contactbox.SourceBoxAtPose(a, r3.Identity())
	if !ok {
		a, b = b, a
		src, ok = contactbox.SourceBoxAtPose(a, r3.Identity())
	}
	if !ok {
		return nil, false, nil
	}
	return centred(ctx, env, src, b, k)
}

// centred builds k where the ball's centre lies on an edge or corner of the box src.
func centred(ctx context.Context, env topo.Env, src contactbox.SourceBox, ball *topo.Body, k kind) (*topo.Body, bool, error) {
	p, c, ok := admit(src, ball)
	if !ok {
		return nil, false, nil
	}
	p.kind = k
	for i := range 3 {
		lo, hi := src.Lo[i], src.Hi[i]
		l, h := proof.DySubScalar(c.Center[i], c.Radius), proof.DyAdd(c.Center[i], c.Radius)
		// Prove that the ball crosses only the supports containing its centre.
		switch {
		case proof.DyCmp(c.Center[i], lo) == 0 && proof.DyCmp(h, hi) < 0:
			p.inward[i] = 1
		case proof.DyCmp(c.Center[i], hi) == 0 && proof.DyCmp(l, lo) > 0:
			p.inward[i] = -1
		case proof.DyCmp(l, lo) > 0 && proof.DyCmp(h, hi) < 0:
		default:
			return nil, false, nil
		}
		if !p.hold(i, lo, hi, c.Center[i], l, h) {
			return nil, false, nil
		}
		if p.inward[i] != 0 {
			p.supports++
		}
	}
	if p.supports < 2 {
		return nil, false, nil
	}
	return p.finish(ctx, env)
}

// Cut tries the box a less the centred ball b, and the ball a less the box b.
func Cut(ctx context.Context, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	if src, ok := contactbox.SourceBoxAtPose(a, r3.Identity()); ok {
		if out, hit, err := centred(ctx, env, src, b, notched); hit || err != nil {
			return out, hit, err
		}
	}
	return bite(ctx, env, a, b)
}

// bite tries the ball a less the box b, where the ball's centre is a corner of the box and the box reaches past the
// ball along all three axes from it.
func bite(ctx context.Context, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	src, ok := contactbox.SourceBoxAtPose(b, r3.Identity())
	if !ok {
		return nil, false, nil
	}
	p, c, ok := admit(src, a)
	if !ok {
		return nil, false, nil
	}
	p.kind, p.supports = bitten, 3
	for i := range 3 {
		lo, hi := src.Lo[i], src.Hi[i]
		l, h := proof.DySubScalar(c.Center[i], c.Radius), proof.DyAdd(c.Center[i], c.Radius)
		switch {
		case proof.DyCmp(c.Center[i], lo) == 0 && proof.DyCmp(h, hi) < 0:
			p.inward[i] = 1
		case proof.DyCmp(c.Center[i], hi) == 0 && proof.DyCmp(l, lo) > 0:
			p.inward[i] = -1
		default:
			return nil, false, nil
		}
		if !p.hold(i, lo, hi, c.Center[i], l, h) {
			return nil, false, nil
		}
	}
	return p.finish(ctx, env)
}

// admit reads the ball and keeps the faces of both sources.
func admit(src contactbox.SourceBox, ball *topo.Body) (Payload, contactround.SphereProof, bool) {
	revolve, _ := ball.Payload.(revolveplan.Payload)
	c, ok := contactround.SphereAtPose(ball, r3.Identity())
	if !ok || revolve.OriginRest != (r3.Vec{}) {
		return Payload{}, c, false
	}
	p := Payload{faces: src.Faces, sphere: c.Face}
	p.radius, ok = c.Radius.Float64()
	return p, c, ok && p.radius > 0
}

// hold keeps axis i of the box and the ball where floats hold every value exactly.
func (p *Payload) hold(i int, lo, hi, c, l, h proof.Dyadic) bool {
	dst := [...]*float64{&p.lo[i], &p.hi[i], &p.center[i], &p.ballLo[i], &p.ballHi[i]}
	for j, n := range [...]proof.Dyadic{lo, hi, c, l, h} {
		value, exact := n.Float64()
		if !exact || !measurement.FiniteValues(value) {
			return false
		}
		*dst[j] = value
	}
	return true
}

// finish builds the body, and leaves the pair to the ordinary route where it cannot.
func (p Payload) finish(ctx context.Context, env topo.Env) (*topo.Body, bool, error) {
	out, err := p.build(ctx, env)
	if err != nil && ctx.Err() == nil {
		return nil, false, nil
	}
	return out, err == nil, err
}

func xyz(p [3]float64) r3.Vec { return r3.NewVec(p[0], p[1], p[2]) }

func axis(i, sign int) r3.Vec {
	var v [3]float64
	v[i] = float64(sign)
	return xyz(v)
}

func (p Payload) rim(i, sign int) [3]float64 {
	out := p.center
	out[i] = p.ballLo[i]
	if sign > 0 {
		out[i] = p.ballHi[i]
	}
	return out
}

// patch is one planar face of the record: its source face, its outward side along axis, and its boundary counter-
// clockwise in the coordinates u and v.
type patch struct {
	src        *topo.Face
	reversed   bool
	u, v       int
	points     [][3]float64
	directions map[[3]float64]r3.Vec // the sphere points among points
	area       proofbound.BoundedScalar
}

// patches are the six trimmed box faces of a join or a notch, the two half or three quarter discs of a common part, or
// the three quarter discs of a bite.
func (p Payload) patches() []patch {
	switch p.kind {
	case bitten:
		return p.quarterDiscs()
	case overlap:
		return p.sectors()
	}
	out := make([]patch, 0, 6)
	for i := range 3 {
		for side := range 2 {
			f := patch{src: p.faces[i][side], u: (i + 1) % 3, v: (i + 2) % 3}
			f.reversed = f.src.Reversed
			if side == 0 {
				f.u, f.v = f.v, f.u
			}
			f.points, f.directions = p.loop(i, side)
			f.area = p.planeArea(i, len(f.directions) != 0)
			out = append(out, f)
		}
	}
	return out
}

// quarterDiscs are the box's faces through the ball's centre, turned over to face the removed octant.
func (p Payload) quarterDiscs() []patch {
	out := make([]patch, 0, 3)
	area := proofbound.BoundedMul(p.diskArea(), exact(0.25))
	for i := range 3 {
		side, u, v := 0, (i+1)%3, (i+2)%3
		if p.inward[i] < 0 {
			side, u, v = 1, v, u
		}
		first, second := u, v
		if p.inward[u]*p.inward[v] < 0 {
			first, second = v, u
		}
		a, b := p.rim(first, p.inward[first]), p.rim(second, p.inward[second])
		out = append(out, patch{src: p.faces[i][side], reversed: !p.faces[i][side].Reversed, u: u, v: v,
			points: [][3]float64{p.center, a, b}, area: area,
			directions: map[[3]float64]r3.Vec{a: axis(first, p.inward[first]), b: axis(second, p.inward[second])}})
	}
	return out
}

// sectors are the faces of a common part that lie on the box: on each face through the ball's centre, the half disc an
// edge leaves or the quarter disc a corner leaves.
func (p Payload) sectors() []patch {
	out := make([]patch, 0, 3)
	area := proofbound.BoundedMul(p.diskArea(), exact(1/float64(int(1)<<(p.supports-1))))
	for i := range 3 {
		if p.inward[i] == 0 {
			continue
		}
		side, u, v := 0, (i+2)%3, (i+1)%3
		if p.inward[i] < 0 {
			side, u, v = 1, v, u
		}
		c := (i + 1) % 3 // the other cut axis of an edge
		if p.inward[c] == 0 {
			c = (i + 2) % 3
		}
		f := patch{src: p.faces[i][side], reversed: p.faces[i][side].Reversed, u: u, v: v, area: area,
			directions: map[[3]float64]r3.Vec{}}
		add := func(a, sign int) {
			q := p.rim(a, sign)
			f.points = append(f.points, q)
			f.directions[q] = axis(a, sign)
		}
		if p.supports == 3 {
			first, second := u, v
			if p.inward[u]*p.inward[v] < 0 {
				first, second = v, u
			}
			f.points = append(f.points, p.center)
			add(first, p.inward[first])
			add(second, p.inward[second])
		} else {
			free := 3 - i - c
			// The turn from the edge axis towards the other cut axis is counter-clockwise where it goes from u to v
			// and c points along v, or from v to u and c points against u.
			sign := p.inward[c]
			if free != u {
				sign = -sign
			}
			add(free, sign)
			add(c, p.inward[c])
			add(free, -sign)
		}
		out = append(out, f)
	}
	return out
}

// arc reports whether the boundary from a to the next point, with those sphere directions, is a quarter circle. A
// radius has no direction at the centre, and a diameter has opposite ones.
func arc(a, b r3.Vec) bool { return a != (r3.Vec{}) && b != (r3.Vec{}) && a.Add(b) != (r3.Vec{}) }

// loop describes a plane rectangle, replacing its covered corner or edge
// interval by two or three axial points of the sphere.
func (p Payload) loop(i, side int) (points [][3]float64, directions map[[3]float64]r3.Vec) {
	u, v := (i+1)%3, (i+2)%3
	if side == 0 {
		u, v = v, u
	}
	start := p.lo
	if side == 1 {
		start[i] = p.hi[i]
	}
	box := [4][3]float64{start, start, start, start}
	box[1][u], box[2][u] = p.hi[u], p.hi[u]
	box[2][v], box[3][v] = p.hi[v], p.hi[v]
	directions = make(map[[3]float64]r3.Vec)
	if p.inward[i] != 1-2*side {
		return box[:], directions
	}
	addRim := func(a, sign int) {
		q := p.rim(a, sign)
		points = append(points, q)
		directions[q] = axis(a, sign)
	}
	for j, from := range box {
		to := box[(j+1)%4]
		if p.supports == 3 && from == p.center {
			prev := box[(j+3)%4]
			if prev[u] != from[u] {
				addRim(u, p.inward[u])
				addRim(v, p.inward[v])
			} else {
				addRim(v, p.inward[v])
				addRim(u, p.inward[u])
			}
			continue
		}
		points = append(points, from)
		if p.supports == 2 {
			free, cut := u, v
			if p.inward[free] != 0 {
				free, cut = cut, free
			}
			if from[cut] == p.center[cut] && to[cut] == p.center[cut] {
				sign := 1
				if from[free] < to[free] {
					sign = -1
				}
				addRim(free, sign)
				addRim(cut, p.inward[cut])
				addRim(free, -sign)
			}
		}
	}
	return points, directions
}

func (p Payload) build(ctx context.Context, env topo.Env) (*topo.Body, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	a := env.Alloc
	b := a.NewBody()
	b.Doc, b.Kind, b.Solid, b.Payload = env.Doc, topo.BodySolid, true, p
	b.Origin = provenance.Ref{Producer: env.Ref, Role: provenance.RoleBody}
	lump, shell := a.NewLump(), a.NewFaceShell()
	b.Lumps, lump.Shells = []*topo.Lump{lump}, []*topo.FaceShell{shell}
	vertices := map[[3]float64]*topo.Vertex{}
	lines := map[[2][3]float64]*topo.Edge{}
	var rim []topo.CoEdge
	vertex := func(q [3]float64) *topo.Vertex {
		v := vertices[q]
		if v == nil {
			v = topobuild.NewVertex(a, topo.Vertex{Position: xyz(q), Bound: units.Millimeters(0)})
			vertices[q] = v
		}
		return v
	}
	patches := p.patches()
	for _, patch := range patches {
		src, points, arcDirs := patch.src, patch.points, patch.directions
		f := topobuild.NewFace(a, topo.Face{Body: b, Surface: src.Surface, Reversed: patch.reversed,
			HasAxialDelta: true, Origins: slices.Clone(src.Origins), Upstream: slices.Clone(src.Upstream)})
		f.Area, f.AreaBound = patch.area.Value, patch.area.Bound
		var uses []topo.CoEdge
		for j, from := range points {
			to := points[(j+1)%len(points)]
			start, end := vertex(from), vertex(to)
			edge := lines[[2][3]float64{to, from}]
			if u, v := arcDirs[from], arcDirs[to]; arc(u, v) {
				length := proofbound.BoundedMul(piScalar(), proofbound.BoundedMul(exact(p.radius), exact(0.5)))
				edge = topobuild.NewEdge(a, topo.Edge{Start: start, End: end, CurveBounded: true, CurveDirected: true, Convex: p.kind != joined,
					Curve:  surfacegeom.Arc3{Center: xyz(p.center), Axis: u.Cross(v), Radius: units.Millimeters(p.radius)},
					Length: length.Value, LengthBound: length.Bound})
				rim = append(rim, topo.CoEdge{Edge: edge})
			} else if edge == nil {
				length := exact(0)
				for k := range 3 {
					if from[k] != to[k] {
						length = proofbound.BoundedSub(exact(max(from[k], to[k])), exact(min(from[k], to[k])))
					}
				}
				edge = topobuild.NewEdge(a, topo.Edge{Start: start, End: end, Curve: surfacegeom.Line3{},
					Convex: p.kind != bitten, CurveBounded: true, Length: length.Value, LengthBound: length.Bound})
				lines[[2][3]float64{from, to}] = edge
			}
			edge.Faces = append(edge.Faces, f)
			uses = append(uses, topo.CoEdge{Edge: edge, Forward: start == edge.Start})
		}
		f.Loops = []*topo.Loop{topobuild.NewLoop(a, topo.Loop{Outer: true, CoEdges: uses})}
		shell.Faces = append(shell.Faces, f)
	}
	sphere := topobuild.NewFace(a, topo.Face{Body: b, Reversed: p.kind == notched,
		Surface: surfacegeom.Sphere{Center: xyz(p.center), Radius: units.Millimeters(p.radius)},
		Origins: slices.Clone(p.sphere.Origins), Upstream: slices.Clone(p.sphere.Upstream)})
	area := p.sphereArea()
	sphere.Area, sphere.AreaBound = area.Value, area.Bound
	for _, use := range rim {
		use.Edge.Faces = append(use.Edge.Faces, sphere)
	}
	for i := range len(rim) - 1 {
		j := slices.IndexFunc(rim[i+1:], func(use topo.CoEdge) bool { return use.Edge.End == rim[i].Edge.Start })
		if j < 0 {
			return nil, fmt.Errorf("%w: the sphere rim does not sew", decaderr.ErrUnsupported)
		}
		j += i + 1
		rim[i+1], rim[j] = rim[j], rim[i+1]
	}
	if len(rim) < 3 || rim[len(rim)-1].Edge.Start != rim[0].Edge.End {
		return nil, fmt.Errorf("%w: the sphere rim does not close", decaderr.ErrUnsupported)
	}
	sphere.Loops = []*topo.Loop{topobuild.NewLoop(a, topo.Loop{Outer: true, CoEdges: rim})}
	shell.Faces = append(shell.Faces, sphere)
	switch p.kind {
	case bitten:
		p.measureCut(b, shell.Faces)
	case overlap:
		p.measureOverlap(b, shell.Faces)
	default:
		p.measure(b, shell.Faces)
	}
	return b, topobuild.ValidateAnalyticMeasurements(b)
}

func exact(v float64) proofbound.BoundedScalar { return proofbound.ExactScalar(v) }

func piScalar() proofbound.BoundedScalar {
	iv := proofbound.Interval(proofbound.PiLower, proofbound.PiUpper)
	return proofbound.MeasuredScalar(math.Pi, proofbound.IntervalFloatError(iv, math.Pi))
}

// Spread returns the ball's six axis points for a bite, which all lie on the solid. The others are read at their
// corners.
func (p Payload) Spread() ([]r3.Vec, bool) {
	if p.kind != bitten {
		return nil, false
	}
	var out []r3.Vec
	for i := range 3 {
		out = append(out, xyz(p.rim(i, -1)), xyz(p.rim(i, 1)))
	}
	return out, true
}

// Bite reports that the record is the ball less one octant.
func (p Payload) Bite() bool { return p.kind == bitten }

// Carved reports that the record is not the join: it is the part of one operand that the other leaves or shares. Its
// ordinary Boolean reads distances, gaps and moments closer than the record's own mesh does.
func (p Payload) Carved() bool { return p.kind != joined }

// covered reports whether the sphere face is the part of the sphere inside the box.
func (p Payload) covered() bool { return p.kind == notched || p.kind == overlap }

// Meets reports whether the box from lo to hi, each side uncertain by bound, may reach the ball's box.
func (p Payload) Meets(lo, hi r3.Vec, bound float64) bool {
	a, b := [3]float64{lo.X, lo.Y, lo.Z}, [3]float64{hi.X, hi.Y, hi.Z}
	for i := range 3 {
		if p.ballHi[i] < math.Nextafter(a[i]-bound, math.Inf(-1)) || math.Nextafter(b[i]+bound, math.Inf(1)) < p.ballLo[i] {
			return false
		}
	}
	return true
}

// Side places the finite point q against a cut, exactly: -1 in the solid, 0 on its boundary and 1 outside it.
func (p Payload) Side(q r3.Vec) int {
	at := [3]float64{q.X, q.Y, q.Z}
	r := proof.MustDyOf(p.radius)
	square := proof.DyZero()
	on, beyond := 0, 0 // the axes on which q lies on a cutting plane, and strictly on the removed side of one
	for i := range 3 {
		d := proof.DySubScalar(proof.MustDyOf(at[i]), proof.MustDyOf(p.center[i]))
		square = proof.DyAdd(square, proof.DyMul(d, d))
		switch sign := d.Sign() * p.inward[i]; {
		case sign == 0:
			on++
		case sign > 0:
			beyond++
		}
	}
	radial := proof.DyCmp(square, proof.DyMul(r, r))
	switch {
	case radial > 0 || beyond == 3:
		return 1
	case on+beyond == 3: // on a quarter disc
		return 0
	default:
		return radial
	}
}
