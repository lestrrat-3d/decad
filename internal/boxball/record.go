// Package boxball builds the union of a box and a ball centred on a box edge or corner.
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

// Payload records the proven supports and source faces of a centred join.
type Payload struct {
	lo, hi, center [3]float64
	ballLo, ballHi [3]float64
	inward         [3]int // ±1 along an axis from a cut support, 0 along a shared edge
	radius         float64
	supports       int
	faces          [3][2]*topo.Face
	sphere         *topo.Face
}

// Transform returns the placement of the recorded box and ball.
func (p Payload) Transform() r3.Transform { return r3.Identity() }

// Placed rebuilds an unchanged record. Other placements use the ordinary union.
func (p Payload) Placed(ctx context.Context, env topo.Env, t r3.Transform) (*topo.Body, error) {
	if t != r3.Identity() {
		return nil, fmt.Errorf("%w: a moved box and ball use their ordinary mesh union", decaderr.ErrUnsupported)
	}
	return p.build(ctx, env)
}

// ProvesSimple holds because the planar and spherical patches meet only on their shared rims.
func (p Payload) ProvesSimple(context.Context) bool { return true }

// Union tries the centred shape in either operand order.
func Union(ctx context.Context, env topo.Env, a, b *topo.Body) (*topo.Body, bool, error) {
	box, ok := contactbox.SourceBoxAtPose(a, r3.Identity())
	if !ok {
		a, b = b, a
		box, ok = contactbox.SourceBoxAtPose(a, r3.Identity())
	}
	if !ok {
		return nil, false, nil
	}
	revolve, _ := b.Payload.(revolveplan.Payload)
	ball, ok := contactround.SphereAtPose(b, r3.Identity())
	if !ok || revolve.OriginRest != (r3.Vec{}) {
		return nil, false, nil
	}
	p := Payload{faces: box.Faces, sphere: ball.Face}
	if p.radius, ok = ball.Radius.Float64(); !ok || !(p.radius > 0) {
		return nil, false, nil
	}
	for i, c := range ball.Center {
		lo, hi := box.Lo[i], box.Hi[i]
		l, h := proof.DySubScalar(c, ball.Radius), proof.DyAdd(c, ball.Radius)
		// Prove that the ball crosses only the supports containing its centre.
		switch {
		case proof.DyCmp(c, lo) == 0 && proof.DyCmp(h, hi) < 0:
			p.inward[i] = 1
		case proof.DyCmp(c, hi) == 0 && proof.DyCmp(l, lo) > 0:
			p.inward[i] = -1
		case proof.DyCmp(l, lo) > 0 && proof.DyCmp(h, hi) < 0:
		default:
			return nil, false, nil
		}
		dst := [...]*float64{&p.lo[i], &p.hi[i], &p.center[i], &p.ballLo[i], &p.ballHi[i]}
		for j, n := range [...]proof.Dyadic{lo, hi, c, l, h} {
			value, exact := n.Float64()
			if !exact || !measurement.FiniteValues(value) {
				return nil, false, nil
			}
			*dst[j] = value
		}
		if p.inward[i] != 0 {
			p.supports++
		}
	}
	if p.supports < 2 {
		return nil, false, nil
	}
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

// loop describes a plane rectangle, replacing its covered corner or edge
// interval by two or three axial points of the sphere.
func (p Payload) loop(i, side int) (points [][3]float64, directions map[[3]float64]r3.Vec) {
	u, v := (i+1)%3, (i+2)%3
	if side == 0 {
		u, v = v, u
	}
	var box [4][3]float64
	for j := range box {
		box[j] = p.lo
		if side == 1 {
			box[j][i] = p.hi[i]
		}
		if j == 1 || j == 2 {
			box[j][u] = p.hi[u]
		}
		if j >= 2 {
			box[j][v] = p.hi[v]
		}
	}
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
	for i := range 3 {
		for side := range 2 {
			src := p.faces[i][side]
			points, arcDirs := p.loop(i, side)
			f := topobuild.NewFace(a, topo.Face{Body: b, Surface: src.Surface, Reversed: src.Reversed,
				HasAxialDelta: true, Origins: slices.Clone(src.Origins), Upstream: slices.Clone(src.Upstream)})
			area := p.planeArea(i, len(arcDirs) != 0)
			f.Area, f.AreaBound = area.Value, area.Bound
			var uses []topo.CoEdge
			for j, from := range points {
				to := points[(j+1)%len(points)]
				start, end := vertex(from), vertex(to)
				edge := lines[[2][3]float64{to, from}]
				if u, v := arcDirs[from], arcDirs[to]; u != (r3.Vec{}) && v != (r3.Vec{}) {
					length := proofbound.BoundedMul(piScalar(), proofbound.BoundedMul(exact(p.radius), exact(0.5)))
					edge = topobuild.NewEdge(a, topo.Edge{Start: start, End: end, CurveBounded: true, CurveDirected: true,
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
						Convex: true, CurveBounded: true, Length: length.Value, LengthBound: length.Bound})
					lines[[2][3]float64{from, to}] = edge
				}
				edge.Faces = append(edge.Faces, f)
				uses = append(uses, topo.CoEdge{Edge: edge, Forward: start == edge.Start})
			}
			f.Loops = []*topo.Loop{topobuild.NewLoop(a, topo.Loop{Outer: true, CoEdges: uses})}
			shell.Faces = append(shell.Faces, f)
		}
	}
	sphere := topobuild.NewFace(a, topo.Face{Body: b,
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
	p.measure(b, shell.Faces)
	return b, topobuild.ValidateAnalyticMeasurements(b)
}

func exact(v float64) proofbound.BoundedScalar { return proofbound.ExactScalar(v) }

func piScalar() proofbound.BoundedScalar {
	iv := proofbound.Interval(proofbound.PiLower, proofbound.PiUpper)
	return proofbound.MeasuredScalar(math.Pi, proofbound.IntervalFloatError(iv, math.Pi))
}
