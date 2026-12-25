// Package helicalsweep builds a centered circular Sweep over a helical path.
package helicalsweep

import (
	"context"
	"fmt"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/coil"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/helicalpath"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	b "github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// Payload records the circular solid. held is its mesh, made for the first reader that asks.
type Payload struct {
	path  helicalpath.Record
	wire  b.RatInterval
	xform r3.Transform
	held  *heldWire
}

// Build reads the whole centered circle from the authenticated section.
func Build(ctx context.Context, env topo.Env, profile momentinput.Profile, path helicalpath.Record) (*topo.Body, error) {
	if len(profile.Holes) != 0 || len(profile.Outer.Segments) != 1 {
		return nil, fmt.Errorf("%w: a helical sweep needs one centered whole circle", decaderr.ErrUnsupported)
	}
	circle, ok := profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok || circle.Center.U != 0 || circle.Center.V != 0 ||
		!(circle.TStart == 0 && circle.TEnd == 1 || circle.TStart == 1 && circle.TEnd == 0) {
		return nil, fmt.Errorf("%w: a helical sweep needs one centered whole circle", decaderr.ErrUnsupported)
	}
	wire, err := helicalpath.Magnitude(circle.Radius, units.Length, false)
	if err != nil {
		return nil, err
	}
	return build(ctx, env, Payload{path: path, wire: b.PointInterval(proofarith.FloatRat(wire)), xform: r3.Identity()})
}

func build(ctx context.Context, env topo.Env, payload Payload) (*topo.Body, error) {
	place, err := readPlacement(payload.xform)
	if err != nil {
		return nil, err
	}
	if err := proveSeparation(ctx, payload.path, payload.wire); err != nil {
		return nil, err
	}
	held, err := newHeldWire(ctx, payload, place)
	if err != nil {
		return nil, err
	}
	body := env.Alloc.NewBody()
	body.Doc, body.Kind, body.Solid = env.Doc, topo.BodySolid, true
	body.Origin = provenance.Ref{Producer: env.Ref, Role: provenance.RoleBody}
	shape := readShape(payload.path, payload.wire)
	faces, err := attachTopology(ctx, env, body, held.bound, shape, place, payload.wire)
	if err != nil {
		return nil, err
	}
	if err := publishReadings(body, held, shape, place); err != nil {
		return nil, err
	}
	held.faces, payload.held = faces, held
	body.Payload = payload
	return body, nil
}

type shapeReadings struct {
	rings                  []helicalpath.Station
	walls                  []b.RatInterval
	area, volume, cap, rim b.RatInterval
	centroid               b.IvVec3
}

func readShape(rec helicalpath.Record, wire b.RatInterval) shapeReadings {
	before := b.PointInterval(proofarith.FloatRat(rec.Before))
	after := b.PointInterval(proofarith.FloatRat(rec.After))
	angle := b.IntervalScale(b.TwoPiIv, rec.TotalTurns)
	hLength := b.IntervalMul(angle, rec.Speed)
	length := b.IntervalAdd(hLength, b.IntervalAdd(before, after))
	pi := b.Interval(b.PiLower, b.PiUpper)
	capArea := b.IntervalMul(pi, b.IntervalSquare(wire))
	rim := b.IntervalMul(b.TwoPiIv, wire)

	start, end := rec.At(new(big.Rat), nil), rec.At(rec.TotalTurns, nil)
	first, last := start.Tip(-rec.Before), end.Tip(rec.After)
	sine, cosine := coil.TurnSinCos(rec.TotalTurns)
	radialMean, _ := b.IntervalQuo(sine, angle)
	sideMean, _ := b.IntervalQuo(b.IntervalSub(helicalpath.Const(1, 1), cosine), angle)
	if rec.LeftHand {
		sideMean = b.IntervalNeg(sideMean)
	}
	helixAverage := b.IvVec3Add3(rec.Origin,
		b.IvVec3Mul(rec.Radial, b.IntervalMul(rec.Radius, radialMean)),
		b.IvVec3Mul(rec.Side, b.IntervalMul(rec.Radius, sideMean)))
	halfRise := b.IntervalScale(rec.Rise, b.RatMul(rec.TotalTurns, big.NewRat(1, 2)))
	helixAverage = b.IvVec3Add(helixAverage, b.IvVec3Mul(rec.Normal, halfRise))
	lineMoment := func(a, z b.IvVec3, l b.RatInterval) b.IvVec3 {
		return b.IvVec3Mul(b.IvVec3Add(a, z), b.IntervalScale(l, big.NewRat(1, 2)))
	}
	moment := b.IvVec3Add3(b.IvVec3Mul(helixAverage, hLength),
		lineMoment(first.Center, start.Center, before), lineMoment(end.Center, last.Center, after))
	correction := b.IvVec3Mul(b.IvVec3Sub(last.Tangent, first.Tangent), b.IntervalScale(b.IntervalSquare(wire), big.NewRat(1, 4)))
	reciprocal, _ := b.IntervalQuo(helicalpath.Const(1, 1), length)
	out := shapeReadings{
		rim: rim, cap: capArea, volume: b.IntervalMul(capArea, length),
		area:     b.IntervalAdd(b.IntervalMul(rim, length), b.IntervalScale(capArea, big.NewRat(2, 1))),
		centroid: b.IvVec3Mul(b.IvVec3Sub(moment, correction), reciprocal),
	}
	if rec.Before > 0 {
		out.rings = append(out.rings, first)
		out.walls = append(out.walls, b.IntervalMul(rim, before))
	}
	out.rings = append(out.rings, start, end)
	out.walls = append(out.walls, b.IntervalMul(rim, hLength))
	if rec.After > 0 {
		out.rings = append(out.rings, last)
		out.walls = append(out.walls, b.IntervalMul(rim, after))
	}
	return out
}

func publishReadings(body *topo.Body, held *heldWire, shape shapeReadings, place placementMap) error {
	volume, volOK := coil.Held(place.charge.VolumeInterval(shape.volume))
	area, areaOK := coil.Held(place.charge.AreaInterval(shape.area))
	centroid, centerBound, centerOK := helicalpath.Held(place.point(shape.centroid))
	if !volOK || !areaOK || !centerOK {
		return fmt.Errorf("%w: unrepresentable helical sweep measurements", decaderr.ErrUnsupported)
	}
	body.Volume = measurement.Measurement{
		Value: units.CubicMillimeters(volume.Value), Bound: units.CubicMillimeters(volume.Bound),
		Exactness: measurement.ExactnessOf(volume.Bound),
	}
	body.Area = measurement.Measurement{
		Value: units.SquareMillimeters(area.Value), Bound: units.SquareMillimeters(area.Bound),
		Exactness: measurement.ExactnessOf(area.Bound),
	}
	body.Centroid = measurement.VecMeasurement{
		Value: centroid, Bound: units.Millimeters(centerBound), Exactness: measurement.ExactnessOf(centerBound),
	}
	body.Bounds = held.box
	return topobuild.ValidateLoftBodyMeasurements(body)
}

// Transform is the accumulated pose.
func (p Payload) Transform() r3.Transform { return p.xform }

// Placed rebuilds the source solid and its held proof under the composed pose.
func (p Payload) Placed(ctx context.Context, env topo.Env, pose r3.Transform) (*topo.Body, error) {
	p.xform, p.held = pose, nil
	return build(ctx, env, p)
}

// ProvesSimple reports the completed separation proof of the true solid.
func (p Payload) ProvesSimple(context.Context) bool { return p.held != nil }

// HeldMeshCheck implements topo.HeldChecker: the audit that proves the held
// shell closed, outward and embedded. The body itself does not rest on it.
func (p Payload) HeldMeshCheck() *topo.HeldCheck { return p.held.check }

// Witnesses gives the diameter gate points of the wire and their coordinate error.
func (p Payload) Witnesses() ([]r3.Vec, float64) { return p.held.reach.witnesses() }

// MeshReach is a distance that the mesh keeps to the wire, stated without making the mesh.
func (p Payload) MeshReach() float64 { return p.held.bound }

// Tessellate states the standard mesh, or a finer one for a chord below that mesh's bound. Each is made for the first
// caller. checked says that the caller asks for proofs. The finer mesh's own check then runs, or a modeling operation takes
// it over; a caller that asks for none gets the mesh with its Refused set, or the refusal that is
// already known.
func (p Payload) Tessellate(ctx context.Context, chord float64, checked bool) (*topo.Mesh, error) {
	if chord >= p.held.least {
		held, err := p.held.read(ctx)
		if err != nil {
			return nil, err
		}
		if chord >= held.Bound {
			return cloneMesh(held), nil
		}
	}
	fine, err := p.held.finer(ctx, p, chord)
	if err != nil {
		return nil, err
	}
	mesh := cloneMesh(fine.mesh)
	if !checked && !topo.AssumesChecks(ctx) {
		mesh.Refused = func() error { return p.held.refusal(fine.at) }
		return mesh, mesh.Refused()
	}
	if err := topo.SettleMeshChecks(ctx, []*topo.HeldCheck{fine.check}); err != nil {
		return nil, err
	}
	return mesh, nil
}

func cloneMesh(held *topo.Mesh) *topo.Mesh {
	mesh := *held
	mesh.Vertices = slices.Clone(mesh.Vertices)
	mesh.Triangles = slices.Clone(mesh.Triangles)
	return &mesh
}
