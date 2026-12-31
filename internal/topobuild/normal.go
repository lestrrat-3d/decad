package topobuild

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/measurement"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/surfacenormal"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file holds the face-normal formula behind the public Face.NormalAt, so
// root and internal builders read one normal. Its proofs live in
// internal/surfacenormal.

// NormalAt returns the face's outward normal at p. Its bound combines the
// arithmetic proof for the normal of the face's tagged surface
// (surfacenormal; a plane of a prism's own build is judged against its record,
// recordedPlaneAllow) and any proven departure of the surface actually carried
// from that tag (topo.Face.NormalBound). A revolve wall's or cap's bound is
// instead proven against the surface its record denotes (topo.Face.Denoted),
// which covers its tag's departure and the arm's arithmetic at once. It is
// Exact only when the whole bound is zero. A point that gives the surface no
// direction is decaderr.ErrDegenerate. A reading whose own enclosure cannot
// separate the direction from zero is decaderr.ErrUnsupported.
//
// The five analytic variants — Plane, Cylinder, Cone, Sphere and Torus — are
// the whole set this answers for. Any other tagged surface is
// decaderr.ErrUnsupported: a NURBSSurface for the reason agent-docs/spline-design.md
// §7 owns, and a Faceted face — the tag every boolean-produced face carries —
// because its answer waits on the faceted certificate stage
// (agent-docs/payload-verification-design.md §5.4, §13). f must not be nil.
func NormalAt(f *topo.Face, p r3.Vec) (measurement.VecMeasurement, error) {
	return normalAt(f, p, true)
}

// HeldNormal is the Value NormalAt reads at p, without the proof of its bound,
// which costs far more than the value. It carries no bound, so it may only
// reject a reading and never admit one. ok is false where NormalAt's arm has
// no direction to hold. f must not be nil.
func HeldNormal(f *topo.Face, p r3.Vec) (r3.Vec, bool) {
	m, err := normalAt(f, p, false)
	return m.Value, err == nil
}

// normalAt is NormalAt, or with proven false its Value alone.
func normalAt(f *topo.Face, p r3.Vec, proven bool) (measurement.VecMeasurement, error) {
	if f.InsetPlane && f.NormalBound >= 2 {
		return measurement.VecMeasurement{}, fmt.Errorf(`%w: the inset wall has no certified normal direction`, decaderr.ErrUnsupported)
	}
	switch s := f.Surface.(type) {
	case surfacegeom.Plane:
		n := s.Frame.N()
		return normalMeasurement(f, p, n, proven, func() (float64, surfacenormal.Status) {
			if allow, ok := recordedPlaneAllow(f, n); ok {
				return allow, surfacenormal.Proven
			}
			allow, st := surfacenormal.PlaneAllow(s.Frame, n)
			return chargeWall(f, 0, 1, allow), st
		}, "the frame of this plane names no direction")
	case surfacegeom.Cylinder:
		rel := p.Sub(s.Origin)
		radial := rel.Sub(s.Axis.Scale(rel.Dot(s.Axis)))
		dir, ok := radial.Normalize()
		if !ok {
			return measurement.VecMeasurement{}, fmt.Errorf(`%w: a point on the cylinder axis has no normal`, decaderr.ErrDegenerate)
		}
		return normalMeasurement(f, p, dir, proven, func() (float64, surfacenormal.Status) {
			allow, st := surfacenormal.AxialAllow(p, s.Origin, s.Axis, dir)
			return chargeWall(f, rel.Len(), radial.Len(), allow), st
		}, "a point on the cylinder axis has no normal")
	case surfacegeom.Cone:
		rel := p.Sub(s.Origin)
		radial := rel.Sub(s.Axis.Scale(rel.Dot(s.Axis)))
		dir, ok := radial.Normalize()
		if !ok {
			return measurement.VecMeasurement{}, fmt.Errorf(`%w: the cone apex has no normal`, decaderr.ErrDegenerate)
		}
		half, err := s.HalfAngle.In(units.Radian)
		if err != nil {
			return measurement.VecMeasurement{}, fmt.Errorf(`decad: a cone's half angle is not an angle: %w`, err)
		}
		// The wall leans outward by the half angle along the growth axis, so
		// the geometric normal tilts against it by the same angle.
		n := dir.Scale(math.Cos(half)).Sub(s.Axis.Scale(math.Sin(half)))
		return normalMeasurement(f, p, n, proven, func() (float64, surfacenormal.Status) {
			allow, st := surfacenormal.ConeAllow(p, s.Origin, s.Axis, half, n)
			return chargeWall(f, rel.Len(), radial.Len(), allow), st
		}, "the cone apex has no normal")
	case surfacegeom.Sphere:
		dir, ok := p.Sub(s.Center).Normalize()
		if !ok {
			return measurement.VecMeasurement{}, fmt.Errorf(`%w: the sphere center has no normal`, decaderr.ErrDegenerate)
		}
		return normalMeasurement(f, p, dir, proven, func() (float64, surfacenormal.Status) {
			return surfacenormal.RadialAllow(p, s.Center, dir)
		}, "the sphere center has no normal")
	case surfacegeom.Torus:
		major, err := s.Major.In(units.Millimeter)
		if err != nil {
			return measurement.VecMeasurement{}, fmt.Errorf(`decad: a torus's major radius is not a length: %w`, err)
		}
		rel := p.Sub(s.Center)
		radial := rel.Sub(s.Axis.Scale(rel.Dot(s.Axis)))
		rdir, ok := radial.Normalize()
		if !ok {
			return measurement.VecMeasurement{}, fmt.Errorf(`%w: a point on the torus axis has no normal`, decaderr.ErrDegenerate)
		}
		tube := s.Center.Add(rdir.Scale(major))
		dir, ok := p.Sub(tube).Normalize()
		if !ok {
			return measurement.VecMeasurement{}, fmt.Errorf(`%w: the tube center has no normal`, decaderr.ErrDegenerate)
		}
		return normalMeasurement(f, p, dir, proven, func() (float64, surfacenormal.Status) {
			return surfacenormal.TorusAllow(p, s.Center, s.Axis, major, dir)
		}, "the tube center has no normal")
	default:
		return measurement.VecMeasurement{}, fmt.Errorf(`%w: this evaluator computes normals for its own analytic faces only`, decaderr.ErrUnsupported)
	}
}

// recordedPlaneAllow bounds how far held, the normal of f's plane tag, is from the normal f's own record gives it. The
// tag's frame is rounded from that record, so PlaneAllow, which reads the frame alone, can answer 0 for a normal the
// record does not have. The bound includes how far a displaced section lets the wall turn from its record. It answers
// for a face its payload's own build stamped (PrismConstruction) whose tag states no departure, and reports false for
// every other face: a copy, a merged wall, a chain's wall, a replaced payload.
func recordedPlaneAllow(f *topo.Face, held r3.Vec) (float64, bool) {
	token, ok := f.PrismConstruction()
	if !ok || f.NormalBound != 0 || f.RetainedTag {
		return 0, false
	}
	record, ok := f.Body.Payload.(interface {
		RecordedFaceNormal(*topo.Body, topo.PrismFaceKind, int, int) (proofarith.DyV3, float64, bool)
	})
	if !ok {
		return 0, false
	}
	kind, loop, segment := token.Place()
	dir, tilt, ok := record.RecordedFaceNormal(f.Body, kind, loop, segment)
	if !ok {
		return 0, false
	}
	allow, st := surfacenormal.DirectionAllow(dir, held)
	if tilt != 0 {
		allow = proofbound.AbsSumUpper(allow, tilt)
	}
	return allow, st == surfacenormal.Proven
}

// chargeWall adds to allow, a bound against f's tag, what f's record says of that tag (topo.NormalCharge). reach is the
// held distance from a cylinder's or cone's origin to the point read, and radius the held length of its radial vector.
// Both are 0 and 1 for a plane, whose charge is a distance between unit normals already. A cone's normal takes the
// radial part times the cosine of its half angle, so it turns by no more than that part.
//
// Two vectors g apart, one of them r long, have unit vectors at most 2g/r apart. The held lengths carry a few roundings,
// each relative to reach.
func chargeWall(f *topo.Face, reach, radius, allow float64) float64 {
	if f.NormalRecord == nil {
		return allow
	}
	charge := f.NormalRecord.Record().Charge()
	if charge == (topo.NormalCharge{}) {
		return allow
	}
	add := charge.Turn
	switch f.Surface.(type) {
	case surfacegeom.Cylinder, surfacegeom.Cone:
		slack := proofbound.ProductUpper(reach, 0x1p-48)
		if charge.Offset != 0 || charge.Reach != 0 {
			gap := proofbound.AbsSumUpper(charge.Offset, proofbound.ProductUpper(charge.Reach, proofbound.AbsSumUpper(reach, slack)))
			add = math.Min(2, proofbound.AbsSumUpper(add, proofbound.DivUpper(proofbound.ProductUpper(2, gap), radius-slack)))
		}
	}
	return proofbound.AbsSumUpper(allow, add)
}

// normalMeasurement publishes one arm's computed geometric direction under
// the face's own outward sign. tagAllow is the arm's proof against its tagged
// surface, and the face's own departure from its tag (NormalBound) composes
// with it by triangle inequality. A face carrying its denoted surface is
// proven against that instead: the comparison is with the surface the face
// carries, so it covers the departure NormalBound states, and neither
// tagAllow nor NormalBound enters. A retained face adds its HeldNormalBound
// on top, for the facets' displacement from the true patch. The sign is exact, so it never changes the
// bound. With proven false it returns the direction alone, unproven.
func normalMeasurement(f *topo.Face, p, dir r3.Vec, proven bool, tagAllow func() (float64, surfacenormal.Status), degenerate string) (measurement.VecMeasurement, error) {
	if f.Reversed {
		dir = dir.Scale(-1)
	}
	if !proven {
		return measurement.VecMeasurement{Value: dir}, nil
	}
	var allow float64
	var st surfacenormal.Status
	departure := 0.0
	if f.Denoted != nil {
		allow, st = f.Denoted.Allow(p, dir, f.Reversed)
		departure = f.HeldNormalBound
	} else {
		allow, st = tagAllow()
		departure = f.NormalBound
	}
	switch st {
	case surfacenormal.Zero:
		return measurement.VecMeasurement{}, fmt.Errorf(`%w: %s`, decaderr.ErrDegenerate, degenerate)
	case surfacenormal.Unproven:
		return measurement.VecMeasurement{}, fmt.Errorf(`%w: this normal's own direction is not proven away from zero, so no bound covers it`, decaderr.ErrUnsupported)
	}
	if allow != 0 || departure != 0 {
		allow = math.Nextafter(allow+departure, math.Inf(1))
	}
	return measurement.VecMeasurement{
		Value:     dir,
		Exactness: measurement.ExactnessOf(allow),
		Bound:     units.Scalar(allow),
	}, nil
}
