package facetedrecord

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// ScaleTag returns the published image of a retained Plane, Cylinder, Sphere or
// Torus tag under the positive uniform scale x -> anchor + s*(x - anchor), and
// the normal departure the image gains from the exact similar surface
// (agent-docs/modify-design.md Part M §7). It reports false for any
// other tag, and for a tag whose image has no stated bound: a plane whose
// frame is not representable, or a curved tag whose radii have no finite
// millimetre reading or whose displacement reaches the A4 limit.
//
// A uniform scale keeps every normal, so the exact image of the tag is the
// true image of its patch (Claim R) with the same normals at corresponding
// points. Only the arithmetic departs from it:
//
//   - Plane. The origin is rounded (gap P from anchor + s*(o - anchor)), and
//     NewFrame may round the unchanged frame vectors again (largest gap
//     alpha from U and V). The charge is 8*alpha + P, the plane charge of
//     PlacedTagDepartureBy with the identity as the map of directions.
//   - Cylinder, Sphere, Torus. The axis is unchanged. The origin or centre is
//     rounded (gap P) and each rounded radius departs from s times its source
//     by rho. The tag surface lies within P + rho of the exact image (a torus
//     adds the gaps of both radii), and that displacement enters the held term
//     of retention §3.3 at twice its size, against the published radii.
func ScaleTag(tag surfacegeom.Surface, anchor r3.Vec, s float64) (surfacegeom.Surface, float64, bool) {
	linear, translation := scaleMap(anchor, s)
	around := func(p r3.Vec) r3.Vec { return anchor.Add(p.Sub(anchor).Scale(s)) }
	switch t := tag.(type) {
	case surfacegeom.Plane:
		origin := around(t.Frame.Origin())
		frame, err := r3.NewFrame(origin, t.Frame.U(), t.Frame.V())
		if err != nil {
			return nil, 0, false
		}
		alpha := max(imageGap(identityRat(), t.Frame.U(), frame.U()), imageGap(identityRat(), t.Frame.V(), frame.V()))
		p := pointGap(linear, translation, t.Frame.Origin(), origin)
		return surfacegeom.Plane{Frame: frame}, proofbound.AbsSumUpper(proofbound.ProductUpper(8, alpha), p), true
	case surfacegeom.Cylinder:
		radius, rho, ok := scaledRadius(t.Radius, s)
		if !ok {
			return nil, 0, false
		}
		moved := surfacegeom.Cylinder{Origin: around(t.Origin), Axis: t.Axis, Radius: radius}
		p := pointGap(linear, translation, t.Origin, moved.Origin)
		add, ok := curvedDeparture(moved, 0, 0, proofbound.AbsSumUpper(p, rho), moved.Origin, nil, 0)
		return moved, add, ok
	case surfacegeom.Sphere:
		radius, rho, ok := scaledRadius(t.Radius, s)
		if !ok {
			return nil, 0, false
		}
		moved := surfacegeom.Sphere{Center: around(t.Center), Radius: radius}
		p := pointGap(linear, translation, t.Center, moved.Center)
		add, ok := curvedDeparture(moved, 0, 0, proofbound.AbsSumUpper(p, rho), moved.Center, nil, 0)
		return moved, add, ok
	case surfacegeom.Torus:
		major, rhoMajor, ok := scaledRadius(t.Major, s)
		if !ok {
			return nil, 0, false
		}
		minor, rhoMinor, ok := scaledRadius(t.Minor, s)
		if !ok {
			return nil, 0, false
		}
		moved := surfacegeom.Torus{Center: around(t.Center), Axis: t.Axis, Major: major, Minor: minor}
		p := pointGap(linear, translation, t.Center, moved.Center)
		shift := proofbound.AbsSumUpper(p, rhoMajor, rhoMinor)
		add, ok := curvedDeparture(moved, 0, 0, shift, moved.Center, nil, 0)
		return moved, add, ok
	}
	return nil, 0, false
}

// scaleCone is ScaleTag for a retained Cone. low is the lowest axial coordinate,
// on the scaled cone, of the scaled patch's held vertices (scaledConeLows), and
// delta how far they lie from the true patch. The scaled cone has the source's
// axis and half angle, so its normals turn only where the rounded origin moves
// the axis: the displacement P + rho enters the held term at twice its size,
// against the patch's least distance from the axis. A patch that may reach the
// axis has no normal at its apex, so its image states the trivial bound 2.
func scaleCone(t surfacegeom.Cone, anchor r3.Vec, s, delta, low float64) (surfacegeom.Surface, float64, bool) {
	moved, rho, ok := scaledCone(t, anchor, s)
	if !ok {
		return nil, 0, false
	}
	linear, translation := scaleMap(anchor, s)
	shift := proofbound.AbsSumUpper(pointGap(linear, translation, t.Origin, moved.Origin), rho)
	least := ConeRhoLower(moved, low, delta)
	if !(least > 0) {
		return moved, 2, true
	}
	add, ok := HeldNormalTerm(moved, proofbound.ProductUpper(2, shift), least)
	return moved, add, ok
}

// scaledCone returns the rounded image of t and the distance of its radius from
// the exact one.
func scaledCone(t surfacegeom.Cone, anchor r3.Vec, s float64) (surfacegeom.Cone, float64, bool) {
	radius, rho := t.Radius, 0.0
	if t.Radius.Base() != 0 { // a cone stated from its apex has radius zero
		var ok bool
		if radius, rho, ok = scaledRadius(t.Radius, s); !ok {
			return surfacegeom.Cone{}, 0, false
		}
	}
	return surfacegeom.Cone{
		Origin: anchor.Add(t.Origin.Sub(anchor).Scale(s)), Axis: t.Axis, Radius: radius, HalfAngle: t.HalfAngle,
	}, rho, true
}

// scaledConeLows returns, for each retained Cone group of a scaled mesh, the
// lowest axial coordinate of its facets on the scaled cone. It reads each group
// and each facet once and charges step for both; without a retained Cone it
// reads no facet.
func scaledConeLows(step func() error, groups []Group, src []int, tris [][3]int, verts []r3.Vec,
	anchor r3.Vec, s float64) (map[int]float64, error) {
	cones, lows := map[int]surfacegeom.Cone{}, map[int]float64{}
	for i := range groups {
		if err := step(); err != nil {
			return nil, err
		}
		if cone, ok := groups[i].Surface.(surfacegeom.Cone); ok && groups[i].Retained {
			if moved, _, stated := scaledCone(cone, anchor, s); stated {
				cones[i], lows[i] = moved, math.Inf(1)
			}
		}
	}
	if len(cones) == 0 {
		return lows, nil
	}
	for t, tri := range tris {
		if err := step(); err != nil {
			return nil, err
		}
		if cone, ok := cones[src[t]]; ok {
			lows[src[t]] = min(lows[src[t]], ConeAxialMin(cone, verts[tri[0]], verts[tri[1]], verts[tri[2]]))
		}
	}
	return lows, nil
}

// scaleMap is the uniform scale by s about anchor, exactly: x maps to linear·x +
// translation.
func scaleMap(anchor r3.Vec, s float64) (linear [3][3]*big.Rat, translation [3]*big.Rat) {
	factor := ratOfPointPlane(s)
	zero := new(big.Rat)
	for i := range linear {
		linear[i] = [3]*big.Rat{zero, zero, zero}
		linear[i][i] = factor
	}
	one := big.NewRat(1, 1)
	for i, c := range [3]float64{anchor.X, anchor.Y, anchor.Z} {
		translation[i] = pointPlaneMul(new(big.Rat).Sub(one, factor), ratOfPointPlane(c))
	}
	return linear, translation
}

// scaledRadius returns the radius rounded from s times the source radius and
// the exact gap of that rounding.
func scaledRadius(source units.Value, s float64) (units.Value, float64, bool) {
	r, ok := millimeters(source)
	if !ok {
		return units.Value{}, 0, false
	}
	rounded := s * r
	if proofbound.IsNonFinite(rounded) {
		return units.Value{}, 0, false
	}
	exact := pointPlaneMul(ratOfPointPlane(s), ratOfPointPlane(r))
	return units.Millimeters(rounded), proofbound.RatAbsDiff(exact, rounded), true
}

func identityRat() [3][3]*big.Rat {
	var m [3][3]*big.Rat
	for i := range m {
		for j := range m[i] {
			m[i][j] = new(big.Rat)
		}
		m[i][i].SetInt64(1)
	}
	return m
}
