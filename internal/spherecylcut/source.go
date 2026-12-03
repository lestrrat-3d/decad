// Package spherecylcut certifies the graph left by a complete sphere cutting
// the end of an exact finite circular cylinder.
package spherecylcut

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/polynomial"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stitchflux"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

type source struct {
	origin                 [3]*big.Rat
	axis                   [3]r3.Vec
	center                 [3]*big.Rat
	radius, bottom, top    *big.Rat
	radicalMin, radicalMax *big.Rat
}

// recognize authenticates the operands from their evaluator records and
// proves the whole-disk graph conditions before fitting any geometry.
func recognize(cylinder, sphere *topo.Body) (source, bool) {
	s, ok := cylinderSource(cylinder)
	if !ok {
		return source{}, false
	}
	center, radius, ok := sphereSource(sphere)
	if !ok {
		return source{}, false
	}
	for j, axis := range s.axis {
		s.center[j] = new(big.Rat)
		direction := [3]float64{axis.X, axis.Y, axis.Z}
		for i, sign := range direction {
			if sign != 0 {
				s.center[j].Sub(center[i], s.origin[i])
				if sign < 0 {
					s.center[j].Neg(s.center[j])
				}
				break
			}
		}
	}
	offsetSquared := new(big.Rat).Add(square(s.center[0]), square(s.center[1]))
	if offsetSquared.Sign() == 0 {
		return source{}, false
	}
	offset := proofbound.RatSqrtUp(offsetSquared)
	if proofbound.IsNonFinite(offset) {
		return source{}, false
	}
	far := new(big.Rat).Add(s.radius, polynomial.MustRatOf(offset))
	s.radicalMax = square(radius)
	s.radicalMin = new(big.Rat).Sub(s.radicalMax, square(far))
	if s.radicalMin.Sign() <= 0 {
		return source{}, false
	}
	if s.capsSeparate(radius) {
		return s, true
	}
	// Reverse the cylinder chart to express a cut at its other end.
	s.axis[1], s.axis[2] = s.axis[1].Scale(-1), s.axis[2].Scale(-1)
	s.center[1], s.center[2] = new(big.Rat).Neg(s.center[1]), new(big.Rat).Neg(s.center[2])
	s.bottom, s.top = new(big.Rat).Neg(s.top), new(big.Rat).Neg(s.bottom)
	return s, s.capsSeparate(radius)
}

func (s source) capsSeparate(sphereRadius *big.Rat) bool {
	below := new(big.Rat).Sub(s.center[2], sphereRadius)
	topGap := new(big.Rat).Sub(s.top, s.center[2])
	return s.bottom.Cmp(below) < 0 && s.radicalMin.Cmp(square(topGap)) > 0
}

func cylinderSource(body *topo.Body) (source, bool) {
	p, ok := body.Payload.(prismrecord.Payload)
	if !ok || !body.Solid || body.Kind != topo.BodySolid || p.SurfaceResult ||
		p.SectionDelta != 0 || p.Z0Delta != 0 || p.Z1Delta != 0 || p.Xform != r3.Identity() ||
		len(p.Profile.Holes) != 0 || len(p.Profile.Outer.Segments) != 1 {
		return source{}, false
	}
	circle, ok := p.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok || !circle.CCW || circle.TStart != 0 || circle.TEnd != 1 {
		return source{}, false
	}
	radius, ok := stitchflux.RatMillimetres(circle.Radius)
	bottom, top := p.DenotedZ0(), p.DenotedZ1()
	if !ok || radius.Sign() <= 0 || bottom == nil || top == nil || bottom.Cmp(top) >= 0 {
		return source{}, false
	}
	u, v := p.Frame.U(), p.Frame.V()
	if !cardinal(u) || !cardinal(v) || !cardinal(u.Cross(v)) ||
		!proofbound.FiniteVec(r3.NewVec(circle.Center.U, circle.Center.V, 0)) {
		return source{}, false
	}
	origin, ok := stitchflux.RatVecOf(p.Frame.Origin())
	if !ok {
		return source{}, false
	}
	ux, uy, uz := u.X, u.Y, u.Z
	vx, vy, vz := v.X, v.Y, v.Z
	for i, basis := range [3][2]float64{{ux, vx}, {uy, vy}, {uz, vz}} {
		for j, sign := range basis {
			offset := [2]float64{circle.Center.U, circle.Center.V}[j]
			origin[i].Add(origin[i], polynomial.MustRatOf(sign*offset))
		}
		if _, representable := origin[i].Float64(); !representable {
			return source{}, false
		}
	}
	return source{origin: origin, axis: [3]r3.Vec{u, v, u.Cross(v)}, radius: radius, bottom: bottom, top: top}, true
}

func cardinal(v r3.Vec) bool {
	switch v {
	case r3.Vec{X: 1}, r3.Vec{X: -1}, r3.Vec{Y: 1}, r3.Vec{Y: -1}, r3.Vec{Z: 1}, r3.Vec{Z: -1}:
		return true
	}
	return false
}

func sphereSource(body *topo.Body) ([3]*big.Rat, *big.Rat, bool) {
	p, ok := body.Payload.(revolveplan.Payload)
	if !ok || !body.Solid || body.Kind != topo.BodySolid || !p.Full || p.SurfaceResult ||
		p.SectionDelta != 0 || len(p.Profile.Holes) != 0 || len(p.Profile.Outer.Segments) != 2 {
		return [3]*big.Rat{}, nil, false
	}
	faces := topobuild.Faces(body)
	if len(faces) != 1 || faces[0].Denoted == nil || !faces[0].Denoted.Valid || faces[0].Denoted.Cap {
		return [3]*big.Rat{}, nil, false
	}
	sphere, ok := faces[0].Surface.(surfacegeom.Sphere)
	if !ok {
		return [3]*big.Rat{}, nil, false
	}
	exact, ok := stitchflux.ExactRevolveOf(*faces[0].Denoted)
	center, finite := stitchflux.RatVecOf(sphere.Center)
	radius, length := stitchflux.RatMillimetres(sphere.Radius)
	if !ok || !finite || !length || !exact.Circular || exact.Centre[1].Sign() != 0 ||
		exact.Radius == nil || radius.Sign() <= 0 || exact.Radius.Cmp(radius) != 0 ||
		!exact.AtAxis(sphere.Center, exact.Centre[0]) || !semicircleMeridian(p, radius) {
		return [3]*big.Rat{}, nil, false
	}
	return center, radius, true
}

func semicircleMeridian(p revolveplan.Payload, radius *big.Rat) bool {
	segments := p.Profile.Outer.Segments
	arc, isArc := segments[0].(sectionrecord.ArcSeg)
	line, isLine := segments[1].(sectionrecord.LineSeg)
	if !isArc || !isLine {
		arc, isArc = segments[1].(sectionrecord.ArcSeg)
		line, isLine = segments[0].(sectionrecord.LineSeg)
	}
	if !isArc || !isLine || arc.TStart != 0 || arc.TEnd != 1 || !closingDiameter(arc, line) || p.Ax.AUBound != 0 || p.Ax.AVBound != 0 ||
		p.Ax.DUBound != 0 || p.Ax.DVBound != 0 {
		return false
	}
	axU, au := proofbound.RatOf(p.Ax.AU)
	axV, av := proofbound.RatOf(p.Ax.AV)
	dirU, du := proofbound.RatOf(p.Ax.DU)
	dirV, dv := proofbound.RatOf(p.Ax.DV)
	if !au || !av || !du || !dv {
		return false
	}
	var points [3][2]*big.Rat
	for i, p := range [3]sectionrecord.Point2{arc.Start, arc.End, arc.Center} {
		u, uOK := proofbound.RatOf(p.U)
		v, vOK := proofbound.RatOf(p.V)
		if !uOK || !vOK {
			return false
		}
		x, y := new(big.Rat).Sub(u, axU), new(big.Rat).Sub(v, axV)
		if new(big.Rat).Mul(x, dirV).Cmp(new(big.Rat).Mul(y, dirU)) != 0 {
			return false
		}
		points[i] = [2]*big.Rat{u, v}
	}
	var lengthSquared big.Rat
	for i := range 2 {
		a := new(big.Rat).Sub(points[0][i], points[2][i])
		b := new(big.Rat).Sub(points[2][i], points[1][i])
		if a.Cmp(b) != 0 {
			return false
		}
		lengthSquared.Add(&lengthSquared, square(a))
	}
	return lengthSquared.Cmp(square(radius)) == 0
}

// closingDiameter matches the directed line use against the whole arc.
// Sketch stores line endpoints separately from the parameter walk.
func closingDiameter(arc sectionrecord.ArcSeg, line sectionrecord.LineSeg) bool {
	start, end := line.Start, line.End
	switch {
	case line.TStart == 0 && line.TEnd == 1:
	case line.TStart == 1 && line.TEnd == 0:
		start, end = end, start
	default:
		return false
	}
	return start == arc.End && end == arc.Start
}

func (s source) width() int {
	return freeform.RatBitWidth(s.bottom, s.top, s.radius, s.radicalMin, s.radicalMax, s.center[0], s.center[1], s.center[2])
}
