package meshbool

import (
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
)

// TrueSurface is the exact plane, cylinder, screw surface, torus or twisted wall that a facet's true piece lies on. At most
// one is set.
type TrueSurface struct {
	Plane    *SourcePlane
	Cylinder *SlabCylinder
	Screw    *surfacegeom.Screw
	Torus    *TrueTorus
	// Twist holds the true piece within Delta. The others state their own bound.
	Twist *surfacegeom.Twist
	Delta float64
	// Rims lists the curves the true piece meets some planes in, nil for none.
	Rims *[]TrueRim
}

// TrueRim states that every point the true piece shares with Plane lies on Curve, a cylinder or a plane square to Plane.
type TrueRim struct {
	Plane SourcePlane
	Curve TrueSurface
}

// inPlane returns a surface that holds every point the true piece shares with plane: the curve it states there, or its own
// plane or cylinder.
func (s TrueSurface) inPlane(plane TrueSurface) (TrueSurface, bool) {
	if plane.Plane == nil {
		return TrueSurface{}, false
	}
	if s.Rims != nil {
		for _, r := range *s.Rims {
			if plane.same(TrueSurface{Plane: &r.Plane}) {
				return r.Curve, true
			}
		}
	}
	return s, s.Plane != nil || s.Cylinder != nil
}

// curvesIn lists surfaces like inPlane's that together hold every point the true piece shares with plane. A plane through
// the axis of a torus meets it in two circles, and one through the center of a sphere meets it in one. A plane at a small
// height h beside the axis or the center meets it at a distance √(ρ² − h²) from the middle where the circles have ρ, at most
// h²/ρ short of them. That counts as the bound of the circles, with the lean of the axis against the plane.
func (s TrueSurface) curvesIn(plane TrueSurface) []TrueSurface {
	if curve, ok := s.inPlane(plane); ok {
		return []TrueSurface{curve}
	}
	if plane.Plane == nil || s.Torus == nil {
		return nil
	}
	t := s.Torus
	n, okN := plane.Plane.normal()
	axis, okA := t.Axis.Normalize()
	if !okN || !okA {
		return nil
	}
	height := n.Dot(dyadicVec(plane.Plane.plane.o).Sub(t.Center))
	foot, least, off := t.Center.Add(n.Scale(height)), t.Minor, 0.0
	centers := []r3.Vec{foot}
	if t.Major > 0 {
		out, ok := n.Cross(axis).Normalize()
		if !ok {
			return nil
		}
		least, off = t.Major-t.Minor, 4*math.Abs(n.Dot(axis))*(t.Major+t.Minor)
		centers = []r3.Vec{foot.Add(out.Scale(t.Major)), foot.Sub(out.Scale(t.Major))}
	}
	if !(math.Abs(height) <= least/2) {
		return nil
	}
	off = proofbound.AbsSumUpper(t.Delta, plane.Plane.delta, off, 2*height*height/least)
	curves := make([]TrueSurface, len(centers))
	for i, c := range centers {
		curves[i] = TrueSurface{Cylinder: &SlabCylinder{Origin: c, Axis: n, Radius: t.Minor, Delta: off}}
	}
	return curves
}

// TrueTorus is the surface at distance Minor from the circle of radius Major about Axis through Center. A sphere has
// Major 0. The true piece lies within Delta of it.
type TrueTorus struct {
	Center, Axis        r3.Vec
	Major, Minor, Delta float64
}

// slab is the set of points x with |normal·x − height| ≤ half, for a unit normal.
type slab struct {
	normal       r3.Vec
	height, half float64
}

// surfaceOf returns the exact surface under facet f's true piece, or none where no one surface holds the whole true face.
func (bm *BoolMesh) surfaceOf(f int) TrueSurface {
	if bm.TrueSurfaceOf != nil {
		if s := bm.TrueSurfaceOf(f); s != (TrueSurface{}) {
			return s
		}
	}
	if _, part := bm.TrueFace[bm.Src[f]]; part {
		return TrueSurface{}
	}
	if plane, delta, ok := bm.truePlane(f); ok {
		return TrueSurface{Plane: &SourcePlane{plane: plane, delta: delta}}
	}
	return TrueSurface{}
}

// same reports that two surfaces are one plane or one cylinder, exactly.
func (s TrueSurface) same(t TrueSurface) bool {
	switch {
	case s.Plane != nil && t.Plane != nil:
		p, q := s.Plane.plane, t.Plane.plane
		return s.Plane.delta == 0 && t.Plane.delta == 0 &&
			proof.DvIsZero(proof.DvCross(p.n, q.n)) && proof.DvDot(p.n, proof.DvSub(q.o, p.o)).IsZero()
	case s.Cylinder != nil && t.Cylinder != nil:
		c, d := s.Cylinder, t.Cylinder
		axis := proof.DyVec(c.Axis)
		return c.Delta == 0 && d.Delta == 0 && c.Radius == d.Radius && proof.DvIsZero(proof.DvCross(axis, proof.DyVec(d.Axis))) &&
			proof.DvIsZero(proof.DvCross(axis, proof.DvSub(proof.DyVec(d.Origin), proof.DyVec(c.Origin))))
	}
	return false
}

// nearly reports that two surfaces differ by no more than the rounding of their records near the points of a body, and
// whether the normals of two planes point the same way.
func (s TrueSurface) nearly(t TrueSurface) (aligned, ok bool) {
	const rounding = 0x1p-46
	switch {
	case s.Plane != nil && t.Plane != nil:
		n, okN := s.Plane.normal()
		m, okM := t.Plane.normal()
		p, q := dyadicVec(s.Plane.plane.o), dyadicVec(t.Plane.plane.o)
		size := 1 + largestCoordinate(p) + largestCoordinate(q)
		return n.Dot(m) > 0, okN && okM && max(s.Plane.delta, t.Plane.delta) <= rounding*size && n.Cross(m).Len() <= rounding &&
			math.Abs(n.Dot(q.Sub(p))) <= rounding*size
	case s.Cylinder != nil && t.Cylinder != nil:
		c, d := s.Cylinder, t.Cylinder
		n, okN := c.Axis.Normalize()
		m, okM := d.Axis.Normalize()
		size := 1 + largestCoordinate(c.Origin) + largestCoordinate(d.Origin) + c.Radius
		return true, okN && okM && max(c.Delta, d.Delta) <= rounding*size && n.Cross(m).Len() <= rounding &&
			math.Abs(c.Radius-d.Radius) <= rounding*size && n.Cross(d.Origin.Sub(c.Origin)).Len() <= rounding*size
	}
	return false, false
}

// apart bounds how far a point of s in box lies from t, for two planes or two cylinders. A third surface that meets both at a
// small angle meets them farther apart (crossingGap). It is 0 for one surface and infinite
// for a pair that turns apart by more than the rounding of its records. Where the normals or axes are not proven parallel,
// the two drift apart by at most their turn times the way from t's origin to the far corner of box.
func (s TrueSurface) apart(t TrueSurface, box [2]r3.Vec) float64 {
	if s.same(t) {
		return 0
	}
	switch {
	case s.Plane != nil && t.Plane != nil:
		n, okN := s.Plane.normal()
		m, okM := t.Plane.normal()
		p, q := dyadicVec(s.Plane.plane.o), dyadicVec(t.Plane.plane.o)
		if !okN || !okM {
			break
		}
		size := 1 + largestCoordinate(p) + largestCoordinate(q)
		return proofbound.AbsSumUpper(n.Dot(q.Sub(p)), s.Plane.delta, t.Plane.delta, cornerSlack*size,
			drift(n, m, proof.DvIsZero(proof.DvCross(s.Plane.plane.n, t.Plane.plane.n)), q, box))
	case s.Cylinder != nil && t.Cylinder != nil:
		c, d := s.Cylinder, t.Cylinder
		n, okN := c.Axis.Normalize()
		m, okM := d.Axis.Normalize()
		if !okN || !okM {
			break
		}
		size := 1 + largestCoordinate(c.Origin) + largestCoordinate(d.Origin) + max(c.Radius, d.Radius)
		return proofbound.AbsSumUpper(c.Radius-d.Radius, n.Cross(d.Origin.Sub(c.Origin)).Len(), c.Delta, d.Delta, cornerSlack*size,
			drift(n, m, proof.DvIsZero(proof.DvCross(proof.DyVec(c.Axis), proof.DyVec(d.Axis))), d.Origin, box))
	}
	return math.Inf(1)
}

// drift bounds |n ∓ m|·|x − from| over the points x of box, for two unit directions n and m that turn apart by the sine of
// their angle at most. It is 0 for proven parallel directions and infinite past the rounding of a record.
func drift(n, m r3.Vec, parallel bool, from r3.Vec, box [2]r3.Vec) float64 {
	if parallel {
		return 0
	}
	sin := n.Cross(m).Len()
	if !(sin <= 0x1p-46) {
		return math.Inf(1)
	}
	lo, hi := box[0].Sub(from), box[1].Sub(from)
	way := r3.Vec{X: max(math.Abs(lo.X), math.Abs(hi.X)), Y: max(math.Abs(lo.Y), math.Abs(hi.Y)), Z: max(math.Abs(lo.Z), math.Abs(hi.Z))}
	// The rounding of the two unit vectors turns each by less than 2⁻⁵¹.
	return proofbound.ProductUpper(proofbound.AbsSumUpper(sin, 0x1p-49), way.Len()*(1+cornerSlack))
}

// facing is where the normals of a surface point over a stretch of it: each lies within the angle whose sine is turn of
// normal, up to sign. axis is square to them all, or zero where no direction is known to be.
type facing struct {
	normal, axis r3.Vec
	turn         float64
}

// facing reads the normals within radius of the segment a-b. It reports false where no exact surface tells.
func (s TrueSurface) facing(a, b r3.Vec, radius float64) (facing, bool) {
	mid, half := a.Add(b).Scale(0.5), b.Sub(a).Scale(0.5)
	switch {
	case s.Plane != nil:
		n, ok := s.Plane.normal()
		return facing{normal: n}, ok
	case s.Cylinder != nil:
		// A normal follows the way across the axis alone, however long the segment runs along it.
		axis, ok := s.Cylinder.Axis.Normalize()
		from := mid.Sub(s.Cylinder.Origin)
		out := from.Sub(axis.Scale(from.Dot(axis)))
		n, okN := out.Normalize()
		size := largestCoordinate(mid) + largestCoordinate(s.Cylinder.Origin) + from.Len()
		turn := proofbound.DivUpper(proofbound.AbsSumUpper(axis.Cross(half).Len(), radius, 4*cornerSlack*size), out.Len())
		return facing{normal: n, axis: axis, turn: turn}, ok && okN && turn < 1
	}
	exact, ok := s.near(mid)
	if !ok {
		return facing{}, false
	}
	reach := proofbound.AbsSumUpper(half.Len(), radius)
	tangent, ok := exact(r3.Vec{}, reach)
	// The slab holds the bend K·reach²/2, and the gradient turns by K·reach at most.
	turn := proofbound.DivUpper(2*tangent.half, reach)
	return facing{normal: tangent.normal, turn: turn}, ok && turn < 1
}

// leastSine is the least sine between a normal of f and one of g, or 0 where they may be parallel.
func (f facing) leastSine(g facing) float64 {
	turn := math.Asin(f.turn) + math.Asin(g.turn) + 8*cornerSlack
	angle := math.Atan2(f.normal.Cross(g.normal).Len(), math.Abs(f.normal.Dot(g.normal))) - turn
	// Normals square to an axis keep the angle between the other normal and the plane across the axis.
	angle = max(angle, math.Asin(min(1, math.Abs(f.axis.Dot(g.normal))))-math.Asin(g.turn)-8*cornerSlack,
		math.Asin(min(1, math.Abs(g.axis.Dot(f.normal))))-math.Asin(f.turn)-8*cornerSlack)
	return math.Sin(max(0, angle)) * (1 - cornerSlack)
}

// delta is how far the true piece may lie from the surface.
func (s TrueSurface) delta() float64 {
	switch {
	case s.Plane != nil:
		return s.Plane.delta
	case s.Cylinder != nil:
		return s.Cylinder.Delta
	case s.Screw != nil:
		return s.Screw.Delta
	case s.Torus != nil:
		return s.Torus.Delta
	}
	return s.Delta
}

// outward reports whether facet f's normal points along the normal of its plane, or away from the axis of its cylinder.
func (bm *BoolMesh) outward(f int, s TrueSurface) bool {
	held := bm.Norms[f].Vec()
	if s.Plane != nil {
		n, _ := s.Plane.normal()
		return n.Dot(held) > 0
	}
	t := TriCorners(bm, f)
	axis, _ := s.Cylinder.Axis.Normalize()
	out := t[0].Add(t[1]).Add(t[2]).Scale(1.0 / 3).Sub(s.Cylinder.Origin)
	return out.Sub(axis.Scale(out.Dot(axis))).Dot(held) > 0
}

func dyadicVec(v proof.DyV3) r3.Vec {
	x, _ := v[0].Float64()
	y, _ := v[1].Float64()
	z, _ := v[2].Float64()
	return r3.Vec{X: x, Y: y, Z: z}
}

func (p *SourcePlane) normal() (r3.Vec, bool) { return dyadicVec(p.plane.n).Normalize() }

// near returns a function that gives a slab holding every point of the true piece within reach of a center. The center and
// the slab's place are relative to at and to the center. The piece lies on a surface F = 0 whose gradient at the center is
// known, and F departs from its tangent there by at most K·reach²/2, for K the largest second derivative within reach. It
// reports false where no exact surface is named.
func (s TrueSurface) near(at r3.Vec) (func(center r3.Vec, reach float64) (slab, bool), bool) {
	switch {
	case s.Screw != nil:
		return func(c r3.Vec, reach float64) (slab, bool) { return screwSlab(s.Screw, at.Add(c), reach) }, true
	case s.Twist != nil:
		return func(c r3.Vec, reach float64) (slab, bool) { return twistTangent(s.Twist, s.Delta, at.Add(c), reach) }, true
	case s.Torus != nil:
		return func(c r3.Vec, reach float64) (slab, bool) { return torusTangent(s.Torus, at.Add(c), reach) }, true
	case s.Cylinder != nil:
		return func(c r3.Vec, reach float64) (slab, bool) { return cylinderTangent(s.Cylinder, at.Add(c), reach) }, true
	case s.Plane == nil:
		return nil, false
	}
	plane, delta := s.Plane.plane, s.Plane.delta
	n := dyadicVec(plane.n)
	unit, ok := n.Normalize()
	along, _ := plane.along(at).Float64()
	height := -along / n.Len()
	return func(c r3.Vec, reach float64) (slab, bool) {
		return slab{normal: unit, height: height - unit.Dot(c),
			half: proofbound.AbsSumUpper(delta, 4*cornerSlack*(largestCoordinate(at)+math.Abs(height)+c.Len()+reach))}, true
	}, ok
}

// cylinderTangent is the slab of near for F = ρ − Radius, whose second derivative is at most 1/ρ.
func cylinderTangent(c *SlabCylinder, at r3.Vec, reach float64) (slab, bool) {
	axis, ok := c.Axis.Normalize()
	from := at.Sub(c.Origin)
	away := from.Sub(axis.Scale(from.Dot(axis)))
	rho := away.Len()
	least := rho - 2*reach
	if !ok || !(least > 0) || !(c.Radius > 0) || !(c.Delta >= 0) {
		return slab{}, false
	}
	size := largestCoordinate(at) + largestCoordinate(c.Origin) + from.Len() + c.Radius
	return slab{normal: away.Scale(1 / rho), height: c.Radius - rho,
		half: proofbound.AbsSumUpper(c.Delta, bend(1/least, reach), 8*cornerSlack*size)}, true
}

// torusTangent is the slab of near for F = d − Minor, with d the distance from the circle. Its second derivative is
// at most 1/d in the half plane through the axis and at most 1/ρ around the axis. A sphere's is at most 1/d.
func torusTangent(t *TrueTorus, at r3.Vec, reach float64) (slab, bool) {
	axis, ok := t.Axis.Normalize()
	from := at.Sub(t.Center)
	if !ok || !(t.Minor > 0) || !(t.Major >= 0) || !(t.Delta >= 0) {
		return slab{}, false
	}
	second := 0.0
	if t.Major > 0 {
		away := from.Sub(axis.Scale(from.Dot(axis)))
		rho := away.Len()
		least := rho - 2*reach
		if !(least > 0) {
			return slab{}, false
		}
		second = 1 / least
		from = from.Sub(away.Scale(t.Major / rho))
	}
	d := from.Len()
	least := d - 2*reach
	if !(least > 0) {
		return slab{}, false
	}
	size := largestCoordinate(at) + largestCoordinate(t.Center) + t.Major + t.Minor + d
	return slab{normal: from.Scale(1 / d), height: t.Minor - d,
		half: proofbound.AbsSumUpper(t.Delta, bend(max(second, 1/least), reach), 8*cornerSlack*size)}, true
}

// twistTangent is the slab of near for a twisted wall. With r, t and z a point's places along Radial, Turn and Axis,
//
//	F = cos(Lead·z)·r + sin(Lead·z)·t − Offset.
//
// Its second derivative joins z to the section by at most |Lead| and z to itself by at most Lead²·ρ.
func twistTangent(w *surfacegeom.Twist, delta float64, at r3.Vec, reach float64) (slab, bool) {
	from := at.Sub(w.Origin)
	r, t, z := from.Dot(w.Radial), from.Dot(w.Turn), from.Dot(w.Axis)
	sin, cos := math.Sincos(w.Lead * z)
	g := w.Radial.Scale(cos).Add(w.Turn.Scale(sin)).Add(w.Axis.Scale(w.Lead * (t*cos - r*sin)))
	steep := g.Len()
	if !(steep > 0.5) || !(delta >= 0) {
		return slab{}, false
	}
	lead, rho := math.Abs(w.Lead), proofbound.AbsSumUpper(math.Hypot(r, t), 2*reach)
	size := largestCoordinate(at) + largestCoordinate(w.Origin) + (from.Len()+reach)*(1+lead*from.Len()) + math.Abs(w.Offset)
	half := proofbound.AbsSumUpper(delta, bend(lead+lead*lead*rho, reach), 16*cornerSlack*size)
	return slab{normal: g.Scale(1 / steep), height: (w.Offset - cos*r - sin*t) / steep,
		half: proofbound.DivUpper(half, steep*(1-cornerSlack))}, true
}

// screwSlab is the slab of near for a screw surface. In the half plane at angle θ about the axis the swept line has slid by
// Pitch·θ/2π, so with (a, b) the line's unit normal over (ρ, z)
//
//	F = a·(ρ − Rho1) + b·(z − Pitch·θ/2π − Z1).
//
// The second derivatives of ρ and θ are at most 1/ρ and 1/ρ². Turns lie b·Pitch apart in F, and the slab is that of the
// nearest, so the reach must stay short of half way to the next.
func screwSlab(s *surfacegeom.Screw, at r3.Vec, reach float64) (slab, bool) {
	from := at.Sub(s.Origin)
	r, t := from.Dot(s.Radial), from.Dot(s.Turn)
	rho := math.Hypot(r, t)
	least := rho - 2*reach
	dr, dz := s.Rho2-s.Rho1, s.Z2-s.Z1
	length := math.Hypot(dr, dz)
	if !(least > 0) || !(length > 0) || !(s.Delta >= 0) {
		return slab{}, false
	}
	a, b := -dz/length, dr/length
	lead := s.Pitch / (2 * math.Pi)
	f := a*(rho-s.Rho1) + b*(from.Dot(s.Axis)-lead*math.Atan2(t, r)-s.Z1)
	outward := s.Radial.Scale(r / rho).Add(s.Turn.Scale(t / rho))
	around := s.Turn.Scale(r / rho).Sub(s.Radial.Scale(t / rho))
	g := outward.Scale(a).Add(s.Axis.Scale(b)).Sub(around.Scale(b * lead / rho))
	steep := g.Len()
	if apart := math.Abs(b * s.Pitch); apart > 0 {
		f = math.Remainder(f, apart)
		most := math.Hypot(1, b*lead/least)
		if !(proofbound.AbsSumUpper(f, 2*most*reach, s.Delta) < apart/2) {
			return slab{}, false
		}
	}
	size := largestCoordinate(at) + largestCoordinate(s.Origin) + from.Len() + math.Abs(s.Rho1) + math.Abs(s.Z1) + math.Abs(s.Pitch)
	second := math.Abs(a)/least + math.Abs(b*lead)/(least*least)
	// The line's direction is known to the rounding of its ends over its length.
	half := proofbound.AbsSumUpper(s.Delta, bend(second, reach), 64*cornerSlack*size*max(1, size/length))
	return slab{normal: g.Scale(1 / steep), height: -f / steep, half: proofbound.DivUpper(half, steep*(1-cornerSlack))}, steep > 0
}

// bend is how far a function whose second derivative is at most second departs from its tangent within reach.
func bend(second, reach float64) float64 {
	return proofbound.ProductUpper(second*(1+cornerSlack)/2, proofbound.ProductUpper(reach, reach))
}
