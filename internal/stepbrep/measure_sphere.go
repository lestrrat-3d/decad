package stepbrep

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stepread"
)

// sphereArea encloses a sphere face's area in square file units: 4πR² for a whole sphere (D5), 2πR·(R − (o − c)·â)
// for a cap (D6) and R²Ω for a great-circle patch (D7), Ω the patch's solid angle.
func (g *measureGeometry) sphereArea(f stepread.Entity, class FaceClass) (proofbound.RatInterval, error) {
	surface, err := g.c.r.entity(f.Params[2], "surface")
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	if len(surface.Params) < 3 {
		return proofbound.RatInterval{}, fmt.Errorf("%w: #%d is not a SPHERICAL_SURFACE", ErrMalformed, surface.ID)
	}
	radius, ok := surface.Params[2].(stepread.Number)
	if !ok || !(float64(radius) > 0) {
		return proofbound.RatInterval{}, fmt.Errorf("%w: #%d has no positive radius", ErrMalformed, surface.ID)
	}
	r := ratOfFloat(float64(radius))
	r2 := new(big.Rat).Mul(r, r)
	switch class.Shape {
	case ShapeWholeSphere:
		return proofbound.IntervalScale(proofbound.TwoPiInterval(), new(big.Rat).Mul(r2, big.NewRat(2, 1))), nil
	case ShapeSphereCap:
		centre, err := g.placementOrigin(surface.Params[1])
		if err != nil {
			return proofbound.RatInterval{}, err
		}
		return g.capArea(f, class, centre, r)
	default:
		centre, err := g.placementOrigin(surface.Params[1])
		if err != nil {
			return proofbound.RatInterval{}, err
		}
		omega, err := g.patchSolidAngle(f, class, centre)
		if err != nil {
			return proofbound.RatInterval{}, err
		}
		return proofbound.IntervalScale(omega, r2), nil
	}
}

// placementOrigin reads an AXIS2_PLACEMENT_3D's location exactly, in file units.
func (g *measureGeometry) placementOrigin(v stepread.Value) (ratVec3, error) {
	placement, err := g.c.r.entity(v, "placement")
	if err != nil {
		return ratVec3{}, err
	}
	if placement.Name != entityAxis2Placement3D || len(placement.Params) < 2 {
		return ratVec3{}, fmt.Errorf("%w: #%d is not an AXIS2_PLACEMENT_3D", ErrMalformed, placement.ID)
	}
	return g.c.exactPoint(placement.Params[1])
}

// capArea is D6's 2πR·(R − h), h = (o − c)·â with o and â from Classify's circle. A height enclosure proven at or
// beyond R in magnitude is ErrMalformed (the circle misses the sphere); one that reaches R is
// decaderr.ErrUnsupported.
func (g *measureGeometry) capArea(f stepread.Entity, class FaceClass, centre ratVec3, r *big.Rat) (proofbound.RatInterval, error) {
	circle := g.c.r.m.Entities[class.CapCircle]
	if len(circle.Params) < 3 {
		return proofbound.RatInterval{}, fmt.Errorf("%w: #%d is not a CIRCLE", ErrMalformed, circle.ID)
	}
	o, err := g.placementOrigin(circle.Params[1])
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	axis, err := g.c.exactPlacementAxis(circle.Params[1])
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	norm, err := sqrtInterval(dotRat(axis, axis))
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	along := dotRat(subRat(o, centre), axis)
	if class.CapSign < 0 {
		along.Neg(along)
	}
	h, ok := proofbound.IntervalQuo(proofbound.PointInterval(along), norm)
	if !ok {
		return proofbound.RatInterval{}, fmt.Errorf("%w: a circle's axis has no length", decaderr.ErrUnsupported)
	}
	magnitude := intervalAbs(h)
	switch {
	case magnitude.Lo.Cmp(r) >= 0:
		return proofbound.RatInterval{}, fmt.Errorf("%w: the cap circle of face #%d misses its sphere", ErrMalformed, f.ID)
	case magnitude.Hi.Cmp(r) >= 0:
		return proofbound.RatInterval{}, fmt.Errorf("%w: the cap circle of face #%d is not resolved from its sphere's pole", decaderr.ErrUnsupported, f.ID)
	}
	height := proofbound.IntervalSub(proofbound.PointInterval(r), h)
	return proofbound.IntervalScale(proofbound.IntervalMul(proofbound.TwoPiInterval(), height), r), nil
}

// patchSolidAngle is D7's Ω: with b̂_k the unit directions from the centre to the edges' walk-start vertices and P̂ the
// unit pole their sum gives (I18), Ω = Σ_k 2·atan2(P̂·(b̂_k×b̂_{k+1}), 1 + P̂·b̂_k + b̂_k·b̂_{k+1} + b̂_{k+1}·P̂), signed so
// that Ω > 0. Each term is a fan triangle's solid angle about P̂, a relative angle off atan2's cut; a term whose box
// meets the cut, or a sum that cannot be told from zero, is decaderr.ErrUnsupported.
func (g *measureGeometry) patchSolidAngle(f stepread.Entity, class FaceClass, centre ratVec3) (proofbound.RatInterval, error) {
	edges := class.Loops[0].Edges
	dirs := make([]proofbound.IvVec3, len(edges))
	pole := pointVec(ratVec3{new(big.Rat), new(big.Rat), new(big.Rat)})
	for i, oe := range edges {
		if err := g.budget.Step(); err != nil {
			return proofbound.RatInterval{}, err
		}
		v, err := g.c.exactVertex(g.t.Edges[oe.Edge].Entity, oe.Reversed)
		if err != nil {
			return proofbound.RatInterval{}, err
		}
		if dirs[i], err = unitAxis(subRat(v, centre)); err != nil {
			return proofbound.RatInterval{}, err
		}
		pole = proofbound.IvVec3Add(pole, dirs[i])
	}
	poleNorm, ok := proofbound.IntervalSqrt(proofbound.IvVec3NormSq(pole))
	if !ok || poleNorm.Lo.Sign() <= 0 {
		return proofbound.RatInterval{}, fmt.Errorf("%w: face #%d has no pole its edges surround", decaderr.ErrUnsupported, f.ID)
	}
	for k := range pole {
		pole[k], _ = proofbound.IntervalQuo(pole[k], poleNorm)
	}
	omega := proofbound.PointInterval(new(big.Rat))
	one := proofbound.PointInterval(big.NewRat(1, 1))
	for k := range dirs {
		a, b := dirs[k], dirs[(k+1)%len(dirs)]
		y := proofbound.IvVec3Dot(pole, proofbound.IvVec3Cross(a, b))
		x := proofbound.IntervalAdd(proofbound.IntervalAdd(one, proofbound.IvVec3Dot(pole, a)),
			proofbound.IntervalAdd(proofbound.IvVec3Dot(a, b), proofbound.IvVec3Dot(b, pole)))
		term, err := atan2Box(y, x)
		if err != nil {
			return proofbound.RatInterval{}, fmt.Errorf("face #%d: %w", f.ID, err)
		}
		omega = proofbound.IntervalAdd(omega, proofbound.IntervalScale(term, big.NewRat(2, 1)))
	}
	if omega.Hi.Sign() < 0 {
		omega = proofbound.IntervalNeg(omega)
	}
	if omega.Lo.Sign() > 0 && class.PatchComplement {
		full := proofbound.IntervalScale(proofbound.TwoPiInterval(), big.NewRat(2, 1))
		omega = proofbound.IntervalSub(full, omega)
	}
	if omega.Lo.Sign() > 0 {
		return omega, nil
	}
	return proofbound.RatInterval{}, fmt.Errorf("%w: the solid angle of face #%d is not resolved from zero", decaderr.ErrUnsupported, f.ID)
}
