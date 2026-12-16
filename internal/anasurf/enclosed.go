package anasurf

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// Enclosed holds a plane known only within bounds: the plane through some point of At whose normal, not unit, is some
// vector of N, pointing out of the material. Len holds that vector's length. Every step rounds outward, so each reading
// holds for the plane itself.
type Enclosed struct {
	N, At proofbound.IvVec3
	Len   proofbound.RatInterval
}

// Enclose reads the exact plane p, which passes through at.
func Enclose(p Plane, at r3.Vec) (Enclosed, error) {
	point, ok := proofbound.IvVec3Of(at)
	if !ok {
		return Enclosed{}, fmt.Errorf("%w: a plane passes through no finite point", ErrSingular)
	}
	norm, err := p.Norm()
	if err != nil {
		return Enclosed{}, err
	}
	var n proofbound.IvVec3
	for i := range n {
		n[i] = proofbound.PointInterval(p.N[i])
	}
	return Enclosed{N: n, At: point, Len: norm}, nil
}

// Through holds every plane that passes through a point of each corner's ball, with the side out points to as its outer
// one. ErrSingular says that the bounds leave the normal or its side open, as for corners that lie nearly on one line.
func Through(corners [3]topo.TrueCorner, out [3]*big.Rat) (Enclosed, error) {
	var at [3]proofbound.IvVec3
	for i, c := range corners {
		box, ok := Ball(c)
		if !ok {
			return Enclosed{}, fmt.Errorf("%w: a corner has no finite bound", ErrSingular)
		}
		at[i] = box
	}
	n := proofbound.IvVec3Cross(proofbound.IvVec3Sub(at[1], at[0]), proofbound.IvVec3Sub(at[2], at[0]))
	side := proofbound.IvVec3Dot(n, exactVec(out))
	switch {
	case side.Lo.Sign() > 0:
	case side.Hi.Sign() < 0:
		for i := range n {
			n[i] = proofbound.IntervalNeg(n[i])
		}
	default:
		return Enclosed{}, fmt.Errorf("%w: the corners leave the side of their plane open", ErrSingular)
	}
	norm, ok := proofbound.IntervalSqrt(proofbound.IvVec3NormSq(n))
	if !ok || norm.Lo.Sign() <= 0 {
		return Enclosed{}, fmt.Errorf("%w: the normal length has no enclosure", ErrSingular)
	}
	return Enclosed{N: n, At: at[0], Len: norm}, nil
}

// Ball is the box about the ball of c. It is false for a corner that is not finite.
func Ball(c topo.TrueCorner) (proofbound.IvVec3, bool) {
	box, ok := proofbound.IvVec3Of(c.At)
	r, okR := proofbound.RatOf(c.Bound)
	if !ok || !okR || r.Sign() < 0 {
		return proofbound.IvVec3{}, false
	}
	for i := range box {
		box[i] = proofbound.IntervalWiden(box[i], r)
	}
	return box, true
}

func exactVec(v [3]*big.Rat) proofbound.IvVec3 {
	return proofbound.IvVec3{proofbound.PointInterval(v[0]), proofbound.PointInterval(v[1]), proofbound.PointInterval(v[2])}
}

// Beyond encloses |N| times the signed distance by which a point of x lies beyond the plane moved t into its material.
// A negative reading is inside.
func (p Enclosed) Beyond(t *big.Rat, x proofbound.IvVec3) proofbound.RatInterval {
	return proofbound.IntervalAdd(proofbound.IvVec3Dot(p.N, proofbound.IvVec3Sub(x, p.At)), proofbound.IntervalScale(p.Len, t))
}

// Off bounds the distance of x from the plane. It is false for a point that is not finite.
func (p Enclosed) Off(x r3.Vec) (float64, bool) {
	return p.offMoved(new(big.Rat), x)
}

// offMoved bounds the distance of x from the plane moved t into its material.
func (p Enclosed) offMoved(t *big.Rat, x r3.Vec) (float64, bool) {
	at, ok := proofbound.IvVec3Of(x)
	if !ok {
		return 0, false
	}
	far := proofbound.IntervalAbsUpper(p.Beyond(t, at))
	return proofbound.RatFloatUp(new(big.Rat).Quo(far, p.Len.Lo)), true
}

// MeetNear encloses the common point of a, b and c, each moved t into its material, as its difference from near. Near
// the point every right-hand side is small, so a wide normal widens the answer only by its part of that small side, and a
// place far from the origin costs nothing. ErrSingular says that the enclosures leave it open whether the planes meet in
// one point.
func MeetNear(a, b, c Enclosed, t *big.Rat, near r3.Vec) (proofbound.IvVec3, error) {
	at, ok := proofbound.IvVec3Of(near)
	if !ok {
		return proofbound.IvVec3{}, fmt.Errorf("%w: the point is not finite", ErrSingular)
	}
	planes := [3]Enclosed{a, b, c}
	one := proofbound.PointInterval(big.NewRat(1, 1))
	var sum proofbound.IvVec3
	var det proofbound.RatInterval
	for i, p := range planes {
		turn := proofbound.IvVec3Cross(planes[(i+1)%3].N, planes[(i+2)%3].N)
		side := proofbound.IntervalNeg(p.Beyond(t, at))
		if i == 0 {
			det = proofbound.IvVec3Dot(p.N, turn)
			sum = proofbound.IvVec3Mul(turn, side)
			continue
		}
		sum = proofbound.IvVec3Add(sum, proofbound.IvVec3Mul(turn, side))
	}
	inverse, ok := proofbound.IntervalQuo(one, det)
	if !ok {
		return proofbound.IvVec3{}, ErrSingular
	}
	return proofbound.IvVec3Mul(sum, inverse), nil
}

// Radius is an upper bound on the length of every vector of v.
func Radius(v proofbound.IvVec3) float64 {
	sum := new(big.Rat)
	for _, iv := range v {
		far := proofbound.IntervalAbsUpper(iv)
		sum.Add(sum, new(big.Rat).Mul(far, far))
	}
	return proofbound.RatSqrtUp(sum)
}

// Departure bounds how far the plane through origin with the exact normal n lies from p moved t into its material: the
// distance of origin from it, plus the distance of the two unit normals. Two unit vectors less than a right angle apart
// differ by at most the square root of two times the sine between them, which 3/2 covers.
func (p Enclosed) Departure(t *big.Rat, n [3]*big.Rat, origin r3.Vec) (float64, error) {
	position, ok := p.offMoved(t, origin)
	if !ok {
		return 0, fmt.Errorf("%w: the origin is not finite", ErrSingular)
	}
	held := exactVec(n)
	length, ok := proofbound.IntervalSqrt(proofbound.IvVec3NormSq(held))
	if !ok || length.Lo.Sign() <= 0 || proofbound.IvVec3Dot(p.N, held).Lo.Sign() <= 0 {
		return 0, fmt.Errorf("%w: the normal turns from the plane's by a right angle or more", ErrSingular)
	}
	across, ok := proofbound.RatOf(Radius(proofbound.IvVec3Cross(p.N, held)))
	if !ok {
		return 0, fmt.Errorf("%w: the turn of the normal has no bound", ErrSingular)
	}
	across.Mul(across, big.NewRat(3, 2))
	across.Quo(across, new(big.Rat).Mul(p.Len.Lo, length.Lo))
	return proofbound.AbsSumUpper(position, proofbound.RatFloatUp(across)), nil
}
