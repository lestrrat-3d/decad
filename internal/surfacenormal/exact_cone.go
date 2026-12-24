package surfacenormal

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// RatVec is a vector of exact rationals.
type RatVec = [3]*big.Rat

// ExactAxis returns the line r turns about, a point of it and its direction, when r states them exactly and sweeps an
// exact circle: every leaf of its origin and basis is a point, the three basis vectors are orthogonal, and the two
// radial ones have one length. ok is false for a cap, and for any record that leaves one of these open.
func (r *Revolved) ExactAxis() (origin, axis RatVec, ok bool) {
	if r == nil || !r.Valid || r.Cap {
		return RatVec{}, RatVec{}, false
	}
	origin, ok = points(r.Origin)
	if !ok {
		return RatVec{}, RatVec{}, false
	}
	var basis [3]RatVec
	for i := range basis {
		if basis[i], ok = points(r.Basis[i]); !ok {
			return RatVec{}, RatVec{}, false
		}
	}
	u, v, w := basis[0], basis[1], basis[2]
	if RatDot(u, v).Sign() != 0 || RatDot(u, w).Sign() != 0 || RatDot(v, w).Sign() != 0 ||
		RatDot(u, u).Sign() == 0 || RatDot(w, w).Sign() == 0 || RatDot(u, u).Cmp(RatDot(v, v)) != 0 {
		return RatVec{}, RatVec{}, false
	}
	return origin, w, true
}

// ExactCone is a cone stated in exact rationals: its apex, a vector along its axis towards the side it opens to, and
// the squared tangent of its half-angle.
type ExactCone struct {
	Apex, Axis RatVec
	TanSquared *big.Rat
}

// ExactCone returns the one cone every meridian run of r lies on. ok is false when r states no exact axis
// (ExactAxis), a run or its end is not exact, a run is a cylinder's or a plane's, or two runs lie on different cones.
func (r *Revolved) ExactCone() (ExactCone, bool) {
	origin, w, ok := r.ExactAxis()
	if !ok || r.Circular || len(r.Runs) == 0 || len(r.Ends) != len(r.Runs) {
		return ExactCone{}, false
	}
	var slope, level *big.Rat
	for i, run := range r.Runs {
		dz, okZ := point(run[0])
		drho, okRho := point(run[1])
		z, okEndZ := point(r.Ends[i][0][0])
		rho, okEndRho := point(r.Ends[i][0][1])
		if !okZ || !okRho || !okEndZ || !okEndRho || dz.Sign() == 0 || drho.Sign() == 0 {
			return ExactCone{}, false
		}
		// The run's line is z = level + slope·ρ, and it meets the axis at level.
		k := new(big.Rat).Quo(dz, drho)
		at := new(big.Rat).Sub(z, new(big.Rat).Mul(k, rho))
		if slope == nil {
			slope, level = k, at
			continue
		}
		if slope.Cmp(k) != 0 || level.Cmp(at) != 0 {
			return ExactCone{}, false
		}
	}
	u, _ := points(r.Basis[0])
	c := ExactCone{}
	opens := big.NewRat(int64(slope.Sign()), 1)
	for i := range 3 {
		c.Apex[i] = new(big.Rat).Add(origin[i], new(big.Rat).Mul(w[i], level))
		c.Axis[i] = new(big.Rat).Mul(w[i], opens)
	}
	// A point at (z, ρ) lies ρ·|u| from the axis and (z − level)·|w| along it.
	c.TanSquared = new(big.Rat).Quo(RatDot(u, u), new(big.Rat).Mul(new(big.Rat).Mul(slope, slope), RatDot(w, w)))
	return c, true
}

// Same reports whether c and o are one cone: one apex, one axis opening the same way, and one half-angle.
func (c ExactCone) Same(o ExactCone) bool {
	for i := range c.Apex {
		if c.Apex[i].Cmp(o.Apex[i]) != 0 {
			return false
		}
	}
	return ratParallel(c.Axis, o.Axis) && RatDot(c.Axis, o.Axis).Sign() > 0 && c.TanSquared.Cmp(o.TanSquared) == 0
}

// OnAxis reports whether the line through origin along axis is c's own axis.
func (c ExactCone) OnAxis(origin, axis RatVec) bool {
	var d RatVec
	for i := range d {
		d[i] = new(big.Rat).Sub(origin[i], c.Apex[i])
	}
	return ratParallel(c.Axis, axis) && ratParallel(c.Axis, d)
}

// RatDot is the dot product of a and b.
func RatDot(a, b RatVec) *big.Rat {
	s := new(big.Rat)
	for i := range a {
		s.Add(s, new(big.Rat).Mul(a[i], b[i]))
	}
	return s
}

// ratParallel reports whether a × b is zero.
func ratParallel(a, b RatVec) bool {
	for i := range 3 {
		j, k := (i+1)%3, (i+2)%3
		if new(big.Rat).Mul(a[j], b[k]).Cmp(new(big.Rat).Mul(a[k], b[j])) != 0 {
			return false
		}
	}
	return true
}

func point(iv proofbound.RatInterval) (*big.Rat, bool) {
	if iv.Lo == nil || iv.Hi == nil || iv.Lo.Cmp(iv.Hi) != 0 {
		return nil, false
	}
	return iv.Lo, true
}

func points(iv proofbound.IvVec3) (RatVec, bool) {
	var out RatVec
	for i := range out {
		p, ok := point(iv[i])
		if !ok {
			return RatVec{}, false
		}
		out[i] = p
	}
	return out, true
}

// ExactSquare reports whether every meridian run of r is exactly parallel to the axis or exactly square to it, so that
// r is made of cylinders and flat rings.
func (r *Revolved) ExactSquare() bool {
	if _, _, ok := r.ExactAxis(); !ok || r.Circular || len(r.Runs) == 0 {
		return false
	}
	for _, run := range r.Runs {
		dz, okZ := point(run[0])
		drho, okRho := point(run[1])
		if !okZ || !okRho || (dz.Sign() == 0) == (drho.Sign() == 0) {
			return false
		}
	}
	return true
}
