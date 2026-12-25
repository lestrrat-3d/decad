package meshthick

import (
	"math"

	"github.com/lestrrat-3d/r3"
)

// slabSlack is more than the relative distance between two slab crossings read with the ray's inverse and the same two read
// by a division: each is three roundings of at most 2^-53 away.
const slabSlack = 2e-15

// ray is a ray with what its box tests share.
type ray struct {
	o, d r3.Vec
	inv  r3.Vec // 1/d by component, +Inf for a zero component of either sign
	// steep marks a component so close to zero that a crossing read with its inverse may overflow.
	steep bool
}

func newRay(o, d r3.Vec) ray {
	r := ray{o: o, d: d}
	inverse := func(c float64) float64 {
		if c == 0 {
			return math.Inf(1)
		}
		inv := 1 / c
		r.steep = r.steep || math.Abs(inv) > 1e100
		return inv
	}
	r.inv = r3.Vec{X: inverse(d.X), Y: inverse(d.Y), Z: inverse(d.Z)}
	return r
}

// meets reports whether the ray reaches the box within maxDist, by the slab test, and always answers as divides does. It
// multiplies by the ray's inverse and leaves an answer within the rounding of that to divides. A component of zero gives
// an infinite crossing on the box's side of the ray, or no number at all where the ray runs along a side of the box. Every
// comparison below then fails, so that side does not cut the ray, as in divides.
func (r *ray) meets(b *box, maxDist float64) bool {
	in, out := 0.0, maxDist
	near, far := (b.lo.X-r.o.X)*r.inv.X, (b.hi.X-r.o.X)*r.inv.X
	if near > far {
		near, far = far, near
	}
	if near > in {
		in = near
	}
	if far < out {
		out = far
	}
	near, far = (b.lo.Y-r.o.Y)*r.inv.Y, (b.hi.Y-r.o.Y)*r.inv.Y
	if near > far {
		near, far = far, near
	}
	if near > in {
		in = near
	}
	if far < out {
		out = far
	}
	near, far = (b.lo.Z-r.o.Z)*r.inv.Z, (b.hi.Z-r.o.Z)*r.inv.Z
	if near > far {
		near, far = far, near
	}
	if near > in {
		in = near
	}
	if far < out {
		out = far
	}
	if !r.steep {
		if out < in*(1-slabSlack) {
			return false
		}
		if out > in*(1+slabSlack) {
			return true
		}
	}
	return r.divides(b, maxDist)
}

// divides is the slab test read by divisions. A ray that only touches the box meets it.
func (r *ray) divides(b *box, maxDist float64) bool {
	in, out := 0.0, maxDist
	for _, s := range [3]struct{ o, d, lo, hi float64 }{
		{r.o.X, r.d.X, b.lo.X, b.hi.X}, {r.o.Y, r.d.Y, b.lo.Y, b.hi.Y}, {r.o.Z, r.d.Z, b.lo.Z, b.hi.Z},
	} {
		if s.d == 0 {
			if s.o < s.lo || s.o > s.hi {
				return false
			}
			continue
		}
		near, far := (s.lo-s.o)/s.d, (s.hi-s.o)/s.d
		if near > far {
			near, far = far, near
		}
		in, out = max(in, near), min(out, far)
		if in > out {
			return false
		}
	}
	return true
}
