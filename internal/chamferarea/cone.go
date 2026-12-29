package chamferarea

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// vec is an exact world vector.
type vec [3]*big.Rat

func ratVec(v r3.Vec) (vec, bool) {
	out := vec{proof.FloatRat(v.X), proof.FloatRat(v.Y), proof.FloatRat(v.Z)}
	return out, out[0] != nil && out[1] != nil && out[2] != nil
}

// along is a + s·u + t·v.
func along(a, u, v vec, s, t *big.Rat) vec {
	var out vec
	for i := range out {
		out[i] = new(big.Rat).Add(a[i], new(big.Rat).Mul(u[i], s))
		out[i].Add(out[i], new(big.Rat).Mul(v[i], t))
	}
	return out
}

func inner(a, b vec) *big.Rat {
	out := new(big.Rat)
	for i := range a {
		out.Add(out, new(big.Rat).Mul(a[i], b[i]))
	}
	return out
}

// cone is a full revolution of a triangle: its corners as radius and position
// along the axis direction from the point on.
type cone struct {
	on, direction vec
	rho, z        [3]*big.Rat
}

// coneOf reads b where it denotes the exact full turn of a recorded triangle
// about an axis that is a signed coordinate direction.
func coneOf(b *topo.Body) (cone, bool) {
	var c cone
	p, ok := b.Payload.(revolveplan.Payload)
	if !ok || !b.Solid || !p.Full || p.SurfaceResult || p.Xform != r3.Identity() || p.OriginRest != (r3.Vec{}) ||
		p.SectionDelta != 0 || p.Carriers != nil || !signedAxes(p.Frame) || len(p.Profile.Holes) != 0 ||
		len(p.Profile.Outer.Segments) != 3 {
		return c, false
	}
	ax := p.Ax
	if ax.AUBound != 0 || ax.AVBound != 0 || ax.DUBound != 0 || ax.DVBound != 0 ||
		!(ax.DV == 0 && (ax.DU == 1 || ax.DU == -1) || ax.DU == 0 && (ax.DV == 1 || ax.DV == -1)) {
		return c, false
	}
	au, av := proof.FloatRat(ax.AU), proof.FloatRat(ax.AV)
	du, dv := proof.FloatRat(ax.DU), proof.FloatRat(ax.DV)
	corners, ok := cornersOf(p.Profile.Outer)
	origin, okO := ratVec(p.Frame.Origin())
	u, okU := ratVec(p.Frame.U())
	v, okV := ratVec(p.Frame.V())
	if !ok || !okO || !okU || !okV || au == nil || av == nil {
		return c, false
	}
	c.on = along(origin, u, v, au, av)
	c.direction = along(vec{new(big.Rat), new(big.Rat), new(big.Rat)}, u, v, du, dv)
	side := 0
	for i, q := range corners {
		from := sub(q, point{au, av})
		c.z[i] = dot(from, point{du, dv})
		across := cross(point{du, dv}, from)
		if across.Sign() == 0 || side != 0 && across.Sign() != side {
			return c, false
		}
		side = across.Sign()
		c.rho[i] = across.Abs(across)
	}
	return c, true
}

// seat is where a cone's slanted side meets a prism: the face it cuts, the
// axis in the section's plane, the radius b it meets the face at, its rise t
// per unit of radius and the square of the outline's farthest distance.
type seat struct {
	face     int
	axis     point
	b, t     *big.Rat
	farthest *big.Rat
}

// seat places c on the prism p whose section is s. It is found where the axis
// runs along the sweep and two corners lie beyond one end face, one of them
// inside radius b, while that face's inward side holds the third, and both the
// corners past b clear the whole outline.
func (c cone) seat(p prismrecord.Payload, s section) (seat, bool) {
	var out seat
	origin, okO := ratVec(p.Frame.Origin())
	u, okU := ratVec(p.Frame.U())
	v, okV := ratVec(p.Frame.V())
	n, okN := ratVec(p.Frame.N())
	if !okO || !okU || !okV || !okN {
		return out, false
	}
	lean := inner(c.direction, n)
	if new(big.Rat).Abs(lean).Cmp(big.NewRat(1, 1)) != 0 {
		return out, false
	}
	var from vec
	for i := range from {
		from[i] = new(big.Rat).Sub(c.on[i], origin[i])
	}
	out.axis = point{inner(from, u), inner(from, v)}
	out.farthest = new(big.Rat)
	for _, q := range s.corners {
		d := sub(q, out.axis)
		if d2 := dot(d, d); d2.Cmp(out.farthest) > 0 {
			out.farthest = d2
		}
	}
	base := inner(from, n)
	for face, level := range [2]float64{p.Z0, p.Z1} {
		inward := big.NewRat(1, 1)
		if face == 1 {
			inward.Neg(inward)
		}
		var w [3]*big.Rat
		var below []int
		above := -1
		for i := range w {
			height := new(big.Rat).Add(base, new(big.Rat).Mul(lean, c.z[i]))
			w[i] = height.Mul(height.Sub(height, proof.FloatRat(level)), inward)
			switch w[i].Sign() {
			case -1:
				below = append(below, i)
			case 1:
				above = i
			}
		}
		if len(below) != 2 || above < 0 {
			continue
		}
		for k, i := range below {
			foot := below[1-k]
			run := new(big.Rat).Sub(c.rho[above], c.rho[i])
			if run.Sign() <= 0 || square(c.rho[above]).Cmp(out.farthest) < 0 || square(c.rho[foot]).Cmp(out.farthest) < 0 {
				continue
			}
			t := new(big.Rat).Quo(new(big.Rat).Sub(w[above], w[i]), run)
			b := new(big.Rat).Sub(c.rho[i], new(big.Rat).Quo(w[i], t))
			if b.Sign() <= 0 || c.rho[i].Cmp(b) >= 0 {
				continue
			}
			out.face, out.t, out.b = face, t, b
			return out, true
		}
	}
	return out, false
}
