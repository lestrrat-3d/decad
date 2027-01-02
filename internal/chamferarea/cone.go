package chamferarea

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// cone is a full revolution of a triangle: its corners as radius and position
// along the axis direction from the point on.
type cone struct {
	on, direction proof.DyV3
	rho, z        [3]*big.Rat
}

// coneOf reads b where it denotes the exact full turn of a recorded triangle
// about an axis that is a signed coordinate direction. Full alone does not
// state the denoted angle, so the denoted sweep decides.
func coneOf(b *topo.Body) (cone, bool) {
	p, ok := b.Payload.(revolveplan.Payload)
	if !ok || !b.Solid {
		return cone{}, false
	}
	return coneIn(p)
}

func coneIn(p revolveplan.Payload) (cone, bool) {
	var c cone
	if !p.Full || !p.Den.OneTurn() || p.SurfaceResult || p.Xform != r3.Identity() || p.OriginRest != (r3.Vec{}) ||
		p.OutlineDelta() != 0 || p.Carriers != nil || !signedAxes(p.Frame) || len(p.Profile.Holes) != 0 ||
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
	if !ok || au == nil || av == nil {
		return c, false
	}
	u, v := proof.DyVec(p.Frame.U()), proof.DyVec(p.Frame.V())
	at := func(s, t float64) proof.DyV3 {
		return proof.DvAdd(proof.DvScale(u, proof.MustDyOf(s)), proof.DvScale(v, proof.MustDyOf(t)))
	}
	c.on = proof.DvAdd(proof.DyVec(p.Frame.Origin()), at(ax.AU, ax.AV))
	c.direction = at(ax.DU, ax.DV)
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
func (c cone) seat(f r3.Frame, s section) (seat, bool) {
	var out seat
	n := proof.DyVec(f.N())
	lean := proof.DvDot(c.direction, n).Rat()
	if new(big.Rat).Abs(lean).Cmp(big.NewRat(1, 1)) != 0 {
		return out, false
	}
	from := proof.DvSub(c.on, proof.DyVec(f.Origin()))
	out.axis = point{proof.DvDot(from, proof.DyVec(f.U())).Rat(), proof.DvDot(from, proof.DyVec(f.V())).Rat()}
	out.farthest = new(big.Rat)
	for _, q := range s.corners {
		d := sub(q, out.axis)
		if d2 := dot(d, d); d2.Cmp(out.farthest) > 0 {
			out.farthest = d2
		}
	}
	base := proof.DvDot(from, n).Rat()
	for face, level := range [2]*big.Rat{s.z0, s.z1} {
		inward := big.NewRat(1, 1)
		if face == 1 {
			inward.Neg(inward)
		}
		var w [3]*big.Rat
		var below []int
		above := -1
		for i := range w {
			height := new(big.Rat).Add(base, new(big.Rat).Mul(lean, c.z[i]))
			w[i] = height.Mul(height.Sub(height, level), inward)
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
