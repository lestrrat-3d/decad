package crossprism

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// UnitInertia is the inertia at density one, integrated over the slabs (agent-docs/cross-extrusion-design.md §5). anchor is
// near the body's centroid.
func (p Payload) UnitInertia(ctx context.Context, anchor r3.Vec) (massmoment.UnitInertia, error) {
	const count = 10 // the volume, the three first moments and the six second ones
	var total [count]iv
	half, third := intervaljet.SeriesConst(pt(0.5)), iv{Lo: intervaljet.Down(1.0 / 3), Hi: intervaljet.Up(1.0 / 3)}
	reach := p.reach()
	for k := range p.Slabs {
		if err := ctx.Err(); err != nil {
			return massmoment.UnitInertia{}, err
		}
		sums, err := p.slabAt(k, every...).sum(count, reach, smallRest, every, func(r reading, out []series) bool {
			// Each axis across the sweep gives the integrals of 1, x and x² between its two walls.
			powers := func(low, high int) (length, first, second series) {
				a, b := r.at[low], r.at[high]
				length = b.Sub(a)
				sum := a.Add(b)
				return length, length.Mul(sum).Mul(half), length.Mul(sum.Mul(sum).Sub(a.Mul(b))).Scale(third)
			}
			u0, u1, u2 := powers(lowU, highU)
			v0, v1, v2 := powers(lowV, highV)
			v0, v1, v2 = v0.Mul(r.rate), v1.Mul(r.rate), v2.Mul(r.rate)
			out[0], out[1], out[2] = u0.Mul(v0), u1.Mul(v0), u0.Mul(v1)
			out[3] = out[0].Mul(r.w)
			out[4], out[5], out[6] = u2.Mul(v0), u0.Mul(v2), out[3].Mul(r.w)
			out[7], out[8], out[9] = u1.Mul(v1), out[1].Mul(r.w), out[2].Mul(r.w)
			return true
		})
		if err != nil {
			return massmoment.UnitInertia{}, err
		}
		for i := range total {
			total[i] = total[i].Add(sums[i])
		}
	}
	// What lies between the held body and the operands' own common part is within reach of every axis.
	charge, grown := p.outlineCharge(), intervaljet.Up(reach+p.Delta)
	ok := true
	state := func(i int) proofbound.RatInterval {
		slack := charge
		if i > 0 {
			slack = proofbound.ProductUpper(slack, grown)
		}
		if i > 3 {
			slack = proofbound.ProductUpper(slack, grown)
		}
		x := total[i].Add(iv{Lo: -slack, Hi: slack})
		low, high := proof.FloatRat(x.Lo), proof.FloatRat(x.Hi)
		if low == nil || high == nil {
			ok = false
			return proofbound.PointInterval(new(big.Rat))
		}
		return proofbound.Interval(low, high)
	}
	var axis [3]int // the frame's axis that u, v and w run along
	axis[0], axis[1], axis[2] = 2, p.V, 1-p.V
	m := massmoment.Moments{Volume: state(0)}
	for i, at := range axis {
		m.First[at], m.Second[at][at] = state(1+i), state(4+i)
	}
	for i, pair := range [3][2]int{{0, 1}, {0, 2}, {1, 2}} {
		a, b := axis[pair[0]], axis[pair[1]]
		m.Second[a][b] = state(7 + i)
		m.Second[b][a] = m.Second[a][b]
	}
	if !ok {
		return massmoment.UnitInertia{}, fmt.Errorf("%w: the common part's inertia is not finite", decaderr.ErrUnsupported)
	}
	world, err := massmoment.WorldMoments(m, p.Frame, p.Xform, anchor)
	if err != nil {
		return massmoment.UnitInertia{}, err
	}
	return massmoment.WorldUnitInertia(world)
}
