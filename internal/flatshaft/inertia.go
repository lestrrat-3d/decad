package flatshaft

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/boredshaft"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// UnitInertia is the inertia at density one of the shaft less what its flats take, integrated from the exact faces
// (agent-docs/flat-shaft-design.md §4). anchor is near the body's centroid.
func (p Payload) UnitInertia(ctx context.Context, anchor r3.Vec) (massmoment.UnitInertia, error) {
	refused := fmt.Errorf(`%w: the inertia of the shaft with flats is read from its mesh`, decaderr.ErrUnsupported)
	l := p.proven
	if l == nil {
		return massmoment.UnitInertia{}, refused
	}
	var lost moments
	for i, f := range l.flats {
		if err := ctx.Err(); err != nil {
			return massmoment.UnitInertia{}, err
		}
		var own moments
		for _, piece := range f.pieces {
			if !own.add(piece) {
				return massmoment.UnitInertia{}, refused
			}
		}
		lost.turn(own, l.flats[i].dir)
	}
	local, ok := lost.rational(l.Frame, l.reach())
	if !ok {
		return massmoment.UnitInertia{}, refused
	}
	total, err := massmoment.RevolveWorldMoments(ctx, p.Shaft.MassRecord(), anchor)
	if err != nil {
		return massmoment.UnitInertia{}, err
	}
	// The flats' moments are about the axis at the prism's start, and its frame's are about the frame's origin.
	prism := l.shaft.prism
	cu, cv, ok := l.Frame.Centre()
	if !ok {
		return massmoment.UnitInertia{}, refused
	}
	centre := [3]*big.Rat{proof.FloatRat(cu), proof.FloatRat(cv), proof.FloatRat(prism.Z0)}
	removed, err := massmoment.WorldMoments(massmoment.Shift(local, centre), prism.Frame, prism.Xform, anchor)
	if err != nil {
		return massmoment.UnitInertia{}, err
	}
	return massmoment.WorldUnitInertia(massmoment.Sub(total, removed))
}

// reach bounds the distance of every point of the shaft from the frame's origin.
func (l *Layout) reach() float64 {
	var far iv
	for _, w := range l.Walls {
		for end := range w.Ends {
			far = far.Hull(pt(w.Ends[end].Abs()).Add(pt(w.radius(end).Abs())))
		}
	}
	return far.Hi
}

// moments are a solid's volume and its first and second moments about the frame's origin.
type moments struct {
	volume iv
	first  [3]iv
	second [3][3]iv
}

// add takes in what one piece removes, in its flat's own directions. By the turn of the segment about the flat's direction, the
// moments that are odd across it are zero.
//
// With s and c the sine and the cosine of the segment's half angle a, so r·s = w and r·c = d, the integrals of u² and v² over
// the segment are r⁴a/4 − w·d·(d² − w²)/4 and r⁴a/4 − r²·w·d/3 + w·d·(d² − w²)/12.
func (m *moments) add(p Piece) bool {
	over := func(x iv, n float64) iv {
		out, _ := x.Div(pt(n))
		return out
	}
	low, ok := p.sum(func(a at) [5]series {
		area := a.radius.Mul(a.radius).Mul(a.angle).Sub(a.off.Mul(a.half)).Mul(a.speed)
		cube := a.half.Mul(a.half).Mul(a.half).Mul(a.speed)
		rise := a.z.Mul(area)
		return [5]series{area, cube, rise, a.z.Mul(cube), a.z.Mul(rise)}
	})
	if !ok {
		return false
	}
	square, ok := p.sum(func(a at) [5]series {
		r2, both := a.radius.Mul(a.radius), a.off.Mul(a.half)
		whole := r2.Mul(r2).Mul(a.angle).Scale(pt(0.25))
		skew := both.Mul(a.off.Mul(a.off).Sub(a.half.Mul(a.half)))
		return [5]series{whole.Sub(skew.Scale(pt(0.25))).Mul(a.speed),
			whole.Sub(r2.Mul(both).Scale(over(pt(1), 3))).Add(skew.Scale(over(pt(1), 12))).Mul(a.speed)}
	})
	if !ok {
		return false
	}
	twoThirds := over(pt(2), 3)
	m.volume = m.volume.Add(low[0])
	m.first[0] = m.first[0].Add(low[1].Mul(twoThirds))
	m.first[2] = m.first[2].Add(low[2])
	m.second[0][0] = m.second[0][0].Add(square[0])
	m.second[1][1] = m.second[1][1].Add(square[1])
	m.second[2][2] = m.second[2][2].Add(low[4])
	m.second[0][2] = m.second[0][2].Add(low[3].Mul(twoThirds))
	return true
}

// turn adds o, stated in the directions of a flat toward dir, in the frame's.
func (m *moments) turn(o moments, dir [2]iv) {
	x, y := dir[0], dir[1]
	u, v := o.second[0][0], o.second[1][1]
	m.volume = m.volume.Add(o.volume)
	m.first[0] = m.first[0].Add(o.first[0].Mul(x))
	m.first[1] = m.first[1].Add(o.first[0].Mul(y))
	m.first[2] = m.first[2].Add(o.first[2])
	m.second[0][0] = m.second[0][0].Add(u.Mul(x.Sq())).Add(v.Mul(y.Sq()))
	m.second[1][1] = m.second[1][1].Add(u.Mul(y.Sq())).Add(v.Mul(x.Sq()))
	m.second[0][1] = m.second[0][1].Add(u.Sub(v).Mul(x).Mul(y))
	m.second[0][2] = m.second[0][2].Add(o.second[0][2].Mul(x))
	m.second[1][2] = m.second[1][2].Add(o.second[0][2].Mul(y))
	m.second[2][2] = m.second[2][2].Add(o.second[2][2])
}

// rational states the moments for a solid within far of the origin. The frame is the axis of the Revolve to within rounding, so
// every point of the solid is where the Revolve has it to within slip, and each moment is charged for that.
func (m moments) rational(frame boredshaft.Frame, far float64) (massmoment.Moments, bool) {
	slip := pt(frame.Slip(far))
	reach := pt(far).Add(slip)
	first := m.volume.Mul(slip).Abs()
	second := pt(first).Mul(reach).Mul(pt(2)).Abs()
	ok := true
	state := func(x iv, charge float64) proofbound.RatInterval {
		x = x.Add(iv{Lo: -charge, Hi: charge})
		lo, hi := proof.FloatRat(x.Lo), proof.FloatRat(x.Hi)
		if lo == nil || hi == nil {
			ok = false
			return proofbound.PointInterval(new(big.Rat))
		}
		return proofbound.Interval(lo, hi)
	}
	out := massmoment.Moments{Volume: state(m.volume, 0)}
	for i := range 3 {
		out.First[i] = state(m.first[i], first)
		for j := i; j < 3; j++ {
			out.Second[i][j] = state(m.second[i][j], second)
			out.Second[j][i] = out.Second[i][j]
		}
	}
	return out, ok
}
