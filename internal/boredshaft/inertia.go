package boredshaft

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// UnitInertia is the inertia at density one of a shaft or a pipe less what its bores take, integrated from the exact
// faces (agent-docs/bored-shaft-design.md). anchor is near the body's centroid. It refuses with decaderr.ErrUnsupported a
// record whose solid is more than that: a union of the shaft and its bars, a shaft that is one wall of a larger solid, or
// a shaft whose ends are not where it records them.
func (p Payload) UnitInertia(ctx context.Context, anchor r3.Vec) (massmoment.UnitInertia, error) {
	refused := fmt.Errorf("%w: the bored shaft's inertia is read from its mesh", decaderr.ErrUnsupported)
	if p.joined || p.host != nil || !plain(p.Shaft) {
		return massmoment.UnitInertia{}, refused
	}
	cu, cv, _, ok := circle(p.Shaft)
	if !ok {
		return massmoment.UnitInertia{}, refused
	}
	_, radius, cuts, err := p.cuts()
	if err != nil {
		return massmoment.UnitInertia{}, err
	}
	hollows, err := p.hollows(cuts)
	if err != nil {
		return massmoment.UnitInertia{}, err
	}
	solid := p.Shaft
	var hollow iv
	if p.tube != nil {
		s, ok := seatOf(p.Shaft)
		if !ok {
			return massmoment.UnitInertia{}, refused
		}
		solid, hollow = p.tube.record, wide(p.tube.radius, 4*s.defect)
	}
	var taken solidMoments
	for i := range cuts {
		if err := ctx.Err(); err != nil {
			return massmoment.UnitInertia{}, err
		}
		m, ok := cuts[i].moments(radius)
		if !ok {
			return massmoment.UnitInertia{}, refused
		}
		taken.add(m, false)
		if p.tube == nil {
			continue
		}
		// From a pipe the bore takes what it takes from the solid shaft less what lies in the hollow.
		inner := hollows[i]
		inner.Ends, inner.Stops, inner.Slip = cuts[i].Ends, cuts[i].Stops, cuts[i].Slip
		if m, ok = inner.moments(hollow); !ok {
			return massmoment.UnitInertia{}, refused
		}
		taken.add(m, true)
	}
	total, err := massmoment.PrismWorldMoments(ctx, solid.MassRecord(), anchor)
	if err != nil {
		return massmoment.UnitInertia{}, err
	}
	local, ok := taken.rational()
	if !ok {
		return massmoment.UnitInertia{}, refused
	}
	// The bores' moments are about the circle's centre at Z0, and the frame's are about its origin.
	var centre [3]*big.Rat
	for i, v := range [3]float64{cu, cv, p.Shaft.Z0} {
		centre[i] = proof.FloatRat(v)
	}
	removed, err := massmoment.WorldMoments(massmoment.Shift(local, centre), p.Shaft.Frame, p.Shaft.Xform, anchor)
	if err != nil {
		return massmoment.UnitInertia{}, err
	}
	return massmoment.WorldUnitInertia(massmoment.Sub(total, removed))
}

// solidMoments are a solid's volume and its first and second moments about the circle's centre at Z0, in the shaft's
// coordinates.
type solidMoments struct {
	volume iv
	first  [3]iv
	second [3][3]iv
}

func (m *solidMoments) add(o solidMoments, less bool) {
	sum := func(a, b iv) iv {
		if less {
			return a.Sub(b)
		}
		return a.Add(b)
	}
	m.volume = sum(m.volume, o.volume)
	for i := range m.first {
		m.first[i] = sum(m.first[i], o.first[i])
		for j := range m.second[i] {
			m.second[i][j] = sum(m.second[i][j], o.second[i][j])
		}
	}
}

func (m solidMoments) rational() (massmoment.Moments, bool) {
	ok := true
	state := func(x iv) proofbound.RatInterval {
		lo, hi := proof.FloatRat(x.Lo), proof.FloatRat(x.Hi)
		if lo == nil || hi == nil {
			ok = false
			return proofbound.PointInterval(new(big.Rat))
		}
		return proofbound.Interval(lo, hi)
	}
	out := massmoment.Moments{Volume: state(m.volume)}
	for i := range out.First {
		out.First[i] = state(m.first[i])
		for j := range out.Second[i] {
			out.Second[i][j] = state(m.second[i][j])
		}
	}
	return out, ok
}

// moments are those of what c takes from a shaft of radius R, which c's integrals were made for.
//
// A removed point is Foot + x·n + y·m + s·d, with n the common normal, d the bore's direction and m = d × n, and lies
// over the disc x² + y² ≤ r² with |s·Sin − y·Cos| ≤ w, w² = R² − (e + x)². A bore that passes the shaft takes s between
// (y·Cos ∓ w)/Sin, and integrating over s and then y leaves integrals over x, of which K = ∫x²hw, Q = ∫h³w and
// W = ∫hw³ are summed here, h² = r² − x². One that stops at E takes s from E to one mouth, say (y·Cos + w)/Sin: the half
// turn (y, s) → (−y, −s) makes every even moment half of the passing bore's less the disc's from 0 to E, and the odd ones
// are moments of a disc.
func (c Cut) moments(R iv) (solidMoments, bool) {
	sums, ok := c.sum(R, func(q quad) [4]intervaljet.Jet {
		volume := q.chord.Mul(q.half).Mul(q.speed)
		return [4]intervaljet.Jet{q.x.Mul(q.x).Mul(volume), q.half.Mul(q.half).Mul(volume), q.chord.Mul(q.chord).Mul(volume)}
	})
	if !ok {
		return solidMoments{}, false
	}
	K, Q, W := sums[0], sums[1], sums[2]
	pt := intervaljet.Point
	S, C := c.Sin, c.Cos
	over := func(x, y iv) iv {
		out, _ := x.Div(y)
		return out
	}
	four, third := pt(4), over(pt(4), pt(3))
	// In the coordinates (x, y, s) of the bore.
	volume := c.Volume
	first := [3]iv{c.Moment, {}, {}}
	var second [3][3]iv
	second[0][0] = over(four.Mul(K), S)
	second[1][1] = over(third.Mul(Q), S)
	second[1][2] = over(third.Mul(C).Mul(Q), S.Sq())
	second[2][2] = over(third.Mul(W.Add(C.Sq().Mul(Q))), S.Sq().Mul(S))
	if c.blind() {
		stop, mouth := c.Ends[0], pt(1)
		if c.Stops[1] {
			stop, mouth = c.Ends[1], pt(-1)
		}
		E := stop.Mul(mouth)
		half, disc := pt(0.5), pi.Mul(c.Radius.Sq())
		bend := disc.Mul(c.Radius.Sq()).Mul(pt(0.25)) // ∫y² over the disc
		volume = volume.Mul(half).Sub(E.Mul(disc))
		first[0] = first[0].Mul(half)
		first[1] = over(bend.Mul(C), S).Mul(mouth)
		squares := over(C.Sq().Mul(bend).Add(R.Sq().Sub(c.Offset.Sq()).Mul(disc)).Sub(bend), S.Sq())
		first[2] = squares.Sub(E.Sq().Mul(disc)).Mul(half).Mul(mouth)
		for i := range second {
			for j := i; j < 3; j++ {
				second[i][j] = second[i][j].Mul(half)
			}
		}
		second[0][0] = second[0][0].Sub(E.Mul(bend))
		second[1][1] = second[1][1].Sub(E.Mul(bend))
		second[2][2] = second[2][2].Sub(over(E.Sq().Mul(E).Mul(disc), pt(3)))
		second[0][2] = over(c.Offset.Mul(bend), S.Sq()).Mul(mouth).Neg()
	}
	for i := range second {
		for j := range i {
			second[i][j] = second[j][i]
		}
	}
	// The integrals above are those of a round bore with a square floor. The denoted one is a slightly elliptic bore with a
	// tilted floor, and the two differ only inside a shell, whose volume bounds what each moment can differ by.
	shell, far := c.shell(R)
	volume = give(volume, shell)
	first[0], first[1], first[2] = give(first[0], shell*far), give(first[1], shell*far), give(first[2], shell*far)
	for i := range second {
		for j := range second[i] {
			second[i][j] = give(second[i][j], shell*far*far)
		}
	}
	// In the shaft's coordinates, about Foot and then about the origin.
	m := intervaljet.Cross3V(c.Axis, c.Normal)
	basis := [3][3]iv{c.Normal, m, c.Axis} // basis[a] is the direction of the bore's coordinate a
	var out solidMoments
	out.volume = volume
	var arm [3]iv
	for i := range arm {
		for a := range basis {
			arm[i] = arm[i].Add(basis[a][i].Mul(first[a]))
		}
	}
	for i := range out.first {
		out.first[i] = arm[i].Add(c.Foot[i].Mul(volume))
		for j := range out.second[i] {
			var at iv
			for a := range basis {
				for b := range basis {
					at = at.Add(basis[a][i].Mul(basis[b][j]).Mul(second[a][b]))
				}
			}
			out.second[i][j] = at.Add(c.Foot[i].Mul(arm[j])).Add(arm[i].Mul(c.Foot[j])).
				Add(c.Foot[i].Mul(c.Foot[j]).Mul(volume))
		}
	}
	return out, true
}

// shell bounds the volume in which the bore c states and the one its tool denotes differ inside a shaft of radius R, and
// far the distance from the origin of every point there. The removed set is the shaft, which is exact in its own
// coordinates, cut by the bore's cylinder and, for a blind one, by the floor's side. Changing the cylinder changes the set
// only where the radial distance lies within Slip of the radius, and changing the floor only where the height lies within
// Slip of it, inside the cylinder. Neither bound needs the two surfaces to cross the shaft alike.
func (c Cut) shell(R iv) (volume, far float64) {
	up := func(x float64) float64 { return intervaljet.Up(x * (1 + 0x1p-40)) }
	d := c.Slip
	outer := up(c.Radius.Hi + d)
	// The bore's length inside the shaft, and past it by what the floor or an end can move.
	length := up(up(up(2*up(R.Hi+outer))/c.Sin.Lo) + up(2*d))
	// The section of the shell is π((r+d)² − (r−d)²) = 4πrd, and the whole disc where d reaches the radius.
	section := up(up(4*c.Radius.Hi) * d)
	if d > c.Radius.Lo {
		section = up(outer * outer)
	}
	volume = up(math.Pi * section * length)
	if c.blind() {
		volume = up(volume + up(math.Pi*up(outer*outer)*up(2*d)))
	}
	far = up(length + outer)
	for i := range c.Foot {
		far = up(far + max(-c.Foot[i].Lo, c.Foot[i].Hi))
	}
	return volume, far
}
