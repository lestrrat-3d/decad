package boredshaft

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// boxShare is the width, as a share of the shaft's radius, down to which the
// search for a box side goes, and boxCells how many cells it reads at most. Past
// them it takes each open cell as it is, which only widens the answer.
const (
	boxShare = 0x1p-20
	boxCells = 1024
)

// reach encloses the largest value of dir·p over the common part of the two
// bars. Every face of that part is made of straight lines that end on the
// mouths or on the rim of a flat end inside, so the largest value is on one of them. With x = ±r(1 − t²)/(1 + t²) and
// y = ±2rt/(1 + t²), t in [0, 1], a mouth's point is
// Foot + x·n + y·(d × n) + ((±sqrt(R² − (e + x)²) + y·cos a)/sin a)·d.
func reach(radius iv, cut Cut, dir [3]iv) (iv, bool) {
	pt, con := intervaljet.Point, intervaljet.JetConst
	across := intervaljet.Cross3V(cut.Axis, cut.Normal)
	foot := intervaljet.Dot3V(dir, cut.Foot)
	kx, ky, ks := intervaljet.Dot3V(dir, cut.Normal), intervaljet.Dot3V(dir, across), intervaljet.Dot3V(dir, cut.Axis)
	at := func(t iv, arc int) (intervaljet.Jet, bool) {
		sign := func(bit int) iv { return pt(1 - 2*float64(arc>>bit&1)) }
		v := con(t)
		v.A = pt(1)
		one := con(pt(1)).Add(v.Mul(v))
		x, _ := con(cut.Radius).Mul(con(pt(1)).Sub(v.Mul(v))).Div(one)
		y, _ := con(pt(2).Mul(cut.Radius)).Mul(v).Div(one)
		x, y = x.Scale(sign(0)), y.Scale(sign(1))
		off := con(cut.Offset).Add(x)
		w, ok := con(radius.Sq()).Sub(off.Mul(off)).Sqrt()
		if !ok {
			return intervaljet.Jet{}, false
		}
		s, ok := w.Scale(sign(2)).Add(y.Scale(cut.Cos)).Div(con(cut.Sin))
		return con(foot).Add(x.Scale(kx)).Add(y.Scale(ky)).Add(s.Scale(ks)), ok
	}
	type cell struct {
		lo, width float64
		arc       int
	}
	best := iv{Lo: math.Inf(-1), Hi: math.Inf(-1)}
	for m, end := range cut.Ends {
		if !cut.Stops[m] {
			continue
		}
		spread, ok := kx.Sq().Add(ky.Sq()).Sqrt()
		if !ok {
			return iv{}, false
		}
		best = foot.Add(end.Mul(ks)).Add(cut.Radius.Mul(spread))
	}
	near := boxShare * radius.Hi
	todo := make([]cell, 0, 32)
	for arc := range 8 {
		if cut.Stops[1-arc>>2] {
			continue // no mouth on that side
		}
		todo = append(todo, cell{width: 1, arc: arc})
	}
	for read := 0; len(todo) != 0; read++ {
		q := todo[len(todo)-1]
		todo = todo[:len(todo)-1]
		half := q.width / 2 // every cell's ends are dyadic, so they are exact
		over, ok := at(iv{Lo: q.lo, Hi: q.lo + q.width}, q.arc)
		mid, held := at(pt(q.lo+half), q.arc)
		if !ok || !held {
			return iv{}, false
		}
		best.Lo = max(best.Lo, mid.V.Lo)
		// Taylor about the middle of the cell.
		top := mid.V.Add(pt(mid.A.Abs()).Mul(pt(half))).Add(pt(over.AA.Abs()).Mul(pt(half * half / 2))).Hi
		top = min(top, over.V.Hi)
		switch {
		case !(top > best.Hi) || !(top > best.Lo):
		case top <= best.Lo+near || read >= boxCells:
			best.Hi = top
		default:
			todo = append(todo, cell{q.lo, half, q.arc}, cell{q.lo + half, half, q.arc})
		}
	}
	best.Hi = max(best.Hi, best.Lo)
	return best, measurement.FiniteValues(best.Lo, best.Hi)
}

// commonBox is the box of the common part of the two bars. scale is the frame's
// charge.
func commonBox(frame axes, radius iv, cut Cut, scale float64) (measurement.Box, bool) {
	var ends [2][3]float64
	bound := 0.0
	pt, x, y, z := intervaljet.Point, frame.X, frame.Y, frame.Z
	for k, axis := range [3][3]iv{{pt(x.X), pt(y.X), pt(z.X)}, {pt(x.Y), pt(y.Y), pt(z.Y)}, {pt(x.Z), pt(y.Z), pt(z.Z)}} {
		for side := range 2 {
			dir := axis
			if side == 0 {
				dir = [3]iv{axis[0].Neg(), axis[1].Neg(), axis[2].Neg()}
			}
			far, ok := reach(radius, cut, dir)
			if !ok {
				return measurement.Box{}, false
			}
			if side == 0 {
				far = far.Neg()
			}
			held, spread := state(far)
			ends[side][k], bound = held, max(bound, spread)
		}
	}
	// The coordinates are along the world's axes from the shaft's origin.
	place := func(p [3]float64) r3.Vec {
		return r3.NewVec(p[0], p[1], p[2]).Add(frame.Origin)
	}
	bound = intervaljet.Up(bound + scale)
	return measurement.Box{Min: place(ends[0]), Max: place(ends[1]), Exactness: measurement.ExactnessOf(bound), Bound: units.Millimeters(bound)}, true
}
