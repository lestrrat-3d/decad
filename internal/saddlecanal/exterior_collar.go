package saddlecanal

import (
	"context"
	"fmt"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// ExteriorCollar is an untrimmed rolling-ball surface in the chart described
// in modify-design Part E §4.10a. The capsule is on the XZ plane and both
// walls have their positive Y normal at the join.
type ExteriorCollar struct {
	WallOrigins                 [2]r3.Vec
	WallRadii                   [2]float64
	SpineStart, SpineEnd        r3.Vec
	CapsuleRadius, FilletRadius float64
}

// ExteriorCollarProof encloses the sampled nominal surface. Its chord and
// station terms can be summed to bound the surface against the held triangles.
// It applies before any trims or connections to the source walls.
type ExteriorCollarProof struct {
	Chord, Station, AreaUpper float64
}

// ExteriorCollarGrid provides the stations of the two lines and two semicircles
// in directed capsule order. Each span lists its normalized parameters from 0
// to 1, inclusive. Adjacent spans share their common endpoints. Rows divides
// the transverse arc parameter into equal steps. Held supplies the flat
// station index, omitting repeated span ends, and the transverse index.
type ExteriorCollarGrid struct {
	Spans [4][]float64
	Rows  int
	Held  func(int, int) r3.Vec
}

const maxExteriorDivisions = 256
const maxExteriorCellSplit = 16

func (g ExteriorCollarGrid) valid() bool {
	if g.Rows < 1 || g.Rows > maxExteriorDivisions || g.Held == nil {
		return false
	}
	for _, span := range g.Spans {
		if len(span) < 2 || len(span) > maxExteriorDivisions+1 || span[0] != 0 || span[len(span)-1] != 1 {
			return false
		}
		for i := 1; i < len(span); i++ {
			if !(span[i] > span[i-1]) {
				return false
			}
		}
	}
	return true
}

func (g ExteriorCollarGrid) stationCount() int {
	return len(g.Spans[0]) + len(g.Spans[1]) + len(g.Spans[2]) + len(g.Spans[3]) - 4
}

// ProveExteriorCollar checks both lines and both semicircles in directed
// capsule order. The stations start on the right of the spine at SpineStart.
func ProveExteriorCollar(ctx context.Context, collar ExteriorCollar, grid ExteriorCollarGrid,
) (ExteriorCollarProof, error) {
	if !grid.valid() || !collar.admitted() {
		return ExteriorCollarProof{}, fmt.Errorf("%w: invalid exterior collar chart or station grid", decaderr.ErrUnsupported)
	}
	var result ExteriorCollarProof
	sign, base := 0, 0
	for part, span := range grid.Spans {
		for u := range len(span) - 1 {
			if err := ctx.Err(); err != nil {
				return ExteriorCollarProof{}, err
			}
			u0, u1 := proofarith.FloatRat(span[u]), proofarith.FloatRat(span[u+1])
			var sections [2 * maxExteriorCellSplit]exteriorLongitudinal
			for v := range grid.Rows {
				var cell canalCell
				ok := false
				for split := 1; split <= maxExteriorCellSplit; split *= 2 {
					cell, ok = collar.cell(part, u0, u1, v, grid.Rows, split, &sections)
					if ok {
						break
					}
				}
				if !ok || sign != 0 && sign != cell.sign {
					return ExteriorCollarProof{}, fmt.Errorf("%w: unproved pipe cell %d/%d/%d", decaderr.ErrUnsupported, part, u, v)
				}
				sign = cell.sign
				result.Chord = max(result.Chord, cell.chord)
				result.AreaUpper = intervaljet.Up(result.AreaUpper + cell.area)
			}
			index := base + u
			station := collar.prepareExterior(part, u0, u0)
			for v := 0; v <= grid.Rows; v++ {
				v0 := big.NewRat(int64(v), int64(grid.Rows))
				point, _, _, ok := collar.evalPreparedExterior(&station, v0, v0, -1)
				if !ok {
					return ExteriorCollarProof{}, fmt.Errorf("%w: unproved pipe station %d/%d", decaderr.ErrUnsupported, index, v)
				}
				p := grid.Held(index, v)
				var d intervaljet.Interval
				for i, x := range [3]float64{p.X, p.Y, p.Z} {
					d = d.Add(point[i].V.Sub(intervaljet.Point(x)).Sq())
				}
				mag, ok := d.Sqrt()
				if !ok || !mag.FiniteOrdered() {
					return ExteriorCollarProof{}, fmt.Errorf("%w: non-finite sample at %d/%d", decaderr.ErrUnsupported, index, v)
				}
				result.Station = max(result.Station, mag.Hi)
			}
		}
		base += len(span) - 1
	}
	if proofbound.IsNonFinite(result.Chord) || proofbound.IsNonFinite(result.AreaUpper) {
		return ExteriorCollarProof{}, fmt.Errorf("%w: exterior collar bounds are not finite", decaderr.ErrUnsupported)
	}
	return result, nil
}

func (s ExteriorCollar) admitted() bool {
	values := []float64{s.WallOrigins[0].X, s.WallOrigins[0].Y,
		s.WallOrigins[1].X, s.WallOrigins[1].Y, s.WallRadii[0], s.WallRadii[1],
		s.SpineStart.X, s.SpineStart.Z, s.SpineEnd.X, s.SpineEnd.Z, s.CapsuleRadius, s.FilletRadius}
	if slices.ContainsFunc(values, proofbound.IsNonFinite) {
		return false
	}
	if s.WallOrigins[0].X != s.WallOrigins[1].X || s.SpineStart == s.SpineEnd ||
		s.SpineStart.Y != 0 || s.SpineEnd.Y != 0 ||
		min(s.WallRadii[0], s.WallRadii[1], s.CapsuleRadius, s.FilletRadius) <= 0 {
		return false
	}
	high := func(i int) *big.Rat {
		return new(big.Rat).Add(proofarith.FloatRat(s.WallOrigins[i].Y), proofarith.FloatRat(s.WallRadii[i]))
	}
	return high(0).Cmp(high(1)) == 0
}

type canalCell struct {
	sign        int
	chord, area float64
}

func (s ExteriorCollar) cell(part int, u0, u1 *big.Rat, v, nv, split int,
	sections *[2 * maxExteriorCellSplit]exteriorLongitudinal,
) (canalCell, bool) {
	var cell canalCell
	var aa, ab, bb, area float64
	var da [3]intervaljet.Interval
	var seam bool
	step := new(big.Rat).Sub(u1, u0)
	step.Quo(step, big.NewRat(int64(split), 1))
	left := new(big.Rat).Set(u0)
	for i := range split {
		right := new(big.Rat).Add(left, step)
		// Split sizes are powers of two, so each interval has its own slot.
		section := &sections[split+i]
		if !section.valid {
			*section = s.prepareExterior(part, left, right)
		}
		for j := range split {
			bottom, top := int64(v*split+j), int64(v*split+j+1)
			f, n, branch, ok := s.evalPreparedExterior(section,
				big.NewRat(bottom, int64(nv*split)), big.NewRat(top, int64(nv*split)), -1)
			if !ok || !s.embedded(f) {
				return canalCell{}, false
			}
			var a, b, out [3]intervaljet.Interval
			var maa, mab, mbb intervaljet.Interval
			for k := range 3 {
				a[k], b[k], out[k] = f[k].A, f[k].B, n[k].V
				maa, mab, mbb = maa.Add(f[k].AA.Sq()), mab.Add(f[k].AB.Sq()), mbb.Add(f[k].BB.Sq())
				if i == 0 && j == 0 {
					da[k] = a[k]
				} else {
					da[k] = da[k].Hull(a[k])
				}
			}
			daa, oka := maa.Sqrt()
			dab, okb := mab.Sqrt()
			dbb, okc := mbb.Sqrt()
			if !oka || !okb || !okc {
				return canalCell{}, false
			}
			aa, ab, bb = max(aa, daa.Hi), max(ab, dab.Hi), max(bb, dbb.Hi)
			seam = seam || branch
			cross := intervaljet.Cross3V(a, b)
			jac := intervaljet.Dot3V(cross, out)
			sign := 0
			if jac.Lo > 0 {
				sign = 1
			}
			if jac.Hi < 0 {
				sign = -1
			}
			if sign == 0 || cell.sign != 0 && cell.sign != sign {
				return canalCell{}, false
			}
			cell.sign = sign
			density, ok := cross[0].Sq().Add(cross[1].Sq()).Add(cross[2].Sq()).Sqrt()
			if !ok {
				return canalCell{}, false
			}
			area = max(area, density.Hi)
		}
		left = right
	}
	du := proofbound.RatFloatUp(new(big.Rat).Sub(u1, u0))
	dv := proofbound.DivUpper(1, float64(nv))
	termA := proofbound.ProductUpper(aa, proofbound.DivUpper(proofbound.ProductUpper(du, du), 8))
	if seam {
		span := proofbound.AbsSumUpper(da[0].Width(), da[1].Width(), da[2].Width())
		termA = proofbound.ProductUpper(span, proofbound.DivUpper(du, 4))
	}
	mixed := proofbound.ProductUpper(ab, proofbound.DivUpper(proofbound.ProductUpper(du, dv), 4))
	termB := proofbound.ProductUpper(bb, proofbound.DivUpper(proofbound.ProductUpper(dv, dv), 8))
	cell.chord = proofbound.AbsSumUpper(termA, mixed, termB)
	cell.area = proofbound.ProductUpper(area, proofbound.ProductUpper(du, dv))
	return cell, true
}

// exteriorLongitudinal holds the capsule chart for one longitudinal interval.
// The spine point and arm support normal are independent of the row parameter.
type exteriorLongitudinal struct {
	point, normal intervaljet.JVec
	valid         bool
}

func (s ExteriorCollar) prepareExterior(part int, u0, u1 *big.Rat) exteriorLongitudinal {
	zero, one := canalConst(0), canalConst(1)
	u := zero
	u.V, u.A = canalRatRange(u0, u1), one.V
	near := intervaljet.JVec{canalConst(s.SpineStart.X), zero, canalConst(s.SpineStart.Z)}
	far := intervaljet.JVec{canalConst(s.SpineEnd.X), zero, canalConst(s.SpineEnd.Z)}
	axis := far.Add(near.Mul(canalConst(-1)))
	unit, ok := canalUnit(axis)
	if !ok {
		return exteriorLongitudinal{}
	}
	side := intervaljet.JVec{unit[2].Neg(), zero, unit[0]}
	var p, nB intervaljet.JVec
	switch part {
	case 0:
		p, nB = near.Add(axis.Mul(u)), side.Mul(canalConst(-1))
	case 2:
		p, nB = far.Add(axis.Mul(u.Neg())), side
	default:
		sin, cos, ok := canalTrig(u0, u1)
		if !ok {
			return exteriorLongitudinal{}
		}
		p, nB = far, unit.Mul(sin).Add(side.Mul(cos.Neg()))
		if part == 3 {
			p, nB = near, nB.Mul(canalConst(-1))
		}
	}
	return exteriorLongitudinal{p, nB, true}
}

func (s ExteriorCollar) evalExterior(part int, u0, u1, v0, v1 *big.Rat, foot int) (
	intervaljet.JVec, intervaljet.JVec, bool, bool,
) {
	section := s.prepareExterior(part, u0, u1)
	return s.evalPreparedExterior(&section, v0, v1, foot)
}

// A separately evaluated foot uses the exact known unit support normal.
// Normalizing it again widens the longitudinal chord proof through dependent
// interval terms. Full pipe cells need normalization and both derivatives.
func (s ExteriorCollar) evalPreparedExterior(section *exteriorLongitudinal, v0, v1 *big.Rat, foot int) (
	intervaljet.JVec, intervaljet.JVec, bool, bool,
) {
	if !section.valid {
		return intervaljet.JVec{}, intervaljet.JVec{}, false, false
	}
	p, nB := section.point, section.normal
	zero, one := canalConst(0), canalConst(1)
	t := zero
	t.V, t.B = canalRatRange(v0, v1), one.V
	r := canalConst(s.FilletRadius)
	var footB intervaljet.JVec
	if foot == 1 {
		footB = p.Add(nB.Mul(canalConst(s.CapsuleRadius)))
	}
	p = p.Add(nB.Mul(canalConst(s.CapsuleRadius).Add(r)))
	var result, normal intervaljet.JVec
	seen := false
	join := s.WallOrigins[0].X
	seam := p[0].V.Lo <= join && p[0].V.Hi >= join
	for k, o := range s.WallOrigins {
		if k == 0 && p[0].V.Lo > join || k == 1 && p[0].V.Hi < join {
			continue
		}
		R := canalConst(s.WallRadii[k]).Add(r)
		x, ok := p[0].Sub(canalConst(o.X)).Div(R)
		if !ok {
			return intervaljet.JVec{}, intervaljet.JVec{}, false, false
		}
		y, ok := one.Sub(x.Mul(x)).Sqrt()
		if !ok {
			return intervaljet.JVec{}, intervaljet.JVec{}, false, false
		}
		nA := intervaljet.JVec{x, y, zero}
		center := intervaljet.JVec{p[0], canalConst(o.Y).Add(R.Mul(y)), p[2]}
		var f, n intervaljet.JVec
		switch foot {
		case 0:
			radius := canalConst(s.WallRadii[k])
			f = intervaljet.JVec{canalConst(o.X).Add(radius.Mul(x)), canalConst(o.Y).Add(radius.Mul(y)), p[2]}
			n = nA
		case 1:
			f, n = intervaljet.JVec{footB[0], center[1], footB[2]}, nB
		default:
			n, ok = canalUnit(nA.Mul(one.Sub(t)).Add(nB.Mul(t)))
			if !ok {
				return intervaljet.JVec{}, intervaljet.JVec{}, false, false
			}
			f = center.Add(n.Mul(r.Neg()))
		}
		if !seen {
			result, normal, seen = f, n, true
			continue
		}
		for i := range f {
			a, b := result[i], f[i]
			result[i] = intervaljet.Jet{V: a.V.Hull(b.V), A: a.A.Hull(b.A), B: a.B.Hull(b.B),
				AA: a.AA.Hull(b.AA), AB: a.AB.Hull(b.AB), BB: a.BB.Hull(b.BB)}
			normal[i].V = normal[i].V.Hull(n[i].V)
		}
	}
	return result, normal, seam, seen
}

func canalConst(x float64) intervaljet.Jet { return intervaljet.JetConst(intervaljet.Point(x)) }

func canalRatRange(a, b *big.Rat) intervaljet.Interval {
	return intervaljet.Interval{Lo: proofbound.RatFloatDown(a), Hi: proofbound.RatFloatUp(b)}
}

func canalUnit(a intervaljet.JVec) (intervaljet.JVec, bool) {
	sq := a.Dot(a)
	sq.V = a[0].V.Sq().Add(a[1].V.Sq()).Add(a[2].V.Sq())
	n, ok := sq.Sqrt()
	if !ok {
		return intervaljet.JVec{}, false
	}
	return a.Div(n)
}

func canalTrig(u0, u1 *big.Rat) (intervaljet.Jet, intervaljet.Jet, bool) {
	lo := new(big.Rat).Mul(u0, proofbound.PiLower)
	hi := new(big.Rat).Mul(u1, proofbound.PiUpper)
	mid := new(big.Rat).Quo(new(big.Rat).Add(lo, hi), big.NewRat(2, 1))
	w := new(big.Rat).Sub(hi, mid)
	s, c, ok := proofbound.RadSinCosInterval(mid)
	if !ok {
		return intervaljet.Jet{}, intervaljet.Jet{}, false
	}
	widen := func(t proofbound.RatInterval) intervaljet.Interval {
		return canalRatRange(new(big.Rat).Sub(t.Lo, w), new(big.Rat).Add(t.Hi, w))
	}
	sn, cs := widen(s), widen(c)
	p := canalRatRange(proofbound.PiLower, proofbound.PiUpper)
	p2 := p.Sq()
	return intervaljet.Jet{V: sn, A: p.Mul(cs), AA: p2.Mul(sn).Neg()},
		intervaljet.Jet{V: cs, A: p.Mul(sn).Neg(), AA: p2.Mul(cs).Neg()}, true
}

func (s ExteriorCollar) embedded(f intervaljet.JVec) bool {
	zero := canalConst(0)
	near := intervaljet.JVec{canalConst(s.SpineStart.X), zero, canalConst(s.SpineStart.Z)}
	far := intervaljet.JVec{canalConst(s.SpineEnd.X), zero, canalConst(s.SpineEnd.Z)}
	axis := far.Add(near.Mul(canalConst(-1)))
	length, ok := axis.Dot(axis).Sqrt()
	if !ok {
		return false
	}
	unit, ok := axis.Div(length)
	if !ok {
		return false
	}
	side := intervaljet.JVec{unit[2].Neg(), zero, unit[0]}
	q := intervaljet.JVec{f[0], zero, f[2]}.Add(near.Mul(canalConst(-1)))
	h := q.Dot(unit)
	center := near.Add(axis.Mul(canalConst(.5)))
	x, z := f[0].Sub(center[0]), f[2].Sub(center[2])
	phiU := x.V.Mul(z.A).Sub(z.V.Mul(x.A))
	phiV := x.V.Mul(z.B).Sub(z.V.Mul(x.B))
	if phiU.Lo <= 0 {
		return false
	}
	var distance []intervaljet.Jet
	if h.V.Lo <= 0 {
		d, ok := q.Dot(q).Sqrt()
		if !ok {
			return false
		}
		distance = append(distance, d)
	}
	if h.V.Hi >= length.V.Lo {
		qf := q.Add(axis.Mul(canalConst(-1)))
		d, ok := qf.Dot(qf).Sqrt()
		if !ok {
			return false
		}
		distance = append(distance, d)
	}
	if h.V.Hi >= 0 && h.V.Lo <= length.V.Hi {
		d := q.Dot(side)
		switch {
		case d.V.Lo > 0:
			distance = append(distance, d)
		case d.V.Hi < 0:
			distance = append(distance, d.Neg())
		default:
			return false
		}
	}
	for k, c := range s.WallOrigins {
		join := s.WallOrigins[0].X
		if k == 0 && f[0].V.Lo > join || k == 1 && f[0].V.Hi < join {
			continue
		}
		dx := f[0].Sub(canalConst(c.X))
		base, ok := canalConst(s.WallRadii[k]).Mul(canalConst(s.WallRadii[k])).Sub(dx.Mul(dx)).Sqrt()
		if !ok {
			return false
		}
		for _, d := range distance {
			g := f[1].Sub(base).Sub(d)
			if phiU.Mul(g.B).Sub(phiV.Mul(g.A)).Lo <= 0 {
				return false
			}
		}
	}
	return true
}
