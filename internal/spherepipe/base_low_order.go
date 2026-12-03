package spherepipe

import "github.com/lestrrat-3d/decad/internal/intervaljet"

// Lower-order bases for readings that use only part of makeBase's jets. Each
// repeats makeBaseJet's and evalBase's interval operations in the same order on
// the parts it keeps, so its values (and first partials, for the first-order
// base) and its ok equal the second-order path's bit for bit: a sign test or a
// mean-value enclosure that reads them decides exactly as it would on makeBase.

// pipeBase0 is a pipeBase's values alone.
type pipeBase0 struct {
	centre, a1, a2, bisector [3]intervaljet.Interval
}

// sqrtValue is the value of Jet.Sqrt with its ok: the root, strictly positive,
// and the two derivative factors' divisions.
func sqrtValue(x intervaljet.Interval) (intervaljet.Interval, bool) {
	s, ok := x.Sqrt()
	if !ok || !(s.Lo > 0) {
		return intervaljet.Interval{}, false
	}
	_, ok1 := intervaljet.Point(1).Div(s.Mul(intervaljet.Point(2)))
	_, ok2 := intervaljet.Point(-1).Div(s.Mul(s.Sq()).Mul(intervaljet.Point(4)))
	return s, ok1 && ok2
}

// dotValue is the value of JVec.Dot.
func dotValue(p, q [3]intervaljet.Interval) intervaljet.Interval {
	return p[0].Mul(q[0]).Add(p[1].Mul(q[1])).Add(p[2].Mul(q[2]))
}

// makeBase0 is makeBase's values over u ∈ U.
func (m Member) makeBase0(U intervaljet.Interval) (pipeBase0, bool) {
	one := intervaljet.Point(1)
	u2 := U.Mul(U)
	r, ok := one.Div(one.Add(u2))
	if !ok {
		return pipeBase0{}, false
	}
	co, si := one.Sub(u2).Mul(r), U.Mul(intervaljet.Point(2)).Mul(r)
	var v [3]intervaljet.Interval
	for i := range 3 {
		v[i] = co.Mul(m.e1[i]).Add(si.Mul(m.e2[i]))
	}
	var b pipeBase0
	var toC [3]intervaljet.Interval
	if m.kind == CylinderWall {
		var q [3]intervaljet.Interval
		for i := range 3 {
			q[i] = m.foot[i].Add(v[i].Mul(m.rcp))
		}
		h, ok := sqrtValue(m.rho1Sq.Sub(dotValue(q, q)))
		if !ok {
			return pipeBase0{}, false
		}
		for i := range 3 {
			toC[i] = q[i].Add(h.Mul(m.axis[i].Mul(intervaljet.Point(m.sigmaH))))
			b.a2[i] = v[i].Neg()
		}
	} else {
		for i := range 3 {
			toC[i] = m.axis[i].Mul(m.hc).Add(v[i].Mul(m.rhoC))
			if m.kind == SphereWall {
				b.a2[i] = m.axis[i].Mul(m.dist).Sub(toC[i]).Mul(m.invRho2)
				continue
			}
			b.a2[i] = m.axis[i].Neg()
		}
	}
	var mid [3]intervaljet.Interval
	for i := range 3 {
		b.centre[i] = m.centre[i].Add(toC[i])
		b.a1[i] = toC[i].Neg().Mul(m.invRho1)
		mid[i] = b.a1[i].Add(b.a2[i])
	}
	mn, ok := sqrtValue(dotValue(mid, mid))
	if !ok {
		return pipeBase0{}, false
	}
	rn, ok := one.Div(mn)
	if !ok {
		return pipeBase0{}, false
	}
	for i := range 3 {
		b.bisector[i] = mid[i].Mul(rn)
	}
	return b, true
}

// evalBase0 is evalBase's value of F over t ∈ T.
func (m Member) evalBase0(base pipeBase0, T intervaljet.Interval) ([3]intervaljet.Interval, bool) {
	var from, to [3]intervaljet.Interval
	var tau intervaljet.Interval
	switch {
	case T.Hi <= 0.5:
		from, to, tau = base.a1, base.bisector, T.Mul(intervaljet.Point(2))
	case T.Lo >= 0.5:
		from, to = base.bisector, base.a2
		tau = T.Mul(intervaljet.Point(2)).Sub(intervaljet.Point(1))
	default:
		return [3]intervaljet.Interval{}, false
	}
	rest := intervaljet.Point(1).Sub(tau)
	var w [3]intervaljet.Interval
	for i := range 3 {
		w[i] = from[i].Mul(rest).Add(to[i].Mul(tau))
	}
	n, ok := sqrtValue(dotValue(w, w))
	if !ok {
		return [3]intervaljet.Interval{}, false
	}
	rn, ok := intervaljet.Point(1).Div(n)
	if !ok {
		return [3]intervaljet.Interval{}, false
	}
	var f [3]intervaljet.Interval
	for i := range 3 {
		f[i] = base.centre[i].Add(w[i].Mul(rn).Mul(m.r))
	}
	return f, true
}

// uJet1 is uJet's first-order part.
func uJet1(U intervaljet.Interval) intervaljet.Jet1 {
	return intervaljet.Jet1{V: U, A: intervaljet.Point(1), B: intervaljet.Point(0)}
}

// makeBase1 is makeBase's values and first partials over u ∈ U: makeBase(U).first().
func (m Member) makeBase1(U intervaljet.Interval) (pipeBase1, bool) {
	u := uJet1(U)
	one := intervaljet.Jet1Const(intervaljet.Point(1))
	u2 := u.Mul(u)
	r, ok := one.Add(u2).Recip()
	if !ok {
		return pipeBase1{}, false
	}
	co, si := one.Sub(u2).Mul(r), u.Scale(intervaljet.Point(2)).Mul(r)
	var v intervaljet.JVec1
	for i := range 3 {
		v[i] = co.Scale(m.e1[i]).Add(si.Scale(m.e2[i]))
	}
	var b pipeBase1
	var toC intervaljet.JVec1
	if m.kind == CylinderWall {
		var q intervaljet.JVec1
		for i := range 3 {
			q[i] = intervaljet.Jet1Const(m.foot[i]).Add(v[i].Scale(m.rcp))
		}
		h, ok := intervaljet.Jet1Const(m.rho1Sq).Sub(q.Dot(q)).Sqrt()
		if !ok {
			return pipeBase1{}, false
		}
		for i := range 3 {
			toC[i] = q[i].Add(h.Scale(m.axis[i].Mul(intervaljet.Point(m.sigmaH))))
			b.a2[i] = v[i].Neg()
		}
	} else {
		for i := range 3 {
			toC[i] = intervaljet.Jet1Const(m.axis[i].Mul(m.hc)).Add(v[i].Scale(m.rhoC))
			if m.kind == SphereWall {
				b.a2[i] = intervaljet.Jet1Const(m.axis[i].Mul(m.dist)).Sub(toC[i]).Scale(m.invRho2)
				continue
			}
			b.a2[i] = intervaljet.Jet1Const(m.axis[i].Neg())
		}
	}
	for i := range 3 {
		b.centre[i] = intervaljet.Jet1Const(m.centre[i]).Add(toC[i])
		b.a1[i] = toC[i].Neg().Scale(m.invRho1)
	}
	mid := b.a1.Add(b.a2)
	mn, ok := mid.Dot(mid).Sqrt()
	if !ok {
		return pipeBase1{}, false
	}
	if b.bisector, ok = mid.Div(mn); !ok {
		return pipeBase1{}, false
	}
	return b, true
}
