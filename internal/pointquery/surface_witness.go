package pointquery

import "github.com/lestrrat-3d/r3"

// witnessAxis returns the float vector from the nearest point of vb to the
// nearest point of va, found among the six corner-to-triangle and nine
// edge-to-edge float nearest pairs. Any axis is sound for the separating-axis
// test, so its rounding and degenerate cases only weaken the filter: a zero or
// nonfinite axis proves nothing.
func witnessAxis(va, vb *[3]r3.Vec) r3.Vec {
	best, bestD := r3.Vec{}, -1.0
	try := func(p, q r3.Vec) {
		d := p.Sub(q)
		if l := d.Dot(d); bestD < 0 || l < bestD {
			best, bestD = d, l
		}
	}
	for i := range 3 {
		try(va[i], nearestOnTriangle(va[i], vb))
		try(nearestOnTriangle(vb[i], va), vb[i])
	}
	for i := range 3 {
		for j := range 3 {
			try(nearestOnSegments(va[i], va[(i+1)%3], vb[j], vb[(j+1)%3]))
		}
	}
	return best
}

// nearestOnTriangle returns the float nearest point of the triangle t to p by
// its Voronoi regions (Ericson, Real-Time Collision Detection, 5.1.5).
func nearestOnTriangle(p r3.Vec, t *[3]r3.Vec) r3.Vec {
	a, b, c := t[0], t[1], t[2]
	ab, ac, ap := b.Sub(a), c.Sub(a), p.Sub(a)
	d1, d2 := ab.Dot(ap), ac.Dot(ap)
	if d1 <= 0 && d2 <= 0 {
		return a
	}
	bp := p.Sub(b)
	d3, d4 := ab.Dot(bp), ac.Dot(bp)
	if d3 >= 0 && d4 <= d3 {
		return b
	}
	vc := d1*d4 - d3*d2
	if vc <= 0 && d1 >= 0 && d3 <= 0 {
		return a.Add(ab.Scale(d1 / (d1 - d3)))
	}
	cp := p.Sub(c)
	d5, d6 := ab.Dot(cp), ac.Dot(cp)
	if d6 >= 0 && d5 <= d6 {
		return c
	}
	vb := d5*d2 - d1*d6
	if vb <= 0 && d2 >= 0 && d6 <= 0 {
		return a.Add(ac.Scale(d2 / (d2 - d6)))
	}
	va := d3*d6 - d5*d4
	if va <= 0 && d4-d3 >= 0 && d5-d6 >= 0 {
		return b.Add(c.Sub(b).Scale((d4 - d3) / ((d4 - d3) + (d5 - d6))))
	}
	denom := 1 / (va + vb + vc)
	return a.Add(ab.Scale(vb * denom)).Add(ac.Scale(vc * denom))
}

// nearestOnSegments returns float nearest points of the segments p1q1 and
// p2q2 (Ericson, Real-Time Collision Detection, 5.1.9).
func nearestOnSegments(p1, q1, p2, q2 r3.Vec) (r3.Vec, r3.Vec) {
	d1, d2, r := q1.Sub(p1), q2.Sub(p2), p1.Sub(p2)
	a, e, f := d1.Dot(d1), d2.Dot(d2), d2.Dot(r)
	clamp := func(x float64) float64 { return min(1, max(0, x)) }
	var s, t float64
	switch {
	case a == 0 && e == 0:
	case a == 0:
		t = clamp(f / e)
	default:
		c := d1.Dot(r)
		if e == 0 {
			s = clamp(-c / a)
			break
		}
		b := d1.Dot(d2)
		if denom := a*e - b*b; denom != 0 {
			s = clamp((b*f - c*e) / denom)
		}
		t = (b*s + f) / e
		if t < 0 {
			t, s = 0, clamp(-c/a)
		} else if t > 1 {
			t, s = 1, clamp((b-c)/a)
		}
	}
	return p1.Add(d1.Scale(s)), p2.Add(d2.Scale(t))
}
