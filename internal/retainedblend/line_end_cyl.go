package retainedblend

import (
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stitchflux"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file fillets a straight edge whose end meets a retained cylinder G with its material inside: a convex edge
// that runs away from G's circle, as a plate's edge ends on a boss's wall, or a concave edge that runs inside it, as
// the floor edge of a slot across a shaft's end does (agent-docs/modify-design.md Part E §4.1a). G's axis is normal to
// A and parallel to B, and A is square to B, all three exactly in the records. In the plane square to the axis a row
// at the signed distance u from the axis, measured into A, ends on G at sqrt(R² − u²) from the axis along the edge, on
// the side V lies on. lineEnd.g is G's tangent plane at V: it gives the exact directions in which A's and B's chains
// leave V.

// lineCyl is an edge end on a retained cylinder.
type lineCyl struct {
	// arc holds G's circle in A's plane, in the form the cap of an arc end reads (capFacets), at end index 0.
	arc arcRim
	// into is the unit direction from the edge into A, u0 the edge's own distance from the axis along it.
	into r3.Vec
	u0   float64
	// normal bounds the angle of G's true normal from its tag's.
	normal float64
	// concave is a concave edge, which runs from V into G's circle: its rows end short of G's tangent plane at V, not
	// past it, and A's strip holds the circle's segment beyond its chord instead of losing it.
	concave bool
}

func (c *lineCyl) radius() float64 { return c.arc.cyl[0].rG }

// height is sqrt(R² − u²), the distance along the edge from the axis to G in the row at u.
func (c *lineCyl) height(u float64) float64 {
	r := c.radius()
	return math.Sqrt(math.Max(0, (r-math.Abs(u))*(r+math.Abs(u))))
}

// off bounds the rounding of a distance u from the axis, which is read from points at the size of the coordinates.
func (c *lineCyl) off() float64 { return 64 * ulp * c.arc.cyl[0].sFar }

// low is a lower bound of height at every distance within off of u.
func (c *lineCyl) low(u float64) float64 {
	return c.height(proofbound.AbsSumUpper(u, c.off())) * (1 - 8*ulp)
}

// sine is the lower bound of |n·d| on G over the rows from u0 to u0 + reach: |u| is largest at an end of them.
func (c *lineCyl) sine(reach float64) float64 {
	return min(c.low(c.u0), c.low(c.u0+reach))/c.radius() - c.normal - 64*ulp
}

// rounding is the bound on the rounding of a row's end on G, whose sine is at least m.
func (c *lineCyl) rounding(m float64) float64 { return c.off() / m * (1 + 4*ulp) }

// row is the point of G on the line through p along the unit direction d. Of the line's two meetings with G it takes
// the one whose normal has the sign of toward, the sign of n·d at V.
func (c *lineCyl) row(p, d r3.Vec, toward float64) r3.Vec {
	q := p.Sub(c.arc.center)
	return p.Add(d.Scale(math.Copysign(c.height(q.Dot(c.into)), toward) - q.Dot(d)))
}

// onCylinder reports whether either end of the edge meets a cylinder.
func (l line) onCylinder() bool { return l.ends[0].cyl != nil || l.ends[1].cyl != nil }

// ratZero reports whether the sum of the products x·y over the pairs is exactly zero.
func ratZero(pairs ...[2]*big.Rat) bool {
	sum := new(big.Rat)
	for _, p := range pairs {
		sum.Add(sum, new(big.Rat).Mul(p[0], p[1]))
	}
	return sum.Sign() == 0
}

// squareTo reports, in rationals on the held values, whether p and q are exactly perpendicular.
func squareTo(p, q r3.Vec) bool {
	a, okA := stitchflux.RatVecOf(p)
	b, okB := stitchflux.RatVecOf(q)
	return okA && okB && ratZero([2]*big.Rat{a[0], b[0]}, [2]*big.Rat{a[1], b[1]}, [2]*big.Rat{a[2], b[2]})
}

// alongExactly reports, in rationals on the held values, whether p and q are exactly parallel.
func alongExactly(p, q r3.Vec) bool {
	a, okA := stitchflux.RatVecOf(p)
	b, okB := stitchflux.RatVecOf(q)
	if !okA || !okB {
		return false
	}
	for k := range 3 {
		i, j := (k+1)%3, (k+2)%3
		if !ratZero([2]*big.Rat{a[i], b[j]}, [2]*big.Rat{new(big.Rat).Neg(a[j]), b[i]}) {
			return false
		}
	}
	return true
}

// readCylinder completes end, whose vertex and face are read, as a meeting with a retained cylinder. Where the
// cylinder is normal to the edge's second face it exchanges the two, so A is always the face normal to the axis.
func (l *line) readCylinder(end lineEnd, fp facetedrecord.Payload) (lineEnd, error) {
	f := end.face
	cyl, ok := f.Surface.(surfacegeom.Cylinder)
	if !ok || !f.RetainedTag || f.TagDeparture != 0 || !tagIsRecord(f) || (f.HasAxialDelta && f.AxialDelta != 0) ||
		f.Reversed || l.charge != 0 {
		return lineEnd{}, errEndNotRetained()
	}
	radius, err := cyl.Radius.In(units.Millimeter)
	if err != nil || !(radius > 0) || math.IsInf(radius, 0) {
		return lineEnd{}, errEndNotRetained()
	}
	if alongExactly(cyl.Axis, l.b.n) && l.ends[0].cyl == nil {
		l.faceA, l.faceB, l.a, l.b = l.faceB, l.faceA, l.b, l.a
	}
	if !alongExactly(cyl.Axis, l.a.n) || !squareTo(l.a.n, l.b.n) {
		return lineEnd{}, fmt.Errorf("%w: an edge end meets a cylinder that is not square to one of its faces and parallel to the other",
			decaderr.ErrUnsupported)
	}
	held := fp.Verts[end.v]
	center := cyl.Origin.Sub(l.a.n.Scale(l.a.offset(cyl.Origin)))
	onEdge, ok := intersect3(l.a, l.b, plane{n: l.d, o: held})
	if !ok {
		return lineEnd{}, errEndNotRetained()
	}
	// The way into A from the edge is against B's normal on a convex edge and along it on a concave one, and the
	// blend's rows lie below A's plane on the first and above it on the second (arcRim.side).
	c := &lineCyl{into: l.b.n.Scale(-1), normal: f.NormalBound}
	side := -1.0
	if !l.edgeConvex {
		c.into, c.concave, side = l.b.n, true, 1
	}
	c.arc.rim = rim{center: center, n: l.a.n, u: c.into, w: l.a.n.Cross(c.into), side: side, scale: l.scale}
	c.arc.cyl[0] = &cylEnd{face: f, c: center, axis: l.a.n, rG: radius, boss: true,
		sFar: farScale(l.scale, center, cyl.Origin, radius, radius, 0)}
	c.u0 = onEdge.Sub(center).Dot(c.into)
	m := c.sine(0)
	if shallow(m) {
		return lineEnd{}, fmt.Errorf("%w: an edge end meets its end face at a grazing angle", decaderr.ErrUnsupported)
	}
	// The side of the axis V lies on is read from the held corner, which must lie past its bound.
	reach := fp.VertexBound[end.v] + l.slack() + c.rounding(m)
	toward := held.Sub(center).Dot(l.d)
	if !(math.Abs(toward) > reach) {
		return lineEnd{}, fmt.Errorf("%w: an edge end meets its end face at a grazing angle", decaderr.ErrUnsupported)
	}
	end.exact = c.row(onEdge, l.d, toward)
	if !(end.exact.Sub(held).Len() <= reach) {
		return lineEnd{}, fmt.Errorf("%w: an edge end is not where its three tags meet", decaderr.ErrUnsupported)
	}
	n, ok := end.exact.Sub(center).Normalize()
	if !ok {
		return lineEnd{}, errEndNotRetained()
	}
	end.g, end.cyl = plane{n: n, o: end.exact}, c
	c.arc.ends[0] = end
	return end, nil
}

// rowsEnd is the point where the row through p along d ends at this end of the edge.
func (e lineEnd) rowsEnd(p, d r3.Vec) r3.Vec {
	if e.cyl == nil {
		return setbackPoint(p, d, e.g)
	}
	return e.cyl.row(p, d, d.Dot(e.g.n))
}

// cylinderStep is the largest angle between neighbouring rows of a fillet of radius r that ends on c. A row's end
// runs along γ = q + s·d on G with |q'| = |q”| = r. n·γ' = 0 gives |s'| ≤ r/m, and the distance from the axis, whose
// second derivative has norm 1/R, gives |s”| ≤ (r + r²(1 + 1/m)²/R)/m. The chord over Δφ lies within K·Δφ²/8 of
// the curve, K = r + |s”|.
func (c *lineCyl) cylinderStep(tau, r float64) (float64, error) {
	m := c.sine(r)
	if shallow(m) {
		return 0, fmt.Errorf("%w: the blend meets an end face at a grazing angle", decaderr.ErrUnsupported)
	}
	// The factor covers the rounding of k, whose terms are all positive.
	k := (r + (r+r*r*(1+1/m)*(1+1/m)/c.radius())/m) * (1 + 16*ulp)
	return min(rowStep(tau, r, m), math.Sqrt(8*tau/k)) * (1 - 16*ulp), nil
}

// chainAlong cuts chain, the vertices of A's boundary that leave V along G's circle, three eighths of a turn, over
// which the arc length from V orders its vertices.
func (c *lineCyl) chainAlong(w *work, chain []int, margin float64) ([]int, error) {
	a, e := c.arc, c.arc.cyl[0]
	if len(chain) == 0 {
		return nil, fmt.Errorf("%w: a face leaves an edge end along no run of its end face", decaderr.ErrUnsupported)
	}
	if err := a.readCylChain(w, 0, chain[:1], margin); err != nil {
		return nil, err
	}
	last := 0.0
	for k, v := range chain {
		s := a.alongG(0, w.verts[v])
		if !(s > last) || s > 0.75*math.Pi*e.rG {
			chain = chain[:k]
			break
		}
		last = s
	}
	if len(chain) == 0 {
		return nil, fmt.Errorf("%w: an end face's first edge beside the corner spans too much of it", decaderr.ErrUnsupported)
	}
	return chain, nil
}

// cap adds to G the region the fillet uncovers, between the rows' ends and the two chains leaving V, and splits the
// held facets of G where the setback points fall on their edges (capFacets). remB lists the generator's vertices
// the second face loses, from V outward.
func (c *lineCyl) cap(w *work, g faceLoops, runA, runB edgeRun, end int, remA, remB, rows []int) error {
	v, pB := c.arc.ends[0].v, rows[len(rows)-1]
	dir, exact := runB.dir[end], c.arc.ends[0].exact
	seq := append([]int{v}, runB.chain[end]...)
	at := len(remB)
	tp := tau(w.verts[pB], exact, dir)
	bad := fmt.Errorf("%w: a setback point falls on a vertex of its face's boundary", decaderr.ErrUnsupported)
	if at+1 >= len(seq) || !(tau(w.verts[seq[at]], exact, dir) < tp) || !(tp < tau(w.verts[seq[at+1]], exact, dir)) {
		return bad
	}
	hits := w.chainFacets(g, seq[at], seq[at+1])
	if len(hits) != 1 {
		return fmt.Errorf("%w: an edge of the end face does not border one facet", decaderr.ErrUnsupported)
	}
	if err := c.arc.splitChainEdge(w, g, hits[0], &splitEdge{u: seq[at], v: seq[at+1], pts: []int{pB}}, c.arc.slack()); err != nil {
		return err
	}
	from := len(w.removed)
	back := slices.Clone(remB)
	slices.Reverse(back)
	if err := c.arc.capFacets(w, 0, g, runA.chain[end], remA, rows, back); err != nil {
		return err
	}
	if slices.Contains(w.removed[from:], hits[0]) {
		return fmt.Errorf("%w: one facet of the end face borders both faces beside the edge", decaderr.ErrUnsupported)
	}
	return nil
}

// areas are the corrections a cylinder end makes to the exact areas lineAreasExact reads at G's tangent plane, for a
// fillet of radius r. On a concave edge less and more change sign (lineCyl.concave). less is what A loses short of the polygon through V, the segment of G's disk beyond the chord
// from V to A's setback point; more is what the rows gain past the tangent plane, on the blend face; and gain is the
// cap on G. charge covers the quadrature and the rounding of all three.
//
// With u(α) = u0 + r(1 − sin α), y(u) = sqrt(R² − u²) and the depth r(1 − cos α) of the row at α:
// more = r·∫ (y0 − (u0/y0)(u − u0) − y(u)) dα, whose integrand falls monotonically to 0, since y is concave; and
// gain = ∫ r(1 − cos α)·R/y(u)·r·cos α dα. There (1 − cos α)cos α is at most 1/4 and varies by 1/2, and 1/y is
// monotone on either side of u = 0.
func (c *lineCyl) areas(r float64) (less, more, gain, charge float64) {
	rG, y0, y1 := c.radius(), c.height(c.u0), c.height(c.u0+r)
	delta := math.Asin((c.u0+r)/rG) - math.Asin(c.u0/rG)
	less = rG * rG / 2 * (delta - math.Sin(delta))
	u := func(a float64) float64 { return c.u0 + r*(1-math.Sin(a)) }
	more, c0 := bracketIntegral([]func(float64) float64{func(a float64) float64 {
		x := u(a)
		return r * (y0 - c.u0/y0*(x-c.u0) - c.height(x))
	}}, 0, math.Pi/2, bracketSteps)
	k := 1 / min(c.low(c.u0), c.low(c.u0+r))
	turn := math.Abs(1/y1 - 1/y0)
	if c.u0 < 0 && c.u0+r > 0 {
		turn = math.Abs(1/y0-1/rG) + math.Abs(1/y1-1/rG)
	}
	size := rG * r * r
	gain, c1 := bracketIntegralTV([]tvTerm{{
		f:   func(a float64) float64 { return size * (1 - math.Cos(a)) * math.Cos(a) / c.height(u(a)) },
		tv:  proofbound.ProductUpper(size, proofbound.AbsSumUpper(k/2, turn/4)),
		max: proofbound.ProductUpper(size, k/4),
	}}, 0, math.Pi/2, bracketSteps)
	// Every reading of y divides the rounding of u, within 16 ulp of the scale, by the sine y/R at most.
	far := c.arc.cyl[0].sFar
	round := proofbound.ProductUpper(256*ulp*far*(far+r), proofbound.ProductUpper(rG*k, 1+rG*k))
	return less, more, gain, proofbound.AbsSumUpper(c0, c1, round, proofbound.ProductUpper(round, r*k*(1+rG*k)))
}

// lineAreasCyl is lineAreas for an edge with an end on a cylinder.
func (w *work) lineAreasCyl(l line, spec blendSpec, convex bool, center, baseA, baseB r3.Vec, rows [2][]int,
	gains [2]bool) (float64, float64) {
	removed, blend := w.lineAreasExact(l, spec, convex, center, baseA, baseB, rows,
		[2]bool{l.ends[0].cyl != nil, l.ends[1].cyl != nil}, gains)
	for _, end := range l.ends {
		if end.cyl == nil {
			continue
		}
		less, more, gain, charge := end.cyl.areas(spec.r)
		if end.cyl.concave {
			less, more = -less, -more
		}
		removed -= less + gain
		blend += more
		w.capTrue = proofbound.AbsSumUpper(w.capTrue, gain, charge)
		w.quadArea = proofbound.AbsSumUpper(w.quadArea, charge)
	}
	return removed, blend
}
