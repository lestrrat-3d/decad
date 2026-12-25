// Package equalbars meshes the union and the common part of two round bars of one radius whose axes meet. Their walls
// cross in two plane curves, and bars chorded at the same places cross exactly there (agent-docs/equal-bars-design.md).
package equalbars

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

const (
	// rigid is how far the axes a bar holds may be from unit length and from right angles.
	rigid = 0x1p-48
	// slop covers the float rounding of a bound's own terms, all of one sign, and what rigid leaves of lengths and areas.
	slop = 1 + 0x1p-36
	// stationsMin and stationsMax limit the chords of half a circle. The least number keeps the bounds small beside a
	// thin bar, whose length sets the chord height.
	stationsMin, stationsMax = 200, 4096
)

// bar is one operand: the points c + α·u + β·v + s·d with α² + β² at most r² and s in level.
type bar struct {
	c, u, v, d proof.DyV3
	r          float64
	level      [2]float64
}

// barOf reads a plain round bar out of its record.
func barOf(p prismrecord.Payload) (bar, bool) {
	if p.SurfaceResult || p.SectionDelta != 0 || p.Z0Delta != 0 || p.Z1Delta != 0 || p.Carriers != nil || p.ExactCarriers != nil ||
		p.Rounded != nil || len(p.Profile.Holes) != 0 || len(p.Profile.Outer.Segments) != 1 || !(p.Z1 > p.Z0) {
		return bar{}, false
	}
	circle, ok := p.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok || circle.TStart != 0 || circle.TEnd != 1 || circle.Radius.Unit() != units.Millimeter {
		return bar{}, false
	}
	b := bar{r: circle.Radius.Base(), level: [2]float64{p.Z0, p.Z1}}
	basis := p.Xform.Basis()
	for _, v := range []r3.Vec{p.Frame.Origin(), p.Frame.U(), p.Frame.V(), p.Frame.N(), p.Xform.Translation(), basis.EX, basis.EY, basis.EZ,
		{X: circle.Center.U, Y: circle.Center.V, Z: b.r}, {X: p.Z0, Y: p.Z1}} {
		if !proofbound.FiniteVec(v) {
			return bar{}, false
		}
	}
	turned := func(axis r3.Vec) proof.DyV3 {
		return proof.DvSub(proof.DvTransform(p.Xform, proof.DyVec(axis)), proof.DyVec(p.Xform.Translation()))
	}
	b.u, b.v, b.d = turned(p.Frame.U()), turned(p.Frame.V()), turned(p.Frame.N())
	b.c = proof.DvAdd(proof.DvTransform(p.Xform, proof.DyVec(p.Frame.Origin())),
		proof.DvAdd(proof.DvScale(b.u, proof.DyOfFinite(circle.Center.U)), proof.DvScale(b.v, proof.DyOfFinite(circle.Center.V))))
	near := proof.DyOfFinite(rigid)
	for i, x := range []proof.DyV3{b.u, b.v, b.d} {
		for j, y := range []proof.DyV3{b.u, b.v, b.d} {
			dot := proof.DvDot(x, y)
			if i == j {
				dot = proof.DySubScalar(dot, proof.DyInt(1))
			}
			if proof.DyCmp(proof.DyAbs(dot), near) > 0 {
				return bar{}, false
			}
		}
	}
	return b, b.r > 0
}

// pair is an admitted pair in the coordinates x, m[0], m[1], in which bar i is |m[i]| <= √(r² - x²): the point
// o + x·e + m[0]·f[0] + m[1]·f[1]. A point of bar i alone is c[i] + x·a[i] + m[i]·b[i] + s·d[i].
type pair struct {
	r             float64
	o, e          r3.Vec
	f, c, a, b, d [2]r3.Vec
	level         [2][2]float64
	sin           float64
	// lean is (1 + |cos|)/sin of the angle between the axes: the common part reaches lean·r along each axis.
	lean float64
	// round is how far a corner's floats may lie from its place.
	round float64
}

// pairOf admits two bars. The axes meet in one point and both bars have one extent across them, in exact arithmetic
// on the held numbers: a rounded test cannot tell two plane curves from the one curve a small offset gives.
func pairOf(p, q prismrecord.Payload) (pair, bool) {
	var in [2]bar
	var ok bool
	if in[0], ok = barOf(p); !ok {
		return pair{}, false
	}
	if in[1], ok = barOf(q); !ok || in[0].r != in[1].r {
		return pair{}, false
	}
	nu := proof.DvCross(in[0].d, in[1].d)
	square := proof.DvDot(nu, nu)
	between := proof.DvSub(in[1].c, in[0].c)
	var along, across [2]proof.Dyadic
	for i, b := range in {
		along[i], across[i] = proof.DvDot(nu, b.u), proof.DvDot(nu, b.v)
	}
	extent := func(i int) proof.Dyadic {
		return proof.DyAdd(proof.DyMul(along[i], along[i]), proof.DyMul(across[i], across[i]))
	}
	if proof.DyCmp(square, proof.DyOfFinite(1.0/64)) < 0 || proof.DvDot(nu, between).Sign() != 0 || proof.DyCmp(extent(0), extent(1)) != 0 {
		return pair{}, false
	}
	pr := pair{r: in[0].r, sin: proof.DySqrtDown(square)}
	pr.lean = (1 + math.Abs(proof.DyFloatUp(proof.DvDot(in[0].d, in[1].d)))) / pr.sin
	// g·√extent is 1 within 2^-45, so x and m[i] are the true ones within that share.
	g := proof.DyOfFinite(1 / proof.DySqrtUp(extent(0)))
	var a, b [2]proof.DyV3
	for i, k := range in {
		a[i] = proof.DvScale(proof.DvAdd(proof.DvScale(k.u, along[i]), proof.DvScale(k.v, across[i])), g)
		b[i] = proof.DvScale(proof.DvSub(proof.DvScale(k.v, along[i]), proof.DvScale(k.u, across[i])), g)
		pr.c[i], pr.a[i], pr.b[i], pr.d[i], pr.level[i] = vec(k.c), vec(a[i]), vec(b[i]), vec(k.d), k.level
	}
	// onto returns p + s·d for the s that brings it to a multiple of e, where p, d and e lie across nu.
	onto := func(p, d, e proof.DyV3) (r3.Vec, float64) {
		s := proof.DyQuoFloat64(proof.DvDot(proof.DvCross(p, e), nu), proof.DvDot(proof.DvCross(e, d), nu))
		return vec(p).Add(vec(d).Scale(s)), s
	}
	_, s := onto(proof.DvSub(a[0], a[1]), in[0].d, in[1].d)
	pr.e = pr.a[0].Add(pr.d[0].Scale(s))
	pr.f[0], _ = onto(b[0], in[0].d, in[1].d)
	pr.f[1], _ = onto(b[1], in[1].d, in[0].d)
	var at [2]float64
	_, at[0] = onto(proof.DvSub(in[0].c, in[1].c), in[0].d, in[1].d)
	_, at[1] = onto(between, in[1].d, in[0].d)
	pr.o = pr.c[0].Add(pr.d[0].Scale(at[0]))

	size := 64 * pr.r
	for i, l := range pr.level {
		size += taxi(pr.c[i]) + math.Abs(at[i]) + math.Abs(l[0]) + math.Abs(l[1])
	}
	// A corner is a sum of at most four products, each of numbers read within a few units in the last place.
	pr.round = size * 0x1p-46
	for i, l := range pr.level {
		// The ends lie outside the common part by more than any rounding.
		if gap := pr.r*(pr.lean*slop+0x1p-20) + pr.round; !(at[i]-gap > l[0]) || !(at[i]+gap < l[1]) {
			return pair{}, false
		}
	}
	return pr, !proofbound.IsNonFinite(size)
}

// vec is v with each coordinate rounded to nearest.
func vec(v proof.DyV3) r3.Vec {
	x, _ := v[0].Float64()
	y, _ := v[1].Float64()
	z, _ := v[2].Float64()
	return r3.Vec{X: x, Y: y, Z: z}
}

func taxi(v r3.Vec) float64 { return math.Abs(v.X) + math.Abs(v.Y) + math.Abs(v.Z) }
