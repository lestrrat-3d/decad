package loopmotion

import (
	"math"
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

type (
	interval = proofbound.RatInterval
	ratPoint [2]*big.Rat
	boxPoint [2]interval
)

// halfPi bounds π/2 from above. nearTurn is a turn in radians below π/2: the
// stretch of an arc next to a corner that needs no gap test.
var halfPi = proofbound.UpRound(math.Nextafter(math.Pi, math.Inf(1)) / 2)

const nearTurn = 1.5

func down(x float64) float64 { return math.Nextafter(x, math.Inf(-1)) }

func rat(f float64) *big.Rat { return proofarith.FloatRat(f) }

func point(q *big.Rat) interval { return proofbound.PointInterval(q) }

func ratOf(u, v float64) (ratPoint, bool) {
	p := ratPoint{rat(u), rat(v)}
	return p, p[0] != nil && p[1] != nil
}

func (a ratPoint) sub(b ratPoint) ratPoint {
	return ratPoint{new(big.Rat).Sub(a[0], b[0]), new(big.Rat).Sub(a[1], b[1])}
}

func (a ratPoint) dot(b ratPoint) *big.Rat {
	return new(big.Rat).Add(new(big.Rat).Mul(a[0], b[0]), new(big.Rat).Mul(a[1], b[1]))
}

func (a ratPoint) cross(b ratPoint) *big.Rat {
	return new(big.Rat).Sub(new(big.Rat).Mul(a[0], b[1]), new(big.Rat).Mul(a[1], b[0]))
}

// left is a turned a quarter turn counter-clockwise.
func (a ratPoint) left() ratPoint { return ratPoint{new(big.Rat).Neg(a[1]), new(big.Rat).Set(a[0])} }

func (a ratPoint) scaled(k *big.Rat) ratPoint {
	return ratPoint{new(big.Rat).Mul(a[0], k), new(big.Rat).Mul(a[1], k)}
}

func (a ratPoint) box() boxPoint { return boxPoint{point(a[0]), point(a[1])} }

func (a boxPoint) add(b boxPoint) boxPoint {
	return boxPoint{proofbound.IntervalAdd(a[0], b[0]), proofbound.IntervalAdd(a[1], b[1])}
}

// along is direction d times the interval k.
func along(d ratPoint, k interval) boxPoint {
	return boxPoint{proofbound.IntervalScale(k, d[0]), proofbound.IntervalScale(k, d[1])}
}

// held is the float point a box stands for and how far any point of the box
// lies from it.
func (a boxPoint) held() ([2]float64, float64) {
	var p [2]float64
	bound := 0.0
	for i, iv := range a {
		mid := new(big.Rat).Add(iv.Lo, iv.Hi)
		p[i], _ = mid.Quo(mid, big.NewRat(2, 1)).Float64()
		bound = proofbound.AbsSumUpper(bound, proofbound.IntervalFloatError(iv, p[i]))
	}
	return p, bound
}

func sqrtRat(q *big.Rat) (interval, bool) { return proofbound.SqrtInterval(point(q)) }

// wall is one walk of the outline, the material on its left. Its moved copy at
// offset t is the line shifted by t along the left normal, or the circle of
// radius R − sense·t: a counter-clockwise arc shrinks and a clockwise one grows.
type wall struct {
	walk     survey2d.SegmentWalk
	line     bool
	closed   bool
	sense    int64 // 1 for a shrinking arc, −1 for a growing one
	a, b     ratPoint
	c        ratPoint
	length   interval // a line's length
	radius   interval // encloses the distance from the centre to both ends
	lengthLo float64
	radiusLo float64
	// spread is how far the two ends' own radii can differ.
	spread float64
}

func newWall(w survey2d.SegmentWalk) (wall, bool) {
	out := wall{walk: w, line: w.IsLine(), closed: w.Closed}
	var ok bool
	if out.a, ok = ratOf(w.StartU, w.StartV); !ok {
		return wall{}, false
	}
	if out.b, ok = ratOf(w.EndU, w.EndV); !ok {
		return wall{}, false
	}
	if out.line {
		d := out.b.sub(out.a)
		if out.length, ok = sqrtRat(d.dot(d)); !ok {
			return wall{}, false
		}
		out.lengthLo = proofbound.RatFloatDown(out.length.Lo)
		return out, out.lengthLo > 0
	}
	if !w.IsCircular() {
		return wall{}, false
	}
	out.sense = 1
	if w.Th1 < w.Th0 {
		out.sense = -1
	}
	if out.c, ok = ratOf(w.CU, w.CV); !ok {
		return wall{}, false
	}
	r := rat(w.Radius)
	if r == nil {
		return wall{}, false
	}
	out.radius = point(r)
	if !w.Closed {
		for _, p := range [2]ratPoint{out.a, out.b} {
			d := p.sub(out.c)
			own, ok := sqrtRat(d.dot(d))
			if !ok {
				return wall{}, false
			}
			if own.Lo.Cmp(out.radius.Lo) < 0 {
				out.radius.Lo = own.Lo
			}
			if own.Hi.Cmp(out.radius.Hi) > 0 {
				out.radius.Hi = own.Hi
			}
		}
	}
	out.spread = proofbound.RatFloatUp(new(big.Rat).Sub(out.radius.Hi, out.radius.Lo))
	out.radiusLo = proofbound.RatFloatDown(out.radius.Lo)
	return out, out.radiusLo > 0
}

// moved encloses the moved circle's radius over the offsets t.
func (w wall) moved(t interval) interval {
	return proofbound.IntervalSub(w.radius, proofbound.IntervalScale(t, big.NewRat(w.sense, 1)))
}

// movedLo is a lower bound on the moved radius over [0, reach].
func (w wall) movedLo(reach float64) float64 {
	if w.sense < 0 {
		return w.radiusLo
	}
	return down(w.radiusLo - reach)
}

// tangent is the exact, unnormalized direction of the walk at p.
func (w wall) tangent(p ratPoint) ratPoint {
	if w.line {
		return w.b.sub(w.a)
	}
	return p.sub(w.c).left().scaled(big.NewRat(w.sense, 1))
}

// tilt bounds how far the walk's direction can turn when every point of it
// moves by at most h.
func (w wall) tilt(h float64) float64 {
	if w.line {
		return proofbound.DivUpper(proofbound.ProductUpper(4, h), w.lengthLo)
	}
	return proofbound.DivUpper(proofbound.ProductUpper(4, h), w.radiusLo)
}

// carrierShift bounds how far the moved carrier lies from its true one near the
// corner, at any offset up to reach.
func (w wall) carrierShift(h, reach float64) float64 {
	if !w.line {
		return h
	}
	return proofbound.ProductUpper(h, proofbound.AbsSumUpper(2,
		proofbound.DivUpper(proofbound.ProductUpper(4, reach), w.lengthLo)))
}

// pair is the crossing of two moved walls near the corner they share.
type pair struct {
	prev, cur wall
	corner    ratPoint
	// side picks the crossing next to the corner when a circle is involved.
	side int64
}

func newPair(prev, cur wall) pair {
	p := pair{prev: prev, cur: cur, corner: cur.a}
	switch {
	case prev.line && cur.line:
	case prev.line || cur.line:
		l, c := prev, cur
		if cur.line {
			l, c = cur, prev
		}
		p.side = int64(l.b.sub(l.a).dot(p.corner.sub(c.c)).Sign())
	default:
		p.side = int64(cur.c.sub(prev.c).cross(p.corner.sub(prev.c)).Sign())
	}
	return p
}

// sine is a lower bound on the sine of the angle between the two moved walls at
// their crossing, over the offsets t. It is 0 where none is proven.
func (p pair) sine(t interval) float64 {
	one := big.NewRat(1, 1)
	var cos interval
	var ok bool
	switch {
	case p.prev.line && p.cur.line:
		a, b := p.prev.b.sub(p.prev.a), p.cur.b.sub(p.cur.a)
		return sineOf(a, b)
	case p.prev.line || p.cur.line:
		l, c := p.prev, p.cur
		if c.line {
			l, c = c, l
		}
		d := l.b.sub(l.a)
		far, okFar := proofbound.IntervalQuo(point(d.cross(c.c.sub(l.a))), l.length)
		if !okFar {
			return 0
		}
		cos, ok = proofbound.IntervalQuo(proofbound.IntervalSub(far, t), c.moved(t))
	default:
		r1, r2 := p.prev.moved(t), p.cur.moved(t)
		d := p.cur.c.sub(p.prev.c)
		num := proofbound.IntervalSub(proofbound.IntervalAdd(proofbound.IntervalSquare(r1),
			proofbound.IntervalSquare(r2)), point(d.dot(d)))
		cos, ok = proofbound.IntervalQuo(num,
			proofbound.IntervalScale(proofbound.IntervalMul(r1, r2), big.NewRat(2, 1)))
	}
	if !ok {
		return 0
	}
	rest := proofbound.IntervalSub(point(one), proofbound.IntervalSquare(cos))
	if rest.Lo.Sign() <= 0 {
		return 0
	}
	return proofbound.RatSqrtDown(rest.Lo)
}

// sineOf is a lower bound on |sin| of the angle between two exact directions.
func sineOf(a, b ratPoint) float64 {
	cr := a.cross(b)
	den := new(big.Rat).Mul(a.dot(a), b.dot(b))
	if den.Sign() == 0 {
		return 0
	}
	cr.Mul(cr, cr)
	return proofbound.RatSqrtDown(cr.Quo(cr, den))
}

// at encloses the crossing of the two walls moved by the exact offset t.
func (p pair) at(t *big.Rat) (boxPoint, bool) {
	tv := point(t)
	switch {
	case p.prev.line && p.cur.line:
		// The point J + t·v with v on unit distance from both moved lines.
		a, b := p.prev.b.sub(p.prev.a), p.cur.b.sub(p.cur.a)
		cr := a.cross(b)
		if cr.Sign() == 0 {
			return boxPoint{}, false
		}
		k := new(big.Rat).Quo(t, cr)
		out := p.corner.box()
		out = out.add(along(b, proofbound.IntervalScale(p.prev.length, k)))
		return out.add(along(a.scaled(big.NewRat(-1, 1)), proofbound.IntervalScale(p.cur.length, k))), true
	case p.prev.line || p.cur.line:
		l, c := p.prev, p.cur
		if c.line {
			l, c = c, l
		}
		d := l.b.sub(l.a)
		far, ok := proofbound.IntervalQuo(point(d.cross(c.c.sub(l.a))), l.length)
		if !ok {
			return boxPoint{}, false
		}
		off := proofbound.IntervalSub(far, tv)
		half, ok := proofbound.SqrtInterval(proofbound.IntervalSub(
			proofbound.IntervalSquare(c.moved(tv)), proofbound.IntervalSquare(off)))
		if !ok {
			return boxPoint{}, false
		}
		n, okN := proofbound.IntervalQuo(proofbound.IntervalNeg(off), l.length)
		u, okU := proofbound.IntervalQuo(proofbound.IntervalScale(half, big.NewRat(p.side, 1)), l.length)
		if !okN || !okU {
			return boxPoint{}, false
		}
		return c.c.box().add(along(d.left(), n)).add(along(d, u)), true
	default:
		d := p.cur.c.sub(p.prev.c)
		dd := d.dot(d)
		if dd.Sign() == 0 {
			return boxPoint{}, false
		}
		inv := new(big.Rat).Inv(dd)
		r1 := proofbound.IntervalSquare(p.prev.moved(tv))
		r2 := proofbound.IntervalSquare(p.cur.moved(tv))
		x := proofbound.IntervalScale(proofbound.IntervalSub(proofbound.IntervalAdd(r1, point(dd)), r2),
			new(big.Rat).Mul(big.NewRat(1, 2), inv))
		y, ok := proofbound.SqrtInterval(proofbound.IntervalSub(
			proofbound.IntervalScale(r1, inv), proofbound.IntervalSquare(x)))
		if !ok {
			return boxPoint{}, false
		}
		return p.prev.c.box().add(along(d, x)).add(along(d.left(),
			proofbound.IntervalScale(y, big.NewRat(p.side, 1)))), true
	}
}
