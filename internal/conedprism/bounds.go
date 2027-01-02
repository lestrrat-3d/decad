package conedprism

import (
	"math"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/measurement"
)

// This file states the box of the result (agent-docs/coned-prism-design.md §4). Every face is flat or ruled, so the solid goes
// farthest along any direction on one of its edges.

// bounds narrows the prism's box to what the cones leave.
func (b *builder) bounds() bool {
	was := b.host.Bounds
	bound := was.Bound.Base()
	lo := [3]float64{was.Min.X, was.Min.Y, was.Min.Z}
	hi := [3]float64{was.Max.X, was.Max.Y, was.Max.Z}
	for k, axis := range [3]r3.Vec{r3.NewVec(1, 0, 0), r3.NewVec(0, 1, 0), r3.NewVec(0, 0, 1)} {
		for _, sign := range [2]float64{1, -1} {
			held := hi[k]
			if sign < 0 {
				held = -lo[k]
			}
			reach := b.reach(axis.Scale(sign))
			if !reach.FiniteOrdered() {
				return false
			}
			at, off := held, intervaljet.Up(held-reach.Lo) // the result goes no farther than the prism did
			if len(b.Posts) > 0 {                          // a joined solid can go farther than the prism
				if reach.Lo > held {
					off = math.Inf(1)
				} else {
					off = max(off, intervaljet.Up(reach.Hi-held))
				}
			}
			if off > 4*was.Bound.Base()+0x1p-30 {
				at = mid(reach)
				off = intervaljet.Up(max(reach.Hi-at, at-reach.Lo))
			}
			bound = max(bound, off)
			if sign < 0 {
				lo[k] = -at
			} else {
				hi[k] = at
			}
		}
	}
	b.body.Bounds = measurement.Box{Min: r3.NewVec(lo[0], lo[1], lo[2]), Max: r3.NewVec(hi[0], hi[1], hi[2]),
		Exactness: measurement.ExactnessOf(bound), Bound: units.Millimeters(bound)}
	return true
}

// reach encloses how far the result goes along the world's unit vector way.
func (b *builder) reach(way r3.Vec) iv {
	w := b.Frame.Place(b.Frame.Origin().Add(way), 0)
	flat, ok := w[0].Sq().Add(w[1].Sq()).Sqrt()
	if !ok {
		flat = iv{Hi: intervaljet.Up(math.Hypot(w[0].Abs(), w[1].Abs()))}
	}
	best := iv{Lo: math.Inf(-1), Hi: math.Inf(-1)}
	take := func(x iv) { best = iv{Lo: max(best.Lo, x.Lo), Hi: max(best.Hi, x.Hi)} }
	for _, c := range b.Corners {
		take(c.At[0].Mul(w[0]).Add(c.At[1].Mul(w[1])).Add(c.At[2].Mul(w[2])))
	}
	for _, e := range b.Edges {
		switch e.Kind {
		case Circle, Arc:
			far := b.Cones[e.Cone].At.Mul(flat).Add(b.level(e.End, iv{}).Mul(w[2]))
			if e.Kind == Arc {
				// The farthest place of the circle lies on the arc, or an end of the arc goes farthest.
				turn := math.Atan2(mid(w[1]), mid(w[0])) - math.Atan2(mid(b.Corners[e.From].At[1]), mid(b.Corners[e.From].At[0]))
				turn -= 2 * math.Pi * math.Floor(turn/(2*math.Pi))
				whole := b.turn(e)
				if turn > whole+square && turn < 2*math.Pi-square {
					continue
				}
				if !(turn > square && turn < whole-square) {
					far.Lo = math.Inf(-1)
				}
			}
			take(far)
		case Curve:
			if x, ok := b.curveReach(e, w); ok {
				take(x)
			}
		case PostRing:
			take(b.reachOf(e, flat, w))
		case Rim, Post, Mouth, HoleRim: // a hole lies inside the outline and below the ends' planes
		}
	}
	base := b.Frame.Origin().Dot(way)
	slack := intervaljet.Up(4*b.Frame.Pad + (math.Abs(base)+best.Abs())*0x1p-48)
	return best.Add(pt(base)).Add(iv{Lo: -slack, Hi: slack})
}

// curveReach encloses how far a curve goes along w between its ends. ok is false where an end goes farthest. At x the curve goes
// u + x·v + k·√(off²+x²), which bends down only for a negative k. It is then highest where x/√(off²+x²) is v/−k, at
// u − off·√(k²−v²).
func (b *builder) curveReach(e Edge, w [3]iv) (iv, bool) {
	c, s := &b.Cones[e.Cone], &b.Sides[e.Side]
	x := s.Spans[e.End][e.Span].X
	up := w[2]
	if e.End == 1 {
		up = up.Neg()
	}
	k := up.Mul(c.Rise)
	v := w[0].Mul(s.Along[0]).Add(w[1].Mul(s.Along[1]))
	if k.Lo >= 0 {
		return iv{}, false
	}
	u := s.Off.Mul(w[0].Mul(s.Normal[0]).Add(w[1].Mul(s.Normal[1]))).Sub(up.Mul(c.Rise).Mul(c.At))
	if e.End == 1 {
		u = u.Add(b.Height.Mul(w[2]))
	}
	// The slope of the curve's reach at an end, v + k·x/R, falls along x.
	slope := func(x iv) iv {
		share, _ := x.Div(s.Radius(x))
		return v.Add(k.Mul(share))
	}
	if slope(x[0]).Hi <= 0 || slope(x[1]).Lo >= 0 {
		return iv{}, false
	}
	square := k.Sq().Sub(v.Sq())
	square.Lo, square.Hi = max(square.Lo, 0), max(square.Hi, 0)
	root, _ := square.Sqrt()
	out := u.Sub(s.Off.Mul(root))
	if !(slope(x[0]).Lo > 0 && slope(x[1]).Hi < 0) {
		out.Lo = math.Inf(-1) // the highest place may lie past an end
	}
	return out, true
}
