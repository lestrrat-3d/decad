// Package tiltedcut cuts a straight prism of lines, arcs and circles by one plane that is neither parallel nor
// perpendicular to the sweep. It reads the volume, first moments and surface area of the piece from closed forms, and
// builds the piece's mesh from the prism's own (agent-docs/prism-boolean-design.md Part T).
package tiltedcut

import (
	"cmp"
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/circularbounds"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/slantend"
)

// Piece is what the closed forms give for the points of the prism's section times [0, thickness] that lie under a
// height, in the section's own coordinates with the third one measured from the base cap.
type Piece struct {
	Volume proofbound.RatInterval
	First  [3]proofbound.RatInterval
	Area   proofbound.RatInterval
}

// Measure reads the piece of profile times [0, thickness] under h. ok is false where a reading cannot be proved.
//
// Write C0 for the part of the section with h > 0, and C1 for the part with h > thickness. The piece stands on C0 and is
// full height over C1, so each reading is one integral of h over C0 less the same integral of h - thickness over C1. The
// integrand is zero on the line that bounds each part, so an error in where the outline meets the line counts twice.
func Measure(ctx context.Context, profile momentinput.Profile, h slantend.End, thickness *big.Rat) (Piece, bool, error) {
	low, up := h.Slope()
	if !(low > 0) || proofbound.IsNonFinite(up) {
		return Piece{}, false, nil
	}
	reach, perimeter, ok := extent(profile)
	if !ok {
		return Piece{}, false, nil
	}
	var parts [2]slantend.Sums
	for i, level := range []*big.Rat{new(big.Rat), thickness} {
		if parts[i], ok = clip(profile, h.Less(level), low, reach, perimeter); !ok {
			return Piece{}, false, nil
		}
		if err := ctx.Err(); err != nil {
			return Piece{}, false, err
		}
	}
	c0, c1 := parts[0], parts[1]
	add, sub, scale := proofbound.IntervalAdd, proofbound.IntervalSub, proofbound.IntervalScale
	top := h.Less(thickness)
	v0, u0, w0 := c0.Under(h)
	v1, u1, w1 := c1.Under(top)
	// Twice the third moment is the integral of h^2 over C0 less that of h^2 - thickness^2 over C1.
	square := func(s, su, sv proofbound.RatInterval, h slantend.End) proofbound.RatInterval {
		return add(add(scale(su, h.A), scale(sv, h.B)), scale(s, h.C))
	}
	third := sub(square(v0, u0, w0, h),
		add(square(v1, u1, w1, top), scale(v1, new(big.Rat).Mul(big.NewRat(2, 1), thickness))))
	out := Piece{Volume: sub(v0, v1)}
	out.First = [3]proofbound.RatInterval{sub(u0, u1), sub(w0, w1), scale(third, big.NewRat(1, 2))}
	stretch, ok := proofbound.IntervalSqrt(proofbound.PointInterval(new(big.Rat).Add(big.NewRat(1, 1),
		new(big.Rat).Add(new(big.Rat).Mul(h.A, h.A), new(big.Rat).Mul(h.B, h.B)))))
	if !ok {
		return Piece{}, false, nil
	}
	out.Area = add(add(c0.Moments[0], c1.Moments[0]), add(proofbound.IntervalMul(sub(c0.Moments[0], c1.Moments[0]), stretch), sub(c0.Wall, c1.Wall)))
	return out, out.Volume.Lo.Sign() > 0 && out.Area.Lo.Sign() > 0, nil
}

// extent bounds |u| + |v| over the profile, and the length of its boundary.
func extent(profile momentinput.Profile) (*big.Rat, *big.Rat, bool) {
	reach, perimeter := new(big.Rat), new(big.Rat)
	grow := func(u, v proofbound.RatInterval) {
		r := new(big.Rat).Add(proofbound.IntervalAbsUpper(u), proofbound.IntervalAbsUpper(v))
		if r.Cmp(reach) > 0 {
			reach.Set(r)
		}
	}
	for _, loop := range loopsOf(profile) {
		for _, seg := range loop.Segments {
			if line, ok := seg.(sectionrecord.LineSeg); ok {
				p, q := slantend.LineEnds(line)
				if p[0] == nil || q[0] == nil {
					return nil, nil, false
				}
				grow(proofbound.PointInterval(p[0]), proofbound.PointInterval(p[1]))
				grow(proofbound.PointInterval(q[0]), proofbound.PointInterval(q[1]))
				length, ok := slantend.LineLength(p, q)
				if !ok {
					return nil, nil, false
				}
				perimeter.Add(perimeter, length.Hi)
				continue
			}
			c, ok := slantend.CircularOf(seg)
			if !ok {
				return nil, nil, false
			}
			length, ok := circularbounds.LengthInterval(c.Seg)
			if !ok {
				return nil, nil, false
			}
			perimeter.Add(perimeter, length.Hi)
			r := proofbound.Interval(new(big.Rat).Neg(c.Radius.Hi), c.Radius.Hi)
			grow(proofbound.IntervalAdd(proofbound.PointInterval(c.U), r), proofbound.IntervalAdd(proofbound.PointInterval(c.V), r))
		}
	}
	return reach, perimeter, reach.Sign() > 0
}

func loopsOf(profile momentinput.Profile) []sectionrecord.LoopRecord {
	return append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...)
}

// rootMargin is the share of a circle's own rise within which its extreme point may lie on either side of the line.
const rootMargin = 1e-12

// roots lists the parameters strictly inside c's walk where h is about zero, in the order of the walk. ok is false where
// the circle so nearly touches the line that floats do not tell whether it crosses.
func roots(c slantend.Circular, h slantend.End) ([]float64, bool) {
	a, _ := h.A.Float64()
	b, _ := h.B.Float64()
	r, _ := c.Radius.Hi.Float64()
	mid, _ := h.Level(c.U, c.V).Float64()
	rise := r * math.Hypot(a, b)
	if math.Abs(mid) > rise*(1+rootMargin) {
		return nil, true
	}
	if !(math.Abs(mid) < rise*(1-rootMargin)) {
		return nil, false
	}
	turn := math.Acos(-mid / rise)
	toward := math.Atan2(b, a)
	lo, hi := min(c.T0, c.T1), max(c.T0, c.T1)
	var out []float64
	for _, angle := range []float64{toward - turn, toward + turn} {
		for k := -3; k <= 3; k++ {
			if t := (angle + float64(k)*2*math.Pi - c.Angle0) / c.Sweep; t > lo && t < hi {
				out = append(out, t)
			}
		}
	}
	slices.SortFunc(out, func(x, y float64) int {
		if c.T0 > c.T1 {
			x, y = y, x
		}
		return cmp.Compare(x, y)
	})
	return out, true
}

// maxMiss is the farthest, in millimetres, an outline end may lie from the line it was cut at.
const maxMiss = 1e-7

// clipper sums the integrals of one half of a section, loop by loop.
type clipper struct {
	h    slantend.End
	low  *big.Rat
	out  slantend.Sums
	miss *big.Rat
	gap  *big.Rat
}

// off charges an end whose height is at worst v past the line.
func (c *clipper) off(v *big.Rat) bool {
	if v.Sign() <= 0 {
		return true
	}
	far := new(big.Rat).Quo(v, c.low)
	if far.Cmp(new(big.Rat).SetFloat64(maxMiss)) > 0 {
		return false
	}
	c.miss.Add(c.miss, far)
	return true
}

// clip integrates over the part of profile where h is positive. Each loop is cut by itself, walked in its recorded
// direction and closed along the line h = 0. The sum of the signed loops is the integral over the part, whether or not
// that part is in one piece, so no outline of it is needed.
func clip(profile momentinput.Profile, h slantend.End, low float64, reach, perimeter *big.Rat) (slantend.Sums, bool) {
	c := clipper{h: h, low: proofarith.FloatRat(low), out: slantend.NewSums(), miss: new(big.Rat), gap: new(big.Rat)}
	for _, loop := range loopsOf(profile) {
		if !c.loop(loop) {
			return slantend.Sums{}, false
		}
	}
	// A cut end at most miss off the line leaves the closed loop within a strip that wide along it, and a gap between the
	// end and the chord that closes the loop there sweeps at most gap times the reach.
	four := big.NewRat(4, 1)
	area := new(big.Rat).Mul(new(big.Rat).Add(c.miss, c.gap), new(big.Rat).Mul(reach, four))
	for i, order := range []int{0, 1, 1, 2, 2, 2} {
		e := new(big.Rat).Set(area)
		for range order {
			e.Mul(e, reach)
		}
		c.out.Moments[i] = proofbound.IntervalWiden(c.out.Moments[i], e)
	}
	_, up := h.Slope()
	c.out.Wall = proofbound.IntervalWiden(c.out.Wall, new(big.Rat).Mul(new(big.Rat).Mul(c.miss, proofarith.FloatRat(up)), perimeter))
	return c.out, true
}

// loop adds the kept walks of one loop, and the chords along the line that join them.
func (c *clipper) loop(loop sectionrecord.LoopRecord) bool {
	var first, last slantend.Point
	open := false
	put := func(p, q slantend.Point) {
		if open && (last[0].Cmp(p[0]) != 0 || last[1].Cmp(p[1]) != 0) {
			c.out.Chord(last, p)
		}
		if !open {
			first, open = p, true
		}
		last = q
	}
	for _, seg := range loop.Segments {
		if line, ok := seg.(sectionrecord.LineSeg); ok {
			p, q := slantend.LineEnds(line)
			if p[0] == nil || p[1] == nil || q[0] == nil || q[1] == nil {
				return false
			}
			hp, hq := c.h.Level(p[0], p[1]), c.h.Level(q[0], q[1])
			if hp.Sign() <= 0 && hq.Sign() <= 0 {
				continue
			}
			cross := func() slantend.Point {
				t := new(big.Rat).Quo(hp, new(big.Rat).Sub(hp, hq))
				var at slantend.Point
				for i := range at {
					at[i] = new(big.Rat).Sub(q[i], p[i])
					at[i].Add(p[i], at[i].Mul(at[i], t))
				}
				return at
			}
			if hp.Sign() < 0 {
				p = cross()
			} else if hq.Sign() < 0 {
				q = cross()
			}
			put(p, q)
			if !c.out.Line(c.h, p, q) {
				return false
			}
			continue
		}
		arc, ok := slantend.CircularOf(seg)
		if !ok {
			return false
		}
		roots, ok := roots(arc, c.h)
		if !ok {
			return false
		}
		cuts := append(append([]float64{arc.T0}, roots...), arc.T1)
		for i := range len(cuts) - 1 {
			p, q, kept, ok := c.arc(arc.Trimmed(cuts[i], cuts[i+1]))
			if !ok {
				return false
			}
			if kept {
				put(p, q)
				if !c.out.Arc(c.h, arc.Trimmed(cuts[i], cuts[i+1])) {
					return false
				}
			}
		}
	}
	if open && (last[0].Cmp(first[0]) != 0 || last[1].Cmp(first[1]) != 0) {
		c.out.Chord(last, first)
	}
	return true
}

// arc decides whether a walk with no root inside it is kept, charges what its ends lie past the line, and states the two
// points its neighbours join.
func (c *clipper) arc(a slantend.Circular) (p, q slantend.Point, kept, ok bool) {
	mu, mv, ok := a.End((a.T0 + a.T1) / 2)
	if !ok {
		return p, q, false, false
	}
	at := c.h.LevelInterval(mu, mv)
	switch {
	case at.Lo.Sign() > 0:
		kept = true
	case at.Hi.Sign() >= 0:
		return p, q, false, false
	}
	for i, t := range []float64{a.T0, a.T1} {
		u, v, ok := a.End(t)
		if !ok {
			return p, q, false, false
		}
		end := c.h.LevelInterval(u, v)
		past := end.Hi
		if kept {
			past = new(big.Rat).Neg(end.Lo)
		}
		if !c.off(past) {
			return p, q, false, false
		}
		point := slantend.Point{middle(u), middle(v)}
		if i == 0 {
			p = point
		} else {
			q = point
		}
		if kept {
			c.gap.Add(c.gap, new(big.Rat).Add(new(big.Rat).Sub(u.Hi, u.Lo), new(big.Rat).Sub(v.Hi, v.Lo)))
			// A cut end of a kept walk also starts its chord off the line on the kept side.
			if t != 0 && t != 1 && end.Hi.Sign() > 0 && !c.off(end.Hi) {
				return p, q, false, false
			}
		}
	}
	return p, q, kept, true
}

func middle(v proofbound.RatInterval) *big.Rat {
	m := new(big.Rat).Add(v.Lo, v.Hi)
	f, _ := m.Mul(m, big.NewRat(1, 2)).Float64()
	return proofarith.FloatRat(f)
}
