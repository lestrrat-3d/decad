package facetproof

import (
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Outline is a held open polyline in one plane about the origin. Bound is an
// ordered one: a continuous map takes the polyline onto the true outline from
// end to end and moves no point by more than Bound. Two-way distance alone
// does not give that. All outlines compared run the same way round.
type Outline struct {
	Points [][2]float64
	Bound  float64
}

// OutlineCrossing is the one place where two outlines change sides. The held
// segments First and Second meet at At. Every point the true outlines share
// lies within Radius of At. The true outlines leave that disk through four
// disjoint parts of its rim that alternate between them, so they change sides
// inside it, once or several times.
type OutlineCrossing struct {
	First, Second int
	At            [2]float64
	Radius        float64
}

const (
	outlineCellBudget = 1 << 18
	// Between these scales a square of a coordinate difference stays finite,
	// and one that vanishes belongs to a length far below the rounding eps.
	outlineScaleLimit, outlineScaleLeast = 1e100, 1e-100
)

func outlineDeclined(why string) error {
	return fmt.Errorf("%w: sector outlines %s", decaderr.ErrUnsupported, why)
}

// CrossOutlines compares two outlines. It returns false when the true outlines
// share no point, the crossing and true when they change sides at one place no
// wider than limit, and an unsupported error otherwise.
//
// A point the true outlines share has held points of both within their bounds,
// and those are at most beta = a.Bound + b.Bound apart. So when every held
// point of a that is within beta of b is at most R from At, each shared point
// is within R + beta of At.
func CrossOutlines(a, b Outline, limit float64) (OutlineCrossing, bool, error) {
	scale := max(outlineScale(a), outlineScale(b))
	if len(a.Points) < 2 || len(b.Points) < 2 || !(a.Bound >= 0) || !(b.Bound >= 0) ||
		!(scale >= outlineScaleLeast) || !(scale <= outlineScaleLimit) || !(limit > 0) {
		return OutlineCrossing{}, false, outlineDeclined("have no finite extent")
	}
	// eps covers the rounding of one distance between points of this scale.
	eps := 0x1p-46 * scale
	a.Bound, b.Bound = proofbound.AbsSumUpper(a.Bound, eps), proofbound.AbsSumUpper(b.Bound, eps)
	beta := proofbound.AbsSumUpper(a.Bound, b.Bound)
	cross, err := heldOutlineCrossing(a, b)
	if err != nil {
		return OutlineCrossing{}, false, err
	}
	work := outlineCells{budget: outlineCellBudget, leaf: beta / 8}
	reach := 0.0
	for i := range len(a.Points) - 1 {
		p, q := a.Points[i], a.Points[i+1]
		for j := range len(b.Points) - 1 {
			s, t := b.Points[j], b.Points[j+1]
			if !segmentBoxesMeet(p, q, s, t, beta) {
				continue
			}
			err := work.each(p, q, func(m [2]float64, half float64) bool {
				return pointSegment(m, s, t)-half-eps <= beta
			}, func(m [2]float64, half float64) error {
				if cross == nil {
					return outlineDeclined("come close without crossing")
				}
				reach = max(reach, proofbound.AbsSumUpper(planeDistance(m, cross.At), half, eps))
				if reach > limit {
					return outlineDeclined("stay close too far from their crossing")
				}
				return nil
			})
			if err != nil {
				return OutlineCrossing{}, false, err
			}
		}
	}
	if cross == nil {
		return OutlineCrossing{}, false, nil
	}
	// A larger disk is as good a proof, and its rim keeps two outlines that
	// meet at a flat angle further apart.
	least := proofbound.AbsSumUpper(reach, beta)
	for radius := least; radius <= limit; radius *= 2 {
		ok, err := work.portsAlternate(a, b, *cross, radius, eps)
		if err != nil {
			return OutlineCrossing{}, false, err
		}
		if ok {
			cross.Radius = radius
			return *cross, true, nil
		}
	}
	return OutlineCrossing{}, false, outlineDeclined("cross with no certified change of sides")
}

// Clear reports whether the crossing's disk meets neither the disk of radius
// hub about the origin nor any of the other outlines.
func (c OutlineCrossing) Clear(hub float64, others ...Outline) bool {
	eps := 0x1p-46 * max(math.Abs(c.At[0]), math.Abs(c.At[1]))
	if !(eps >= 0x1p-46*outlineScaleLeast) || !(eps < 0x1p-46*outlineScaleLimit) {
		return false
	}
	if !(math.Hypot(c.At[0], c.At[1]) > proofbound.AbsSumUpper(hub, c.Radius, eps)) {
		return false
	}
	for _, o := range others {
		scale := outlineScale(o)
		if !(scale <= outlineScaleLimit) {
			return false
		}
		room := proofbound.AbsSumUpper(c.Radius, o.Bound, eps, 0x1p-46*scale)
		for i := range len(o.Points) - 1 {
			if !(pointSegment(c.At, o.Points[i], o.Points[i+1]) > room) {
				return false
			}
		}
	}
	return true
}

// SquarePlane reports whether both plane directions are exactly square to
// axis. Turns about axis then keep the plane.
func SquarePlane(u, v, axis r3.Vec) bool {
	if !proofbound.FiniteVec(u) || !proofbound.FiniteVec(v) || !proofbound.FiniteVec(axis) ||
		axis == (r3.Vec{}) || u.Cross(v) == (r3.Vec{}) {
		return false
	}
	for _, w := range []r3.Vec{u, v} {
		sum := ratMul(ratF(w.X), ratF(axis.X))
		sum = ratAdd(sum, ratMul(ratF(w.Y), ratF(axis.Y)))
		if ratAdd(sum, ratMul(ratF(w.Z), ratF(axis.Z))).Sign() != 0 {
			return false
		}
	}
	return true
}

// heldOutlineCrossing returns the one proper crossing of the held polylines,
// or nil when they do not meet. Signs are exact.
func heldOutlineCrossing(a, b Outline) (*OutlineCrossing, error) {
	var cross *OutlineCrossing
	for i := range len(a.Points) - 1 {
		p, q := a.Points[i], a.Points[i+1]
		for j := range len(b.Points) - 1 {
			s, t := b.Points[j], b.Points[j+1]
			if !segmentBoxesMeet(p, q, s, t, 0) {
				continue
			}
			ps, pt := planeSide(s, t, p), planeSide(s, t, q)
			sp, sq := planeSide(p, q, s), planeSide(p, q, t)
			if ps*pt > 0 || sp*sq > 0 {
				continue
			}
			if ps*pt == 0 || sp*sq == 0 {
				return nil, outlineDeclined("touch at a station")
			}
			if cross != nil {
				return nil, outlineDeclined("cross more than once")
			}
			d, e := planeSub(q, p), planeSub(t, s)
			den := d[0]*e[1] - d[1]*e[0]
			w := planeSub(s, p)
			k := max(0, min(1, (w[0]*e[1]-w[1]*e[0])/den))
			if math.IsNaN(k) {
				return nil, outlineDeclined("cross at no finite point")
			}
			cross = &OutlineCrossing{First: i, Second: j, At: planeAt(p, q, k)}
		}
	}
	return cross, nil
}

// portsAlternate finds, for each outline and each way along it from the
// crossing, the part of the disk's rim its error tube can touch. It reports
// whether these four parts are there, disjoint, and alternate between the
// outlines. The ends of both outlines must lie outside the disk.
//
// The ordered map of Outline then makes each true outline cross the disk. It
// starts outside, is inside where the map takes At, and ends outside. Its last
// rim point before At lies in the port before, and its first rim point after
// At in the port after, so the piece between them joins the two ports inside
// the disk. Two such pieces with alternating ends cross.
func (w *outlineCells) portsAlternate(a, b Outline, c OutlineCrossing, radius, eps float64) (bool, error) {
	type port struct {
		mid, half float64
		owner     int
	}
	var ports []port
	for owner, o := range []Outline{a, b} {
		at := []int{c.First, c.Second}[owner]
		n := len(o.Points)
		room := proofbound.AbsSumUpper(radius, o.Bound, eps)
		if !(planeDistance(o.Points[0], c.At) > room) || !(planeDistance(o.Points[n-1], c.At) > room) {
			return false, nil
		}
		w.leaf = max(o.Bound/8, eps)
		for _, run := range [][][2]float64{
			append(slices.Clone(o.Points[:at+1]), c.At), append([][2]float64{c.At}, o.Points[at+1:]...),
		} {
			lo, hi, ref := math.Inf(1), math.Inf(-1), math.NaN()
			for i := range len(run) - 1 {
				err := w.each(run[i], run[i+1], func(m [2]float64, half float64) bool {
					return math.Abs(planeDistance(m, c.At)-radius)-half-eps <= o.Bound
				}, func(m [2]float64, half float64) error {
					// A rim point within reach of m is seen from At within
					// asin(reach/radius) of m.
					reach := proofbound.AbsSumUpper(o.Bound, half, eps)
					if !(reach < radius/2) {
						lo, hi = math.Inf(-1), math.Inf(1)
						return nil
					}
					d := planeSub(m, c.At)
					angle := math.Atan2(d[1], d[0])
					if math.IsNaN(ref) {
						ref = angle
					}
					turn := math.Remainder(angle-ref, 2*math.Pi)
					wide := math.Asin(reach/radius) + 1e-12
					lo, hi = min(lo, turn-wide), max(hi, turn+wide)
					return nil
				})
				if err != nil {
					return false, err
				}
			}
			if !(hi-lo < math.Pi) || !(lo <= hi) {
				return false, nil
			}
			ports = append(ports, port{mid: ref + (lo+hi)/2, half: (hi - lo) / 2, owner: owner})
		}
	}
	for i, p := range ports {
		for _, q := range ports[i+1:] {
			if !(math.Abs(math.Remainder(p.mid-q.mid, 2*math.Pi)) > p.half+q.half+1e-12) {
				return false, nil
			}
		}
	}
	// The second outline's two ports lie on different sides of the chord
	// between the first outline's.
	turn := func(q port) float64 { return math.Mod(q.mid-ports[0].mid+4*math.Pi, 2*math.Pi) }
	split := turn(ports[1])
	return (turn(ports[2]) < split) != (turn(ports[3]) < split), nil
}

// outlineCells halves segments into cells no longer than leaf.
type outlineCells struct {
	budget int
	leaf   float64
}

// each calls visit for every smallest cell of the segment that may passes. A
// cell is given by its middle and half its length.
func (w *outlineCells) each(p, q [2]float64, may func([2]float64, float64) bool,
	visit func([2]float64, float64) error) error {
	if w.budget--; w.budget < 0 {
		return outlineDeclined("need too many cells")
	}
	m, half := planeAt(p, q, 0.5), proofbound.UpRound(planeDistance(p, q)/2)
	if !may(m, half) {
		return nil
	}
	if half <= w.leaf {
		return visit(m, half)
	}
	if err := w.each(p, m, may, visit); err != nil {
		return err
	}
	return w.each(m, q, may, visit)
}

func outlineScale(o Outline) float64 {
	scale := 0.0
	for _, p := range o.Points {
		scale = max(scale, math.Abs(p[0]), math.Abs(p[1]))
	}
	return scale
}

func planeSub(p, q [2]float64) [2]float64 { return [2]float64{p[0] - q[0], p[1] - q[1]} }

func planeAt(p, q [2]float64, k float64) [2]float64 {
	return [2]float64{p[0] + k*(q[0]-p[0]), p[1] + k*(q[1]-p[1])}
}

func planeDistance(p, q [2]float64) float64 { return math.Hypot(p[0]-q[0], p[1]-q[1]) }

func pointSegment(p, a, b [2]float64) float64 {
	d, e := planeSub(b, a), planeSub(p, a)
	den := d[0]*d[0] + d[1]*d[1]
	if den == 0 {
		return planeDistance(p, a)
	}
	return planeDistance(p, planeAt(a, b, max(0, min(1, (e[0]*d[0]+e[1]*d[1])/den))))
}

func segmentBoxesMeet(p, q, s, t [2]float64, room float64) bool {
	for i := range 2 {
		if min(p[i], q[i]) > proofbound.UpRound(max(s[i], t[i])+room) ||
			min(s[i], t[i]) > proofbound.UpRound(max(p[i], q[i])+room) {
			return false
		}
	}
	return true
}

// planeSide returns the exact sign of c's side of the line from a to b.
func planeSide(a, b, c [2]float64) int {
	l, r := (b[0]-a[0])*(c[1]-a[1]), (b[1]-a[1])*(c[0]-a[0])
	if d := l - r; math.Abs(d) > 1e-15*(math.Abs(l)+math.Abs(r)) && math.Abs(d) > 0x1p-900 {
		return int(math.Copysign(1, d))
	}
	sub := func(p, q float64) *big.Rat { return ratSub(ratF(p), ratF(q)) }
	return ratMul(sub(b[0], a[0]), sub(c[1], a[1])).Cmp(ratMul(sub(b[1], a[1]), sub(c[0], a[0])))
}
