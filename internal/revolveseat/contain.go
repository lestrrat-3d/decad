package revolveseat

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/units"
)

// carrier is one prism section segment in the axial frame, whose origin is on the Revolve axis: a line's ends a and
// b in loop order, or an arc's Start and End with its centre c and the squared radii of both ends, between which
// every point of its carrier circle lies. ccw is false for an arc walked from End to Start; a whole circle is a loop.
type carrier struct {
	a, b, c          point
	rMin2, rMax2     *big.Rat
	arc, ccw, circle bool
}

func readCarrier(seg sectionrecord.CurveSegment) (carrier, bool) {
	switch s := seg.(type) {
	case sectionrecord.LineSeg:
		a, b, ok := pointOf(s.Start), pointOf(s.End), natural(s.TStart, s.TEnd)
		if s.TStart > s.TEnd {
			a, b = b, a
		}
		return carrier{a: a, b: b}, ok && a.ok() && b.ok()
	case sectionrecord.ArcSeg:
		c, a, b := pointOf(s.Center), pointOf(s.Start), pointOf(s.End)
		if !natural(s.TStart, s.TEnd) || !c.ok() || !a.ok() || !b.ok() {
			return carrier{}, false
		}
		rMin2, rMax2 := order(a.sub(c).norm2(), b.sub(c).norm2())
		return carrier{a: a, b: b, arc: true, c: c, rMin2: rMin2, rMax2: rMax2, ccw: s.TStart < s.TEnd}, true
	case sectionrecord.CircleSeg:
		c := pointOf(s.Center)
		r := ratOf(s.Radius.Mag())
		if !natural(s.TStart, s.TEnd) || s.Radius.Unit() != units.Millimeter || !c.ok() || r == nil || r.Sign() <= 0 {
			return carrier{}, false
		}
		r2 := new(big.Rat).Mul(r, r)
		return carrier{arc: true, circle: true, c: c, rMin2: r2, rMax2: r2}, true
	}
	return carrier{}, false
}

// clears reports exactly that every point of the carrier lies farther than rho > 0 from the origin. An arc is read
// over its whole carrier circle, between its two radii, so a recorded end off the circle by rounding is covered.
func (k carrier) clears(rho *big.Rat) bool {
	rho2 := new(big.Rat).Mul(rho, rho)
	if !k.arc {
		return k.lineGap(rho2) > 0
	}
	c2 := k.c.norm2()
	// |c| > rMax + rho, or |c| < rMin - rho: the circle stays on one side of the disk.
	return farApart(new(big.Rat).Sub(new(big.Rat).Sub(c2, k.rMax2), rho2), rho2, k.rMax2) ||
		farApart(new(big.Rat).Sub(new(big.Rat).Sub(k.rMin2, rho2), c2), rho2, c2)
}

// lineGap is the sign of the squared distance of the line segment k from the origin less rho2.
func (k carrier) lineGap(rho2 *big.Rat) int {
	d := k.b.sub(k.a)
	dd := d.norm2()
	t := new(big.Rat).Neg(k.a.dot(d))
	if dd.Sign() == 0 || t.Sign() <= 0 || t.Cmp(dd) >= 0 {
		return min(k.a.norm2().Cmp(rho2), k.b.norm2().Cmp(rho2))
	}
	cross := k.a.cross(k.b)
	return new(big.Rat).Mul(cross, cross).Cmp(new(big.Rat).Mul(rho2, dd))
}

// entered reports whether k may come strictly inside the circle of radius rho about the origin. A line is decided
// exactly, so one that touches the circle does not. An arc that does not clear the circle counts as inside.
func (k carrier) entered(rho *big.Rat) bool {
	if k.arc {
		return !k.clears(rho)
	}
	return k.lineGap(new(big.Rat).Mul(rho, rho)) < 0
}

// farApart reads √x > √y + ρ for x = m + y + ρ², as m > 0 and m² > 4ρ²y.
func farApart(m, rho2, y *big.Rat) bool {
	if m.Sign() <= 0 {
		return false
	}
	rhs := new(big.Rat).Mul(big.NewRat(4, 1), new(big.Rat).Mul(rho2, y))
	return new(big.Rat).Mul(m, m).Cmp(rhs) > 0
}

// insideLoop decides the loop's winding number about the origin exactly, given that every carrier clears the origin.
// The chords of the loop, and a chord over each junction whose two ends differ, form a closed polygon. Its winding
// number is the signed count of its crossings of the ray from the origin along +u, where a chord counts when just one
// of its ends lies at v >= 0. An arc that keeps the origin between itself and its chord adds a full turn. decided is
// false when a chord passes through the origin, or a whole circle is one segment of several.
func insideLoop(ks []carrier) (turns int, decided bool) {
	if len(ks) == 1 && ks[0].circle {
		return max(0, ks[0].rMin2.Cmp(ks[0].c.norm2())), true // one turn when the centre lies inside
	}
	for i, k := range ks {
		if k.circle {
			return 0, false
		}
		// An arc's a and b are in counter-clockwise order whichever way the loop walks it.
		n, ok := crossing(k.a, k.b)
		if !ok {
			return 0, false
		}
		// A counter-clockwise arc lies right of its chord; the origin inside the carrier and right of the chord
		// lies between them, so the arc sweeps one more turn than the chord.
		if k.arc && k.c.norm2().Cmp(k.rMin2) < 0 && k.a.cross(k.b).Sign() < 0 {
			n++
		}
		if k.arc && !k.ccw {
			n = -n
		}
		gap, ok := crossing(k.walkEnd(), ks[(i+1)%len(ks)].walkStart())
		if !ok {
			return 0, false
		}
		turns += n + gap
	}
	return turns, true
}

// walkStart and walkEnd are the carrier's ends in the order the loop walks it.
func (k carrier) walkStart() point {
	if k.arc && !k.ccw {
		return k.b
	}
	return k.a
}

func (k carrier) walkEnd() point {
	if k.arc && !k.ccw {
		return k.a
	}
	return k.b
}

// crossing is the signed crossing of the ray from the origin along +u by the segment from a to b, one when it passes
// from v < 0 to v >= 0 and minus one the other way. It reports false when the segment holds the origin.
func crossing(a, b point) (int, bool) {
	side := a.cross(b).Sign()
	if side == 0 && a.dot(b).Sign() <= 0 {
		return 0, false
	}
	up, down := a.v.Sign() < 0 && b.v.Sign() >= 0, b.v.Sign() < 0 && a.v.Sign() >= 0
	switch {
	case up && side > 0:
		return 1, true
	case down && side < 0:
		return -1, true
	}
	return 0, true
}

// exits reports that the prism's outward normal points away from the axis wherever the carrier comes within band,
// for a loop of winding s: a line's reading is constant, a convex arc needs its centre within rho, and a concave arc
// needs |c|² − R² above band² (coplanar-contact §29.3).
func (k carrier) exits(rho, band *big.Rat, s int) bool {
	switch {
	case !k.arc:
		return k.a.cross(k.b).Sign() == s
	case k.circle || k.ccw == (s > 0):
		return k.c.norm2().Cmp(new(big.Rat).Mul(rho, rho)) < 0
	}
	return new(big.Rat).Sub(k.c.norm2(), k.rMax2).Cmp(new(big.Rat).Mul(band, band)) > 0
}
