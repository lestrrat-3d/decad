package stackedbrep

import (
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// keptPoints are the points a build takes over from its operands' own circles.
type keptPoints struct {
	byCenter map[Point2][]Point2
	recorded map[Carrier]struct{}
	// spans holds, for a point kept over some levels alone (KeepOver), the
	// level pairs it is kept between; a point with none is kept at every height.
	spans map[[2]Point2][][2]int
	// claimed is the crossing each point stands for.
	claimed map[Point2]ubKey
	// passed holds the points another float took the place of (passKept).
	passed map[Point2]struct{}
}

// Keep makes p, an end of an operand's round edge about center, a vertex of
// every circle of the build that it lies on, and the held point of a crossing
// there. Another reading of one crossing rounds to another float, and a drawn
// circle's seam is no crossing at all, so a selector that names the operand's
// edge by its ends would find nothing on the result.
func (b *Engine) Keep(center, p Point2) {
	k := &b.kept
	if k.byCenter == nil {
		k.byCenter = map[Point2][]Point2{}
		k.recorded = map[Carrier]struct{}{}
		k.claimed = map[Point2]ubKey{}
	}
	center.U, center.V, p.U, p.V = center.U+0, center.V+0, p.U+0, p.V+0
	delete(k.spans, [2]Point2{center, p})
	if slices.Contains(k.byCenter[center], p) {
		return
	}
	k.byCenter[center] = append(k.byCenter[center], p)
}

// KeepOver is Keep for an end that the operand holds only between the heights
// z0 and z1: a build by level (SplitByLevel) cuts the circle's wall and rims
// there between those heights alone.
func (b *Engine) KeepOver(center, p Point2, z0, z1 float64) {
	center.U, center.V, p.U, p.V = center.U+0, center.V+0, p.U+0, p.V+0
	key := [2]Point2{center, p}
	fresh := !slices.Contains(b.kept.byCenter[center], p)
	k0, ok0 := b.LevelAt[z0]
	k1, ok1 := b.LevelAt[z1]
	if !ok0 || !ok1 || (!fresh && b.kept.spans[key] == nil) {
		b.Keep(center, p) // kept at every height
		return
	}
	if fresh {
		b.Keep(center, p)
	}
	if b.kept.spans == nil {
		b.kept.spans = map[[2]Point2][][2]int{}
	}
	b.kept.spans[key] = append(b.kept.spans[key], [2]int{k0, k1})
}

// keptAt reports whether p is kept on the circle about center at level, or, for
// level -2-k, along slab k.
func (b *Engine) keptAt(center, p Point2, level int) bool {
	if !slices.Contains(b.kept.byCenter[center], p) {
		return false
	}
	spans, some := b.kept.spans[[2]Point2{center, p}]
	if !some {
		return true
	}
	for _, s := range spans {
		if level >= 0 && s[0] <= level && level <= s[1] || level < -1 && s[0] <= -2-level && -1-level <= s[1] {
			return true
		}
	}
	return false
}

// keptReach is how far from a circle, or from another reading of a crossing, a
// kept point may lie: less than circlePoints needs between two vertices.
func keptReach(c Carrier) float64 { return 1e-10 * c.R }

// recordKept records the kept points on circle c, once a circle. Each stands for
// the circle's nearest point.
func (b *Engine) recordKept(c Carrier) {
	if c.Kind != ubCircle || len(b.kept.byCenter[c.A]) == 0 {
		return
	}
	if _, done := b.kept.recorded[c]; done {
		return
	}
	b.kept.recorded[c] = struct{}{}
	for _, p := range b.kept.byCenter[c.A] {
		if _, passed := b.kept.passed[p]; passed {
			continue
		}
		if off := circleDistanceUpper(c, p); off <= keptReach(c) {
			b.record(p, off, c)
			b.allow = math.Max(b.allow, off)
		}
	}
}

// keptCrossing is the kept point that holds the crossing of ci and cj read at
// p, or p where there is none. The caller charges the returned point's distance
// from the crossing. A point stands for one crossing.
func (b *Engine) keptCrossing(p Point2, ci, cj Carrier) Point2 {
	pair := ubPair(ci, cj)
	for _, c := range pair {
		if c.Kind != ubCircle {
			continue
		}
		for _, k := range b.kept.byCenter[c.A] {
			if math.Hypot(k.U-p.U, k.V-p.V) > keptReach(c) || !onPlane(pair[0], k) || !onPlane(pair[1], k) {
				continue
			}
			key := ubKey{c1: pair[0], c2: pair[1]}
			if have, taken := b.kept.claimed[k]; taken && have != key {
				continue
			}
			b.kept.claimed[k] = key
			return k
		}
	}
	return p
}

// passKept drops the points kept on curve that hold the crossing at p off line's
// own coordinate, which a flat wall's vertex cannot leave. The body then has one
// vertex there, at p, and the caller of the build records that it stands for the
// operand's corner (topo.Body.HeldCorners). Two vertices that close would miss.
func (b *Engine) passKept(p Point2, line, curve Carrier) {
	for _, k := range b.kept.byCenter[curve.A] {
		if k == p || onPlane(line, k) || math.Hypot(k.U-p.U, k.V-p.V) > keptReach(curve) {
			continue
		}
		if _, taken := b.kept.claimed[k]; taken {
			continue
		}
		if b.kept.passed == nil {
			b.kept.passed = map[Point2]struct{}{}
		}
		b.kept.passed[k] = struct{}{}
		if v, ok := b.verts[k]; ok && !slices.ContainsFunc(v.carriers, func(c Carrier) bool { return c.Kind != ubCircle || c.A != curve.A }) {
			delete(b.verts, k)
		}
	}
}

// oppositeAt reports whether the pair's other crossing is held at p: one kept
// point near both crossings of a near tangency cannot stand for the two.
func (b *Engine) oppositeAt(key ubKey, p Point2) bool {
	key.side = -key.side
	entry, ok := b.table[key]
	return ok && key.side != 0 && entry.p == p
}

// onPlane reports whether p has c's own coordinate, where c is an axis-aligned
// line.
func onPlane(c Carrier, p Point2) bool {
	switch {
	case c.Kind != ubPlane:
		return true
	case c.Axis == 0:
		return p.U == c.Level
	}
	return p.V == c.Level
}

// circleDistanceUpper bounds p's distance from circle c, read exactly:
// |d − R| = |d² − R²| / (d + R), which is at most |d² − R²| / R.
func circleDistanceUpper(c Carrier, p Point2) float64 {
	pu, pv, cu, cv, r := proof.FloatRat(p.U), proof.FloatRat(p.V), proof.FloatRat(c.A.U), proof.FloatRat(c.A.V), proof.FloatRat(c.R)
	if pu == nil || pv == nil || cu == nil || cv == nil || r == nil || r.Sign() <= 0 {
		return math.Inf(1)
	}
	du, dv := new(big.Rat).Sub(pu, cu), new(big.Rat).Sub(pv, cv)
	gap := du.Add(du.Mul(du, du), dv.Mul(dv, dv))
	gap.Sub(gap, new(big.Rat).Mul(r, r))
	gap.Quo(gap.Abs(gap), r)
	if gap.Sign() == 0 {
		return 0
	}
	return proofbound.RatFloatUp(gap)
}
