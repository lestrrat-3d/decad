package verifyrun

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boundaryaudit"
	"github.com/lestrrat-3d/decad/internal/clearance/pairkernel"
	"github.com/lestrrat-3d/decad/internal/extent"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// roundTool is a ball, or a ring torus, in exact world coordinates: its centre, its tube radius (the ball's radius), its
// major radius (zero for a ball) and, for a torus, the world axis its axis runs along.
type roundTool struct {
	center [3]*big.Rat
	tube   *big.Rat
	major  *big.Rat
	axis   int
}

// rimGap is the gap between box u less the ball or torus tool and box b beyond one face of u
// (agent-docs/interference-design.md, "The rim of a round opening"). ok is false where the arrangement is not that one.
func rimGap(u, tool, b *topo.Body) (pairkernel.Result, bool) {
	if !pairkernel.AxisBox(u) || !pairkernel.AxisBox(b) {
		return pairkernel.Result{}, false
	}
	t, ok := roundToolOf(tool)
	if !ok {
		return pairkernel.Result{}, false
	}
	ulo, uhi := ratVec(u.Bounds.Min), ratVec(u.Bounds.Max)
	blo, bhi := ratVec(b.Bounds.Min), ratVec(b.Bounds.Max)
	for k := range 3 {
		if t.major != nil && k != t.axis {
			continue
		}
		for _, top := range [2]bool{true, false} {
			// g is how far b starts beyond the face, h how far the tool's centre stands beyond it.
			g, h := new(big.Rat).Sub(blo[k], uhi[k]), new(big.Rat).Sub(t.center[k], uhi[k])
			if !top {
				g, h = new(big.Rat).Sub(ulo[k], bhi[k]), new(big.Rat).Sub(ulo[k], t.center[k])
			}
			// The tool must open the face, and its centre must not stand beyond b's near side: there the nearest
			// material to a point of b need not be on the face.
			if g.Sign() < 0 || g.Sign() == 0 && t.major != nil || h.Cmp(g) > 0 || new(big.Rat).Abs(h).Cmp(t.tube) >= 0 {
				continue
			}
			if found, ok := rimGapAt(t, k, g, h, ulo, uhi, blo, bhi); ok {
				return found, true
			}
		}
	}
	return pairkernel.Result{}, false
}

// rimGapAt reads the gap for the face of u across axis k. The opening there has radius w about the tool's axis (a ball),
// or is the ring of half width w about radius major (a torus). Every point of b stands g or more above the face, and the
// nearest material to it is on the face's rim or straight below it, so the gap is the hypotenuse of g and the margin by
// which b's footprint stays inside the opening.
func rimGapAt(t roundTool, k int, g, h *big.Rat, ulo, uhi, blo, bhi [3]*big.Rat) (pairkernel.Result, bool) {
	width2 := new(big.Rat).Sub(square(t.tube), square(h))
	w, ok := proofbound.IntervalSqrt(pointInterval(width2))
	if !ok {
		return pairkernel.Result{}, false
	}
	outer := w.Hi
	if t.major != nil {
		outer = new(big.Rat).Add(t.major, w.Hi)
	}
	near, far := new(big.Rat), new(big.Rat)
	for i := range 3 {
		if i == k {
			continue
		}
		// b's footprint lies on the face, and the whole opening lies strictly inside it.
		if blo[i].Cmp(ulo[i]) < 0 || bhi[i].Cmp(uhi[i]) > 0 ||
			new(big.Rat).Sub(t.center[i], outer).Cmp(ulo[i]) <= 0 || new(big.Rat).Add(t.center[i], outer).Cmp(uhi[i]) >= 0 {
			return pairkernel.Result{}, false
		}
		low, high := new(big.Rat).Sub(blo[i], t.center[i]), new(big.Rat).Sub(t.center[i], bhi[i])
		if low.Sign() > 0 {
			near.Add(near, square(low))
		}
		if high.Sign() > 0 {
			near.Add(near, square(high))
		}
		reach := new(big.Rat).Abs(low)
		if other := new(big.Rat).Abs(high); other.Cmp(reach) > 0 {
			reach = other
		}
		far.Add(far, square(reach))
	}
	if g.Sign() == 0 {
		// A farthest footprint corner on or outside the opening is a common point.
		if far.Cmp(width2) >= 0 {
			return pairkernel.Result{Verdict: boundaryaudit.PairTouching, Exact: true}, true
		}
		return pairkernel.Result{}, false
	}
	rmin, okMin := proofbound.IntervalSqrt(pointInterval(near))
	rmax, okMax := proofbound.IntervalSqrt(pointInterval(far))
	if !okMin || !okMax {
		return pairkernel.Result{}, false
	}
	// lo and hi enclose the margin: the radius less b's farthest reach for a ball, and for a ring the lesser of the
	// distances to its two edges.
	lo, hi := new(big.Rat).Sub(w.Lo, rmax.Hi), new(big.Rat).Sub(w.Hi, rmax.Lo)
	if t.major != nil {
		lo.Add(lo, t.major)
		hi.Add(hi, t.major)
		inLo := new(big.Rat).Add(new(big.Rat).Sub(rmin.Lo, t.major), w.Lo)
		inHi := new(big.Rat).Add(new(big.Rat).Sub(rmin.Hi, t.major), w.Hi)
		if inLo.Cmp(lo) < 0 {
			lo = inLo
		}
		if inHi.Cmp(hi) < 0 {
			hi = inHi
		}
	}
	if lo.Sign() < 0 {
		lo = new(big.Rat)
	}
	if hi.Sign() < 0 {
		hi = new(big.Rat)
	}
	down := proofbound.RatSqrtDown(new(big.Rat).Add(square(lo), square(g)))
	up := proofbound.RatSqrtUp(new(big.Rat).Add(square(hi), square(g)))
	if proofbound.IsNonFinite(down) || proofbound.IsNonFinite(up) {
		return pairkernel.Result{}, false
	}
	return pairkernel.Result{Verdict: boundaryaudit.PairDisjoint, Lo: down, Hi: up, Exact: down == up}, true
}

// roundToolOf reads a full, unmoved Revolve about a coordinate direction, drawn on a frame of exact coordinate
// directions, whose meridian is a half disk on the axis (a ball) or a whole circle clear of it (a ring torus), every
// number taken exactly from its record.
func roundToolOf(tool *topo.Body) (roundTool, bool) {
	rp, ok := tool.Payload.(revolveplan.Payload)
	if !ok || !rp.Full || rp.SurfaceResult || rp.OutlineDelta() != 0 || rp.OriginRest != (r3.Vec{}) ||
		rp.Xform != r3.Identity() || len(rp.Profile.Holes) != 0 {
		return roundTool{}, false
	}
	ax := rp.Ax
	if ax.AUBound != 0 || ax.AVBound != 0 || ax.DUBound != 0 || ax.DVBound != 0 ||
		math.Abs(ax.DU)+math.Abs(ax.DV) != 1 || (ax.DU != 0 && ax.DV != 0) {
		return roundTool{}, false
	}
	origin, u, v := ratVec(rp.Frame.Origin()), ratVec(rp.Frame.U()), ratVec(rp.Frame.V())
	// A meridian basis that is unit only to rounding scales every radius the record holds.
	if !unitAxis(u) || !unitAxis(v) {
		return roundTool{}, false
	}
	du, dv := ratOf(ax.DU), ratOf(ax.DV)
	// across is how far a meridian point stands from the axis, signed.
	across := func(p sectionrecord.Point2) *big.Rat {
		x := new(big.Rat).Mul(new(big.Rat).Sub(ratOf(p.U), ratOf(ax.AU)), dv)
		return x.Sub(x, new(big.Rat).Mul(new(big.Rat).Sub(ratOf(p.V), ratOf(ax.AV)), du))
	}
	out := roundTool{axis: -1}
	var center sectionrecord.Point2
	switch segs := rp.Profile.Outer.Segments; len(segs) {
	case 1:
		c, ok := segs[0].(sectionrecord.CircleSeg)
		if !ok || !wholeRange(c.TStart, c.TEnd) {
			return roundTool{}, false
		}
		center, out.tube = c.Center, extent.ExactConversion(c.Radius, units.Millimeter)
		if out.tube == nil {
			return roundTool{}, false
		}
		out.major = new(big.Rat).Abs(across(center))
		if out.major.Cmp(out.tube) <= 0 {
			return roundTool{}, false
		}
	case 2:
		arc, line, ok := halfDisk(segs)
		if !ok || across(arc.Center).Sign() != 0 || across(arc.Start).Sign() != 0 || across(arc.End).Sign() != 0 ||
			(line.Start != arc.End || line.End != arc.Start) && (line.Start != arc.Start || line.End != arc.End) {
			return roundTool{}, false
		}
		center = arc.Center
		// Both ends stand on the axis, on opposite sides of the centre and the same exact distance from it.
		su, sv := new(big.Rat).Sub(ratOf(arc.Start.U), ratOf(center.U)), new(big.Rat).Sub(ratOf(arc.Start.V), ratOf(center.V))
		eu, ev := new(big.Rat).Sub(ratOf(arc.End.U), ratOf(center.U)), new(big.Rat).Sub(ratOf(arc.End.V), ratOf(center.V))
		if su.Cmp(eu.Neg(eu)) != 0 || sv.Cmp(ev.Neg(ev)) != 0 || (su.Sign() != 0 && sv.Sign() != 0) {
			return roundTool{}, false
		}
		out.tube = su.Abs(su.Add(su, sv))
	default:
		return roundTool{}, false
	}
	// A torus centres on the foot of the circle's centre on the axis.
	cu, cv := ratOf(center.U), ratOf(center.V)
	if out.major != nil {
		x := across(center)
		cu.Sub(cu, new(big.Rat).Mul(x, dv))
		cv.Add(cv, new(big.Rat).Mul(x, du))
	}
	for i := range 3 {
		out.center[i] = new(big.Rat).Add(origin[i], new(big.Rat).Mul(cu, u[i]))
		out.center[i].Add(out.center[i], new(big.Rat).Mul(cv, v[i]))
		dir := new(big.Rat).Add(new(big.Rat).Mul(du, u[i]), new(big.Rat).Mul(dv, v[i]))
		if dir.Sign() != 0 {
			if dir.Abs(dir).Cmp(big.NewRat(1, 1)) != 0 || out.axis >= 0 {
				return roundTool{}, false
			}
			out.axis = i
		}
	}
	return out, out.axis >= 0 && out.tube.Sign() > 0
}

// halfDisk splits a two-segment loop into its whole arc and its whole line.
func halfDisk(segs []sectionrecord.CurveSegment) (sectionrecord.ArcSeg, sectionrecord.LineSeg, bool) {
	var arc sectionrecord.ArcSeg
	var line sectionrecord.LineSeg
	arcs, lines := 0, 0
	for _, s := range segs {
		switch s := s.(type) {
		case sectionrecord.ArcSeg:
			arc, arcs = s, arcs+1
		case sectionrecord.LineSeg:
			line, lines = s, lines+1
		}
	}
	whole := wholeRange(arc.TStart, arc.TEnd) && wholeRange(line.TStart, line.TEnd)
	return arc, line, arcs == 1 && lines == 1 && whole
}

// wholeRange reports that a segment runs over its whole carrier, in either direction.
func wholeRange(start, end float64) bool { return start == 0 && end == 1 || start == 1 && end == 0 }

// unitAxis reports that v is exactly a coordinate direction or its opposite.
func unitAxis(v [3]*big.Rat) bool {
	set := 0
	for _, c := range v {
		if c.Sign() == 0 {
			continue
		}
		if new(big.Rat).Abs(c).Cmp(big.NewRat(1, 1)) != 0 {
			return false
		}
		set++
	}
	return set == 1
}

func square(x *big.Rat) *big.Rat { return new(big.Rat).Mul(x, x) }

func pointInterval(x *big.Rat) proofbound.RatInterval { return proofbound.Interval(x, x) }
