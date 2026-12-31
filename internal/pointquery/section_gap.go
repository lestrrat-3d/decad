package pointquery

import (
	"cmp"
	"context"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// This file reads the gap between two prisms on one direction off their records, outline against outline, without a mesh
// (agent-docs/interference-design.md §3.6).

// maxOutlinePairs caps the pairs of pieces one reading compares.
const maxOutlinePairs = 4096

// outlinePiece is one piece of an outline: a segment from a to b, or an arc, which is the whole circle where full.
type outlinePiece struct {
	line   bool
	a, b   planePoint
	arc    ringArc
	full   bool
	radius intervaljet.Interval
}

// sectionSide is a prism record read for this route. margin bounds how far the section it denotes lies from rings.
type sectionSide struct {
	rings  profileRing
	pieces []outlinePiece
	margin float64
	z0, z1 *big.Rat
	z0Off  float64
	z1Off  float64
}

// PrismPairGap encloses the least distance between two prisms with equal placement bases and sketch axes.
// It answers when the outlines and levels prove a positive gap.
func PrismPairGap(ctx context.Context, a, b prismrecord.Payload) (lo, hi float64, ok bool, err error) {
	shift, ok := sharedPlane(a, b)
	var across *prismplacement.InPlaneShift
	if !ok && a.Xform != b.Xform {
		across, shift, ok = prismplacement.SharedTranslation(a.PlacementOperand(), b.PlacementOperand())
	}
	if !ok {
		return 0, 0, false, ctx.Err()
	}
	budget := proofbound.NewWorkBudget(ctx)
	x, ok, err := readSide(budget, a, nil)
	if err != nil || !ok {
		return 0, 0, false, err
	}
	y, ok, err := readSide(budget, b, across)
	if err != nil || !ok {
		return 0, 0, false, err
	}
	stretch, ok := prismMap(a.Frame, a.Xform)
	if !ok {
		return 0, 0, false, nil
	}
	flat, apart, ok, err := sectionGap(budget, x, y)
	if err != nil || !ok {
		return 0, 0, false, err
	}
	// The heights lie apart where one starts above the other's end.
	above := intervaljet.Interval{Lo: -x.z1Off - y.z0Off, Hi: x.z1Off + y.z0Off}.
		Add(nearRat(new(big.Rat).Sub(new(big.Rat).Add(y.z0, shift), x.z1)))
	below := intervaljet.Interval{Lo: -y.z1Off - x.z0Off, Hi: y.z1Off + x.z0Off}.
		Add(nearRat(new(big.Rat).Sub(x.z0, new(big.Rat).Add(y.z1, shift))))
	var gap intervaljet.Interval
	switch {
	case above.Lo > 0 || below.Lo > 0:
		rise := above
		if below.Lo > 0 {
			rise = below
		}
		// Outlines that may meet are read only where their nearest points add nothing to speak of to the rise; a
		// wider reading would stand in the way of a later route's narrower one.
		if !apart && flat.Hi > rise.Lo*0x1p-20 {
			return 0, 0, false, nil
		}
		if gap, ok = rise.Sq().Add(flat.Sq()).Sqrt(); !ok {
			return 0, 0, false, nil
		}
	case above.Hi < 0 && below.Hi < 0 && apart:
		gap = flat
	default:
		return 0, 0, false, nil
	}
	gap = gap.Mul(intervaljet.Point(1).Add(intervaljet.Interval{Lo: -stretch.stretch, Hi: stretch.stretch}))
	return gap.Lo, gap.Hi, gap.FiniteOrdered() && gap.Lo > 0, nil
}

// sharedPlane reports that b's section coordinates are a's, and returns how far b's origin lies along the normal.
func sharedPlane(a, b prismrecord.Payload) (*big.Rat, bool) {
	if a.Xform != b.Xform || a.Frame.U() != b.Frame.U() || a.Frame.V() != b.Frame.V() {
		return nil, false
	}
	d := ratVec{}
	from, to := exactVec(a.Frame.Origin()), exactVec(b.Frame.Origin())
	if !finiteRatVec(from) || !finiteRatVec(to) {
		return nil, false
	}
	for i := range d {
		d[i] = new(big.Rat).Sub(to[i], from[i])
	}
	if d[0].Sign() == 0 && d[1].Sign() == 0 && d[2].Sign() == 0 {
		return new(big.Rat), true
	}
	// Only a normal along a world axis states the offset exactly.
	n := exactVec(a.Frame.N())
	if !finiteRatVec(n) || dot(n, n).Cmp(big.NewRat(1, 1)) != 0 {
		return nil, false
	}
	along := dot(d, n)
	for i := range d {
		if new(big.Rat).Mul(along, n[i]).Cmp(d[i]) != 0 {
			return nil, false
		}
	}
	return along, true
}

func readSide(budget *proofbound.WorkBudget, pp prismrecord.Payload, shift *prismplacement.InPlaneShift) (sectionSide, bool, error) {
	var out sectionSide
	delta := proof.FloatRat(pp.SectionDelta)
	if delta == nil || delta.Sign() < 0 || pp.SurfaceResult || pp.Rounded != nil ||
		!(pp.Z0Delta >= 0) || !(pp.Z1Delta >= 0) {
		return out, false, nil
	}
	out.z0, out.z1 = pp.DenotedZ0(), pp.DenotedZ1()
	out.z0Off, out.z1Off = pp.Z0Delta, pp.Z1Delta
	if out.z0 == nil || out.z1 == nil || out.z0.Cmp(out.z1) >= 0 {
		return out, false, nil
	}
	ends := &circleEnds{off: new(big.Rat)}
	loops := append([]sectionrecord.LoopRecord{pp.Profile.Outer}, pp.Profile.Holes...)
	for i, loop := range loops {
		ring, ok, err := readRingWith(budget, loop, ends)
		if err != nil || !ok || (ring.circle != nil && ring.circle.radiusSquared == nil) {
			return out, false, err
		}
		if shift != nil && (shift.U.Sign() != 0 || shift.V.Sign() != 0) {
			if _, err := budget.StepN(1 + uint64(len(ring.edges)) + uint64(len(ring.arcs))); err != nil {
				return out, false, err
			}
			shiftGapRing(&ring, shift)
		}
		if i == 0 {
			out.rings.outer = ring
		} else {
			out.rings.holes = append(out.rings.holes, ring)
		}
		pieces, ok := ringPieces(ring)
		if !ok {
			return out, false, nil
		}
		out.pieces = append(out.pieces, pieces...)
	}
	inset, err := pp.InsetSection(budget)
	if err != nil {
		return out, false, err
	}
	if inset != nil {
		// A shelled tube holds its cavity apart from the section displacement.
		cavity := proof.FloatRat(inset.LocalBound())
		if cavity == nil {
			return out, false, nil
		}
		delta.Add(delta, cavity)
	}
	margin := nearRat(new(big.Rat).Add(delta, ends.off))
	out.margin = margin.Hi
	return out, true, nil
}

// shiftGapRing translates a freshly read ring. Each shifted rational point is
// enclosed outward when kept, and the translation preserves the circle radii.
func shiftGapRing(ring *loopRing, by *prismplacement.InPlaneShift) {
	shift := func(p planePoint) planePoint {
		return (planePoint{u: new(big.Rat).Add(p.u, by.U), v: new(big.Rat).Add(p.v, by.V)}).kept()
	}
	if ring.circle != nil {
		ring.circle.center = shift(ring.circle.center)
	}
	for i := range ring.edges {
		edge := &ring.edges[i]
		edge.from, edge.to = shift(edge.from), shift(edge.to)
	}
	for i := range ring.arcs {
		arc := &ring.arcs[i]
		arc.center, arc.start, arc.end = shift(arc.center), shift(arc.start), shift(arc.end)
	}
}

// ringPieces lists the pieces of a ring's outline, the chords that stand in for its arcs left out.
func ringPieces(ring loopRing) ([]outlinePiece, bool) {
	arcPiece := func(a ringArc, full bool) (outlinePiece, bool) {
		radius, ok := a.near.Sqrt()
		return outlinePiece{arc: a, full: full, radius: radius}, ok
	}
	if ring.circle != nil {
		p, ok := arcPiece(ringArc{disk: *ring.circle}, true)
		return []outlinePiece{p}, ok
	}
	var out []outlinePiece
	for _, a := range ring.arcs {
		p, ok := arcPiece(a, false)
		if !ok {
			return nil, false
		}
		out = append(out, p)
	}
	for _, edge := range ring.edges {
		if !edge.chord {
			out = append(out, outlinePiece{line: true, a: edge.from, b: edge.to})
		}
	}
	return out, true
}

// sectionGap reads two sections in one plane. flat encloses their distance, and apart reports that they share no point.
// Without apart, flat is zero where they share area and runs from zero where the outlines may meet.
func sectionGap(budget *proofbound.WorkBudget, x, y sectionSide) (flat intervaljet.Interval, apart, ok bool, err error) {
	if len(x.pieces)*len(y.pieces) > maxOutlinePairs {
		return flat, false, false, nil
	}
	least := outlineDistance{lo: math.Inf(1), hi: math.Inf(1)}
	for _, p := range x.pieces {
		if err := budget.Step(); err != nil {
			return flat, false, false, err
		}
		for _, q := range y.pieces {
			least.pieces(p, q)
		}
	}
	margin := intervaljet.Up(x.margin + y.margin)
	if !(least.lo > margin) {
		// Outlines that may meet still hold two points this close, which is all that heights apart need.
		return intervaljet.Interval{Hi: intervaljet.Up(least.hi + margin)}, false, true, nil
	}
	// The outlines are apart, so the sections share area exactly where a loop of one runs inside the other.
	inside := false
	for _, pair := range [2][2]sectionSide{{x, y}, {y, x}} {
		for _, ring := range append([]loopRing{pair[0].rings.outer}, pair[0].rings.holes...) {
			q, ok := ringPoint(ring)
			if !ok {
				return flat, false, false, nil
			}
			class, err := pair[1].rings.locateRounded(budget, &q)
			if err != nil || q.uncertain || (class != regionInside && class != regionOutside) {
				return flat, false, false, err
			}
			inside = inside || class == regionInside
		}
	}
	if inside {
		return intervaljet.Point(0), false, true, nil
	}
	flat = intervaljet.Interval{Lo: intervaljet.Down(least.lo - margin), Hi: intervaljet.Up(least.hi + margin)}
	return flat, true, true, nil
}

// OutlinesClear proves that no two of the outlines that loops denote meet. displacement bounds how far each may lie from
// its record, so the recorded gap of a pair must exceed twice that, plus what the arcs' ends are read to. It does not say
// whether one outline runs inside another. false proves nothing.
func OutlinesClear(budget *proofbound.WorkBudget, loops []sectionrecord.LoopRecord, displacement float64) (bool, error) {
	delta := proof.FloatRat(displacement)
	if delta == nil || delta.Sign() < 0 {
		return false, nil
	}
	type outline struct {
		pieces []outlinePiece
		u, v   intervaljet.Interval
	}
	outlines := make([]outline, len(loops))
	ends := &circleEnds{off: new(big.Rat), restate: true}
	for i, loop := range loops {
		ring, ok, err := readRingWith(budget, loop, ends)
		if err != nil || !ok || (ring.circle != nil && ring.circle.radiusSquared == nil) {
			return false, err
		}
		pieces, ok := ringPieces(ring)
		if !ok || len(pieces) == 0 {
			return false, nil
		}
		out := outline{pieces: pieces}
		out.u, out.v = pieces[0].box()
		for _, p := range pieces[1:] {
			u, v := p.box()
			out.u, out.v = between(out.u, u), between(out.v, v)
		}
		if !out.u.FiniteOrdered() || !out.v.FiniteOrdered() {
			return false, nil
		}
		outlines[i] = out
	}
	reach := nearRat(delta.Add(delta, ends.off)).Hi
	need := intervaljet.Up(reach + reach)
	slices.SortFunc(outlines, func(a, b outline) int { return cmp.Compare(a.u.Lo, b.u.Lo) })
	for i, x := range outlines {
		for _, y := range outlines[i+1:] {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if intervaljet.Down(y.u.Lo-x.u.Hi) > need {
				break // every later outline starts farther along U
			}
			if intervaljet.Down(y.v.Lo-x.v.Hi) > need || intervaljet.Down(x.v.Lo-y.v.Hi) > need {
				continue
			}
			least := outlineDistance{lo: math.Inf(1), hi: math.Inf(1)}
			for _, p := range x.pieces {
				if _, err := budget.StepN(uint64(len(y.pieces))); err != nil {
					return false, err
				}
				for _, q := range y.pieces {
					least.pieces(p, q)
				}
			}
			if !(least.lo > need) {
				return false, nil
			}
		}
	}
	return true, nil
}

// ringPoint encloses one point of the ring's outline.
func ringPoint(ring loopRing) (roundedPoint, bool) {
	if c := ring.circle; c != nil {
		radius, ok := c.near.Sqrt()
		return roundedPoint{u: c.center.near.u.Add(radius), v: c.center.near.v}, ok
	}
	for _, edge := range ring.edges {
		if edge.from.near != nil {
			return roundedPoint{u: edge.from.near.u, v: edge.from.near.v}, true
		}
	}
	return roundedPoint{}, false
}
