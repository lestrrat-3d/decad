package pointquery

import (
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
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

// PrismPairGap encloses the least distance between the solids of two prisms that share a placement and a sketch plane's
// directions, their origins apart along the normal alone. ok is false where either record is not of that kind, where
// the distance is not proven positive, and where the two touch or share volume.
func PrismPairGap(ctx context.Context, a, b prismrecord.Payload) (lo, hi float64, ok bool, err error) {
	shift, ok := sharedPlane(a, b)
	if !ok {
		return 0, 0, false, ctx.Err()
	}
	budget := proofbound.NewWorkBudget(ctx)
	x, ok, err := readSide(budget, a)
	if err != nil || !ok {
		return 0, 0, false, err
	}
	y, ok, err := readSide(budget, b)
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
		if !apart {
			flat = intervaljet.Point(0)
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

func readSide(budget *proofbound.WorkBudget, pp prismrecord.Payload) (sectionSide, bool, error) {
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

// sectionGap reads two sections in one plane. apart reports that they share no point, and flat then encloses their
// distance. Without apart they share area. ok is false where neither is proven, as where the outlines meet.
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
		return flat, false, false, nil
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
	flat = intervaljet.Interval{Lo: intervaljet.Down(least.lo - margin), Hi: intervaljet.Up(least.hi + margin)}
	return flat, !inside, true, nil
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
