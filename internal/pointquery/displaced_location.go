package pointquery

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/units"
)

// displacedReading is a prism record whose section lies within margin of the recorded one, with exact levels
// (agent-docs/point-containment-design.md §7.7). Every boundary point of the denoted section is within margin of the
// recorded outline, so a point farther than that from the whole outline has the recorded outline's answer. A nearer
// one is undecided.
type displacedReading struct {
	into   partMap
	z0, z1 level
	rings  profileRing
	// margin is the section displacement plus how far the ends read for the outline may lie from its own.
	margin *big.Rat
}

// readDisplacedPrism reads pp, a record with a stated section displacement, or returns unread.
func readDisplacedPrism(budget *proofbound.WorkBudget, pp prismrecord.Payload) (reading, error) {
	delta := proof.FloatRat(pp.SectionDelta)
	if delta == nil || delta.Sign() <= 0 || pp.SurfaceResult || pp.Rounded != nil ||
		pp.Z0Delta < 0 || math.IsNaN(pp.Z0Delta) || math.IsInf(pp.Z0Delta, 0) ||
		pp.Z1Delta < 0 || math.IsNaN(pp.Z1Delta) || math.IsInf(pp.Z1Delta, 0) {
		return unread{}, nil
	}
	z0, z1 := pp.DenotedZ0(), pp.DenotedZ1()
	if z0 == nil || z1 == nil || z0.Cmp(z1) >= 0 {
		return unread{}, nil
	}
	into, ok := prismMap(pp.Frame, pp.Xform)
	if !ok {
		return unread{}, nil
	}
	ends := &circleEnds{off: new(big.Rat)}
	out := &displacedReading{into: into, z0: newLevel(z0), z1: newLevel(z1)}
	loops := append([]sectionrecord.LoopRecord{pp.Profile.Outer}, pp.Profile.Holes...)
	for i, loop := range loops {
		ring, ok, err := readRingWith(budget, loop, ends)
		if err != nil {
			return nil, err
		}
		if !ok || (ring.circle != nil && ring.circle.radiusSquared == nil) {
			return unread{}, nil
		}
		if i == 0 {
			out.rings.outer = ring
		} else {
			out.rings.holes = append(out.rings.holes, ring)
		}
	}
	out.margin = new(big.Rat).Add(delta, ends.off)
	return out, nil
}

// circleEnds reads the two ends of a cut circle, keeping in off the farthest one read may lie from its own.
type circleEnds struct{ off *big.Rat }

// arc is the part of a circle a fragment keeps: its ends at the middle of their enclosures.
func (c *circleEnds) arc(s sectionrecord.CircleSeg) (ringArc, bool) {
	center, ok := recordPoint(s.Center)
	radius := proof.FloatRat(s.Radius.Mag())
	from, to := proof.FloatRat(s.TStart), proof.FloatRat(s.TEnd)
	if !ok || s.Radius.Unit() != units.Millimeter || radius == nil || radius.Sign() <= 0 ||
		from == nil || to == nil || from.Cmp(to) == 0 {
		return ringArc{}, false
	}
	// The arc runs counter-clockwise from the lower turn to the higher one.
	sign := 1
	if from.Cmp(to) > 0 {
		from, to, sign = to, from, -1
	}
	if new(big.Rat).Sub(to, from).Cmp(big.NewRat(1, 1)) >= 0 {
		return ringArc{}, false
	}
	start, end := c.at(center, radius, from), c.at(center, radius, to)
	if start.equal(end) {
		return ringArc{}, false
	}
	d := newDisk(center, new(big.Rat).Mul(radius, radius))
	return ringArc{disk: d, start: start.kept(), end: end.kept(), sign: sign}, true
}

func (c *circleEnds) at(center planePoint, radius, turn *big.Rat) planePoint {
	sin, cos := proofbound.TurnSinCosInterval(turn)
	half := big.NewRat(1, 2)
	mid := func(at *big.Rat, unit proofbound.RatInterval) *big.Rat {
		m := new(big.Rat).Add(unit.Lo, unit.Hi)
		return m.Add(at, m.Mul(m.Mul(m, half), radius))
	}
	// The two half widths, times the radius, cover the distance from the middle to the end.
	off := new(big.Rat).Sub(cos.Hi, cos.Lo)
	off.Add(off, new(big.Rat).Sub(sin.Hi, sin.Lo))
	if off.Mul(off, radius); off.Cmp(c.off) > 0 {
		c.off = off
	}
	return planePoint{u: mid(center.u, cos), v: mid(center.v, sin)}
}

func (r *displacedReading) locate(budget *proofbound.WorkBudget, p *queryPoint) (Location, bool, error) {
	local := r.into.exact(p)
	lower, upper := local[2].Cmp(r.z0.z), local[2].Cmp(r.z1.z)
	if lower < 0 || upper > 0 {
		return Outside, true, nil
	}
	q := planePoint{u: local[0], v: local[1]}
	clear, err := r.farFrom(budget, q)
	if err != nil || !clear {
		return Undecided, false, err
	}
	class, err := r.rings.locate(budget, q)
	if err != nil {
		return Undecided, false, err
	}
	at := regionLocation(class)
	if at == Inside && (lower == 0 || upper == 0) {
		at = OnBoundary
	}
	return at, at != Undecided, nil
}

// clear reports that q lies farther than margin from every part of the recorded outline.
func (r *displacedReading) farFrom(budget *proofbound.WorkBudget, q planePoint) (bool, error) {
	for _, ring := range append([]loopRing{r.rings.outer}, r.rings.holes...) {
		if ring.circle != nil {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if !offCircle(*ring.circle, q, r.margin) {
				return false, nil
			}
			continue
		}
		for _, edge := range ring.edges {
			if err := budget.Step(); err != nil {
				return false, err
			}
			if !edge.chord && !offSegment(edge.from, edge.to, q, r.margin) {
				return false, nil
			}
		}
		for _, arc := range ring.arcs {
			if err := budget.Step(); err != nil {
				return false, err
			}
			// An arc lies on the closed right of its chord, so a point far to the left of it is off the arc.
			if !offCircle(arc.disk, q, r.margin) && !offLeft(arc.start, arc.end, q, r.margin) {
				return false, nil
			}
		}
	}
	return true, nil
}

// offCircle reports that q lies farther than m from d's circle.
func offCircle(d disk, q planePoint, m *big.Rat) bool {
	offset := q.sub(d.center)
	square := offset.dot(offset)
	// (R ± m)² = R² + m² ± 2Rm, so the two tests are square − R² − m² against ∓2Rm, squared.
	mm := new(big.Rat).Mul(m, m)
	gap := new(big.Rat).Sub(square, d.radiusSquared)
	gap.Sub(gap, mm)
	four := new(big.Rat).Mul(big.NewRat(4, 1), new(big.Rat).Mul(d.radiusSquared, mm))
	if new(big.Rat).Mul(gap, gap).Cmp(four) <= 0 {
		return false
	}
	// Beyond the outer circle, or within the inner one, which there is only when R > m.
	return gap.Sign() > 0 || d.radiusSquared.Cmp(mm) > 0
}

// offLeft reports that q lies farther than m to the left of the line a → b.
func offLeft(a, b, q planePoint, m *big.Rat) bool {
	along, off := b.sub(a), q.sub(a)
	cross := new(big.Rat).Sub(new(big.Rat).Mul(along.u, off.v), new(big.Rat).Mul(along.v, off.u))
	limit := new(big.Rat).Mul(new(big.Rat).Mul(m, m), along.dot(along))
	return cross.Sign() > 0 && new(big.Rat).Mul(cross, cross).Cmp(limit) > 0
}

// offSegment reports that q lies farther than m from the closed segment a → b.
func offSegment(a, b, q planePoint, m *big.Rat) bool {
	along, off := b.sub(a), q.sub(a)
	length, at := along.dot(along), off.dot(along)
	mm := new(big.Rat).Mul(m, m)
	switch {
	case at.Sign() <= 0:
		return off.dot(off).Cmp(mm) > 0
	case at.Cmp(length) >= 0:
		past := q.sub(b)
		return past.dot(past).Cmp(mm) > 0
	}
	cross := new(big.Rat).Sub(new(big.Rat).Mul(along.u, off.v), new(big.Rat).Mul(along.v, off.u))
	return new(big.Rat).Mul(cross, cross).Cmp(mm.Mul(mm, length)) > 0
}
