package linkage

import (
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/motionbound"
	"github.com/lestrrat-3d/decad/internal/motionengine"
	"github.com/lestrrat-3d/decad/internal/pair/diskrect"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// This file prepares a joint box's disk-and-rectangle pairs once per call and
// reads them at each cell's centre (agent-docs/linkage-check-design.md §5.10).

// centrePair is one pair the box reads from its records: the two prisms at
// rest and the turns that carry the disk's centre into the rectangle's frame,
// in the order they apply.
type centrePair struct {
	shapes *motionengine.DiskRect
	turns  []centreTurn
}

// centreTurn is one revolute joint on the mover's path as a planar turn.
// against marks a turn by the joint's negative angle about the plane's own
// normal: the joint's axis points against it, or the turn undoes the joint.
type centreTurn struct {
	joint   int
	pivot   diskrect.Point
	against bool
	// halfSpan is an upper bound on half the joint's span over the box, nil
	// when no float bounds it. reach is a lower bound on the same.
	halfSpan, reach *big.Rat
}

// prepareCentres reads every undeclared pair of a mover and a static body into
// a centrePair where both records and every moving joint on the mover's path
// admit one. A closed loop's box prepares none.
func (b *boxRun[B]) prepareCentres() {
	if len(b.dr.spec.loops) > 0 {
		return
	}
	r := b.run
	b.centres = make(map[[2]int]*centrePair)
	for i := range r.Movers {
		for k, pair := range r.Pairs[i] {
			if pair.Other >= 0 || pair.Declared || !pair.Evaluated() {
				continue
			}
			if p, ok := b.prepareCentre(i, k); ok {
				b.centres[[2]int{i, k}] = p
			}
		}
	}
}

func (b *boxRun[B]) prepareCentre(i, k int) (*centrePair, bool) {
	r, spec := b.run, b.dr.spec
	shapes, ok := motionengine.ReadDiskRect(r.Movers[i].Body, r.Partner(i, k))
	if !ok {
		return nil, false
	}
	p := &centrePair{shapes: shapes}
	for _, j := range b.dr.bounds[r.Movers[i].Group].Path {
		jt := spec.joints[j]
		if heldAtZeroJoint(jt) {
			continue
		}
		sense, ok := jointSense(b.dr.frames[j], shapes.Axis)
		if !jt.revolute || !ok || len(jt.points) != 2 {
			return nil, false
		}
		upper, reach := halfSpans(jt.points[0], jt.points[1])
		u, v := motionengine.PlaneAxes(shapes.Axis)
		centre := [3]float64{jt.center.X, jt.center.Y, jt.center.Z}
		p.turns = append(p.turns, centreTurn{
			joint: j,
			pivot: diskrect.Point{intervaljet.Point(centre[u]), intervaljet.Point(centre[v])},
			// The link's pose applies its own joint first and the ground's
			// last. A moving disk takes the pose, and a disk seen from a
			// moving rectangle its inverse.
			against:  (sense < 0) == shapes.DiskMoves,
			halfSpan: upper,
			reach:    reach,
		})
	}
	if shapes.DiskMoves {
		slices.Reverse(p.turns)
	}
	return p, len(p.turns) > 0
}

// halfSpans bounds half the angle between two joint values from above and below
// by floats, so that a cell's share of either stays cheap. The upper is nil
// when it overflows; two finite ends may lie more than the largest float
// apart, so the halving comes first. The two differ by more than rounding when
// one end is stated in degrees and the other in radians: the upper adds the
// parts' magnitudes, and the lower reads their signed sum, in which they may
// cancel.
func halfSpans(from, to motionbound.MotionParam) (*big.Rat, *big.Rat) {
	half := big.NewRat(1, 2)
	upper := from.SpanUpper(to)
	turn, base := new(big.Rat).Sub(to.Turn, from.Turn), new(big.Rat).Sub(to.Base, from.Base)
	step := proofbound.IntervalAdd(proofbound.IntervalScale(proofbound.TwoPiInterval(), turn), proofbound.PointInterval(base))
	lower := new(big.Rat)
	switch {
	case step.Lo.Sign() > 0:
		lower.Set(step.Lo)
	case step.Hi.Sign() < 0:
		lower.Neg(step.Hi)
	}
	reach := proofarith.FloatRat(proofbound.RatFloatDown(lower.Mul(lower, half)))
	if reach == nil {
		reach = new(big.Rat)
	}
	return proofarith.FloatRat(proofbound.RatFloatUp(upper.Mul(upper, half))), reach
}

// jointSense is the sign of the joint's axis along the coordinate axis; ok is
// false unless the two are exactly parallel.
func jointSense(f motionbound.MotionFrame, axis int) (int, bool) {
	u, v := motionengine.PlaneAxes(axis)
	if f.Axis[u].Sign() != 0 || f.Axis[v].Sign() != 0 {
		return 0, false
	}
	return f.Axis[axis].Sign(), true
}

// centreSource answers the engine for one cell's centre. It lives for the one
// evaluation.
type centreSource[B comparable] struct {
	box    *boxRun[B]
	params []motionbound.MotionParam
	sinCos map[int]jointSinCos
}

// jointSinCos encloses a joint's sine and cosine at a centre; exact marks a
// whole number of quarter turns.
type jointSinCos struct {
	sin, cos intervaljet.Interval
	exact    bool
}

func (c *centreSource[B]) Ideals() []motionbound.IdealPose {
	return idealPosesOf(c.box.dr.spec, c.box.dr.frames, c.params)
}

func (c *centreSource[B]) ReadPair(i, k int) (motionengine.CentreReading, bool) {
	p, ok := c.box.centres[[2]int{i, k}]
	if !ok {
		return motionengine.CentreReading{}, false
	}
	turns, exact := c.turnsOf(p)
	// Every joint at whole quarter turns may leave the pair exact, and only
	// the general procedure publishes an exact reading.
	if exact {
		return motionengine.CentreReading{}, false
	}
	return p.shapes.Read(turns, c.box.run.Cfg.Rel)
}

// turnsOf is the pair's planar turns at the centre, and whether every one is a
// whole number of quarter turns.
func (c *centreSource[B]) turnsOf(p *centrePair) ([]diskrect.Turn, bool) {
	turns := make([]diskrect.Turn, len(p.turns))
	exact := true
	for n, t := range p.turns {
		at := c.at(t.joint)
		exact = exact && at.exact
		turns[n] = diskrect.Turn{Pivot: t.pivot, Sin: at.sin, Cos: at.cos}
		if t.against {
			turns[n].Sin = at.sin.Neg()
		}
	}
	return turns, exact
}

// cellOverlaps reports that pair k of mover i, read from its records, overlaps
// at every configuration of the cell c is the centre of.
func (c *centreSource[B]) cellOverlaps(cell *boxCell[B], i, k int) bool {
	if c == nil {
		return false
	}
	p, ok := c.box.centres[[2]int{i, k}]
	if !ok {
		return false
	}
	half, ok := cellHalves(cell, p)
	if !ok {
		return false
	}
	turns, _ := c.turnsOf(p)
	return p.shapes.CellOverlaps(turns, half)
}

// diskGap is a proven lower bound on a disk and rectangle pair's gap over a
// cell, zero when none is proven positive, with each axis's share of its
// defect. meets reports that the gap is proven zero somewhere in the cell.
type diskGap struct {
	lower  *big.Rat
	shares map[int]*big.Rat
	meets  bool
}

// cellGap is pair k of mover i's own bound over the cell, nil for a pair not
// read from its records.
func (c *centreSource[B]) cellGap(cell *boxCell[B], i, k int) *diskGap {
	if c == nil {
		return nil
	}
	p, ok := c.box.centres[[2]int{i, k}]
	if !ok {
		return nil
	}
	half, ok := cellHalves(cell, p)
	if !ok {
		return nil
	}
	turns, _ := c.turnsOf(p)
	read, ok := p.shapes.CellGap(turns, half, cellReach(cell, p))
	if !ok {
		return nil
	}
	gap := &diskGap{lower: proofarith.FloatRat(read.Lower), shares: make(map[int]*big.Rat, len(read.Shares)), meets: read.Meets}
	for n, share := range read.Shares {
		gap.shares[p.turns[n].joint] = proofarith.FloatRat(share)
	}
	return gap
}

// cellHalves is, per turn, an upper bound on half its joint's span across the
// cell: the joint runs evenly over its range, so the cell takes its fraction.
// ok is false when a joint's span has no float bound.
func cellHalves[B comparable](cell *boxCell[B], p *centrePair) ([]float64, bool) {
	half := make([]float64, len(p.turns))
	for n, t := range p.turns {
		if t.halfSpan == nil {
			return nil, false
		}
		width := new(big.Rat).Sub(cell.hi[t.joint], cell.lo[t.joint])
		half[n] = proofbound.RatFloatUp(width.Mul(width, t.halfSpan))
	}
	return half, true
}

// cellReach is, per turn, a lower bound on the same half span: the cell holds
// every configuration within it of the centre.
func cellReach[B comparable](cell *boxCell[B], p *centrePair) []float64 {
	reach := make([]float64, len(p.turns))
	for n, t := range p.turns {
		width := new(big.Rat).Sub(cell.hi[t.joint], cell.lo[t.joint])
		reach[n] = proofbound.RatFloatDown(width.Mul(width, t.reach))
	}
	return reach
}

// at encloses joint j's sine and cosine at the centre, once per centre.
func (c *centreSource[B]) at(j int) jointSinCos {
	if got, ok := c.sinCos[j]; ok {
		return got
	}
	sin, cos := motionbound.ParamSinCos(c.params[j])
	got := jointSinCos{
		sin: diskrect.OfRat(sin.Lo, sin.Hi), cos: diskrect.OfRat(cos.Lo, cos.Hi),
		exact: sin.Lo.Cmp(sin.Hi) == 0 && cos.Lo.Cmp(cos.Hi) == 0,
	}
	if c.sinCos == nil {
		c.sinCos = make(map[int]jointSinCos)
	}
	c.sinCos[j] = got
	return got
}
