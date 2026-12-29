package motionengine

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/clearance/pairkernel"
	"github.com/lestrrat-3d/decad/internal/contactbox"
	"github.com/lestrrat-3d/decad/internal/contactround"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/motionbound"
	"github.com/lestrrat-3d/decad/internal/pair/diskrect"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/tolerance"
	"github.com/lestrrat-3d/decad/internal/topo"
	vocab "github.com/lestrrat-3d/decad/report"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// This file reads a disk prism against a rectangular prism at a joint box's
// centre straight from their records (agent-docs/linkage-check-design.md
// §5.10): no placed body, no pair kernel, and a claim about the ideal pose
// itself, so no pose deviation is charged.

// CentreSource is what a joint box supplies for one cell centre. A pose that
// has one leaves its groups' Ideals empty.
type CentreSource interface {
	// Ideals is every group's ideal pose, built when a pair first needs a
	// transient placement.
	Ideals() []motionbound.IdealPose
	// ReadPair reads pair k of mover i at the centre; ok is false when the
	// pair needs the general procedure.
	ReadPair(i, k int) (CentreReading, bool)
}

// CentreReading is a pair's proven answer at the ideal pose: a positive gap in
// [Lo, Hi], or a positive overlap volume.
type CentreReading struct {
	Overlap bool
	Lo, Hi  float64
	Volume  vocab.Measurement
}

// readCentre publishes pair k of mover i from the pose's centre source, and
// reports whether it did.
func (r *Run) readCentre(mp *Pose, i, k int) (bool, error) {
	if mp.Centre == nil || r.Pairs[i][k].Declared {
		return false, nil
	}
	if err := r.Ctx.Err(); err != nil {
		return false, err
	}
	reading, ok := mp.Centre.ReadPair(i, k)
	if !ok {
		return false, nil
	}
	if reading.Overlap {
		r.publishCollision(mp, i, k, reading.Volume, nil)
	} else {
		r.recordGap(mp, i, k, pairkernel.Result{Lo: reading.Lo, Hi: reading.Hi}, 0, 0)
	}
	return true, nil
}

// DiskRect is a full disk prism and a rectangular prism with one cardinal
// axis, in the plane across it, as both stand at rest.
type DiskRect struct {
	// Axis is the coordinate axis both prisms run along.
	Axis int
	// DiskMoves reports that the mover is the disk prism. Otherwise the
	// rectangular prism moves.
	DiskMoves bool
	centre    diskrect.Point
	radius    float64
	rect      diskrect.Rect
	height    intervaljet.Interval // the axial overlap; zero when there is none
	apart     intervaljet.Interval // the axial gap; zero when there is none
	extent    float64              // an upper bound on the sum of the bodies' diameters
}

// PlaneAxes are the two coordinate axes across axis, in the order that makes a
// positive turn about it carry the first toward the second.
func PlaneAxes(axis int) (int, int) { return (axis + 1) % 3, (axis + 2) % 3 }

// ReadDiskRect admits a mover and its static partner from their records: one a
// prism over one full circle, the other a prism over one axis-aligned
// rectangle, each with no displacement, a cardinal frame and a placement that
// permutes and signs the axes.
func ReadDiskRect(mover, partner *topo.Body) (*DiskRect, bool) {
	disk, block := mover, partner
	cylinder, ok := contactround.CylinderAtPose(disk, r3.Identity())
	if !ok {
		disk, block = partner, mover
		if cylinder, ok = contactround.CylinderAtPose(disk, r3.Identity()); !ok {
			return nil, false
		}
	}
	if _, isPrism := disk.Payload.(prismrecord.Payload); !isPrism {
		return nil, false
	}
	box, ok := contactbox.SourceBoxAtPose(block, r3.Identity())
	if !ok {
		return nil, false
	}
	rat := func(d proofarith.Dyadic) *big.Rat { return d.Rat() }
	half := big.NewRat(1, 2)
	p := &DiskRect{Axis: cylinder.Axis, DiskMoves: disk == mover}
	u, v := PlaneAxes(p.Axis)
	for n, axis := range [2]int{u, v} {
		// The cylinder's exact box is the recorded centre widened by the
		// recorded radius on both axes across it.
		lo, hi := rat(cylinder.Box.Lo[axis]), rat(cylinder.Box.Hi[axis])
		mid := new(big.Rat).Add(lo, hi)
		mid.Mul(mid, half)
		p.centre[n] = diskrect.OfRat(mid, mid)
		radius := new(big.Rat).Sub(hi, lo)
		radius.Mul(radius, half)
		if p.radius = proofbound.RatFloatDown(radius); p.radius != proofbound.RatFloatUp(radius) {
			return nil, false
		}
		low, high := rat(box.Lo[axis]), rat(box.Hi[axis])
		p.rect.Lo[n], p.rect.Hi[n] = diskrect.OfRat(low, low), diskrect.OfRat(high, high)
	}
	low := proofbound.RatMax(rat(cylinder.Box.Lo[p.Axis]), rat(box.Lo[p.Axis]))
	high := proofbound.RatMin(rat(cylinder.Box.Hi[p.Axis]), rat(box.Hi[p.Axis]))
	if along := new(big.Rat).Sub(high, low); along.Sign() > 0 {
		p.height = diskrect.OfRat(along, along)
	} else {
		along.Neg(along)
		p.apart = diskrect.OfRat(along, along)
	}
	extent := new(big.Rat)
	for axis := range 3 {
		extent.Add(extent, new(big.Rat).Sub(rat(cylinder.Box.Hi[axis]), rat(cylinder.Box.Lo[axis])))
		extent.Add(extent, new(big.Rat).Sub(rat(box.Hi[axis]), rat(box.Lo[axis])))
	}
	p.extent = proofbound.RatFloatUp(extent)
	return p, !proofbound.IsNonFinite(p.extent)
}

// Read is the pair's answer with the disk's centre carried through turns into
// the rectangle's rest frame. ok is false when neither a positive gap nor a
// positive overlap is proven, and when the reading needs the pair's gate
// diameter to pass the relative tolerance rel: the general procedure decides
// both.
func (p *DiskRect) Read(turns []diskrect.Turn, rel float64) (CentreReading, bool) {
	centre := p.centre
	for _, t := range turns {
		centre = t.Apply(centre)
	}
	if gap, ok := diskrect.Gap(centre, p.radius, p.rect, p.apart); ok {
		// A gap above this floor is its own tolerance reference, for the pose's
		// row and for the whole-box reading, whose value is at least half this
		// gap's upper end: Epsilon times the pair's diameter is smaller. The
		// diameter is at most the gap and both bodies' own.
		if !(gap.Lo > 4*tolerance.Epsilon*(p.extent+gap.Hi)) {
			return CentreReading{}, false
		}
		m := pairkernel.GapMeasurement(pairkernel.Result{Lo: gap.Lo, Hi: gap.Hi})
		return CentreReading{Lo: gap.Lo, Hi: gap.Hi}, passesAlone(m, rel)
	}
	if !(p.height.Lo > 0) {
		return CentreReading{}, false
	}
	area, ok := diskrect.Area(centre, p.radius, p.rect)
	if !ok || !(area.Lo > 0) {
		return CentreReading{}, false
	}
	volume := area.Mul(p.height)
	if !volume.FiniteOrdered() || !(volume.Lo > 0) {
		return CentreReading{}, false
	}
	value := volume.Lo + (volume.Hi-volume.Lo)/2
	bound := max(0, intervaljet.Up(volume.Hi-value), intervaljet.Up(value-volume.Lo))
	if !(intervaljet.Down(value-bound) > 0) {
		return CentreReading{}, false
	}
	m := vocab.Measurement{
		Value: units.CubicMillimeters(value), Bound: units.CubicMillimeters(bound), Exactness: vocab.Approximate,
	}
	return CentreReading{Overlap: true, Volume: m}, passesAlone(m, rel)
}

// passesAlone reports whether m passes the relative tolerance against its own
// value. The gate's reference is never below the value, so such a reading
// passes whatever the pair's diameter is.
func passesAlone(m vocab.Measurement, rel float64) bool {
	pass, _, _ := tolerance.Scalar(m.Value, m.Bound, rel, func(value float64) (float64, bool) { return value, true })
	return pass
}

// CellOverlaps reports that the pair overlaps at every configuration of a
// cell: each of turns varies by at most its half span, in radians, about the
// cell's centre (agent-docs/linkage-check-design.md §14.3).
func (p *DiskRect) CellOverlaps(turns []diskrect.Turn, half []float64) bool {
	if !(p.height.Lo > 0) {
		return false
	}
	sweep, ok := diskrect.SweepPoint(p.centre, turns, half)
	return ok && sweep.Covers(p.radius, p.rect)
}

// CellGap is what a pair's records prove about its gap over a cell.
type CellGap struct {
	// Lower is a lower bound on the gap at every configuration of the cell,
	// zero when none is proven positive.
	Lower float64
	// Shares is each turn's share of what Lower gives up to the cell.
	Shares []float64
	// Meets reports a configuration of the cell at which the gap is proven
	// zero, so no lower bound over the cell can be positive.
	Meets bool
}

// CellGap reads the pair's gap over a cell. Each turn varies by at most its
// half span in radians, and attains at least its reach to either side of the
// centre. ok is false when no finite enclosure forms.
func (p *DiskRect) CellGap(turns []diskrect.Turn, half, reach []float64) (CellGap, bool) {
	sweep, ok := diskrect.SweepPoint(p.centre, turns, half)
	if !ok {
		return CellGap{}, false
	}
	lower, shares, ok := sweep.GapLower(p.radius, p.rect, p.apart)
	if !ok {
		return CellGap{}, false
	}
	return CellGap{Lower: lower, Shares: shares, Meets: !(lower > 0) && p.apart.Hi <= 0 && sweep.Meets(reach, p.radius, p.rect)}, true
}
