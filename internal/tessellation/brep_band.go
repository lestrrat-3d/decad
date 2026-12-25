package tessellation

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/capcontour"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/filletband"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// BandWallInput names the shared side-ring samples and the receiving wall.
type BandWallInput struct {
	FaceEmbed, WallEmbed  brepgeom.Embed
	WallSegment           sectionrecord.CurveSegment
	WallWalk              survey2d.SegmentWalk
	WalkIndex             int
	SideLevel, WallHeight float64
	Counts, SideStarts    []int
	SidePoints            []sectionrecord.Point2
	SideBounds            []proofbound.WalkEndBound
	SideSag               []float64
}

// ImposeBandWall orders a band's side-ring points along the receiving wall.
// A mismatched end or direction refuses instead of yielding unshared vertices.
func ImposeBandWall[F comparable](in BandWallInput) (ChordSamples[F], error) {
	order, err := in.order()
	if err != nil {
		return ChordSamples[F]{}, err
	}
	i, w := in.WalkIndex, in.WallWalk
	count := in.Counts[i]
	out := ChordSamples[F]{Walks: 1}
	for j, k := range order {
		p, bound := in.ring(k)
		if j == 0 && !w.Closed {
			bound = boundarywalk.DenotedStartBound(in.WallSegment, w)
		}
		out.Samples = append(out.Samples, p)
		out.BoundOf = append(out.BoundOf, bound)
	}
	if w.IsCircular() {
		out.MaxSag = in.SideSag[i]
		out.WallSlack = WalkWallSlack(w, count, in.WallHeight)
		out.SegmentArea = WalkSegmentArea(w, count)
		out.CapSlack = out.SegmentArea
	}
	return out, nil
}

// TakeBandWall gives a band the points that another band imposed on the wall beside it, in place of its own side-ring
// points there, which it overwrites. The two bands may walk the wall in opposite directions, and a station computed from
// the far end can differ in its last bit, so the rings would not share their vertices. The band still denotes its own
// stations: each bound it holds grows by the distance its point moved. A point that would move further than the two bounds
// together cannot hold the same station and is refused.
func TakeBandWall[F comparable](in BandWallInput, samples ChordSamples[F]) error {
	order, err := in.order()
	if err != nil {
		return err
	}
	if len(samples.Samples) != len(order) {
		return in.refuse(`disagree on the wall's chord count`)
	}
	for j, k := range order {
		if !in.WallWalk.Closed && (k == 0 || k == in.Counts[in.WalkIndex]) {
			continue // the wall's own end, which order has compared
		}
		own, ownBound := in.ring(k)
		p := samples.Samples[j]
		reach := proofbound.AbsSumUpper(proofbound.WalkEndBoundAllow(ownBound), proofbound.WalkEndBoundAllow(samples.BoundOf[j]))
		if !(math.Abs(p.U-own.U) <= reach) || !(math.Abs(p.V-own.V) <= reach) {
			return in.refuse(`disagree on the wall's stations`)
		}
		idx := in.SideStarts[in.WalkIndex] + k
		was := in.SidePoints[idx]
		level := in.WallEmbed.Local(in.FaceEmbed.Canon(was.U, was.V, in.SideLevel))[2]
		l := in.FaceEmbed.Local(in.WallEmbed.Canon(p.U, p.V, level))
		in.SidePoints[idx] = sectionrecord.Point2{U: l[0], V: l[1]}
		in.SideBounds[idx] = proofbound.WalkEndBound{
			U: proofbound.AbsSumUpper(ownBound.U, movedUpper(was.U, l[0])),
			V: proofbound.AbsSumUpper(ownBound.V, movedUpper(was.V, l[1])),
		}
	}
	return nil
}

// movedUpper is at least the distance from a to b.
func movedUpper(a, b float64) float64 {
	if a == b {
		return 0
	}
	return proofbound.UpRound(math.Abs(a - b))
}

func (in BandWallInput) refuse(why string) error {
	return fmt.Errorf(`%w: a chamfer band's side contour and the wall beside it %s`, decaderr.ErrUnsupported, why)
}

// ring is side-ring point k of the band's walk beside the wall, in the wall's own section, with its bound.
func (in BandWallInput) ring(k int) (sectionrecord.Point2, proofbound.WalkEndBound) {
	idx := in.SideStarts[in.WalkIndex] + k
	if k == in.Counts[in.WalkIndex] {
		idx = in.SideStarts[(in.WalkIndex+1)%len(in.Counts)]
	}
	l := in.WallEmbed.Local(in.FaceEmbed.Canon(in.SidePoints[idx].U, in.SidePoints[idx].V, in.SideLevel))
	return sectionrecord.Point2{U: l[0], V: l[1]}, in.SideBounds[idx]
}

// order lists the side-ring points in the order the wall takes them, without the wall's end.
func (in BandWallInput) order() ([]int, error) {
	w, count := in.WallWalk, in.Counts[in.WalkIndex]
	order := make([]int, 0, count)
	if !w.Closed {
		start, end := sectionrecord.Point2{U: w.StartU, V: w.StartV}, sectionrecord.Point2{U: w.EndU, V: w.EndV}
		p0, _ := in.ring(0)
		pn, _ := in.ring(count)
		switch {
		case p0 == start && pn == end:
			for k := range count {
				order = append(order, k)
			}
		case pn == start && p0 == end:
			for k := count; k >= 1; k-- {
				order = append(order, k)
			}
		default:
			return nil, in.refuse(`disagree on the wall's ends`)
		}
	} else {
		p0, _ := in.ring(0)
		p1, _ := in.ring(1)
		cross := (p0.U-w.CU)*(p1.V-w.CV) - (p0.V-w.CV)*(p1.U-w.CU)
		if cross == 0 || !w.IsCircular() {
			return nil, in.refuse(`disagree on the wall's direction`)
		}
		order = append(order, 0)
		if (cross > 0) == (w.Th1 > w.Th0) {
			for k := 1; k < count; k++ {
				order = append(order, k)
			}
		} else {
			for k := count - 1; k >= 1; k-- {
				order = append(order, k)
			}
		}
	}
	return order, nil
}

// CurvedMiterInput names the offset carriers and held radius of a fillet band.
type CurvedMiterInput struct {
	Walks                   []survey2d.SideWalk
	Curved                  []bool
	CapWallStart            []int
	Radius                  proofbound.RatInterval
	HeldRadius              float64
	CapLevel, CapLevelDelta float64
	MaterialSign            float64
}

// CurvedMiterRings replaces affine corner stations with offset-carrier feet.
// It returns each seam's chord gap for the patch displacement proof.
func CurvedMiterRings(points [][]FilletRingPoint, in CurvedMiterInput) ([]float64, error) {
	n := len(points) - 1
	rUpper := proofbound.RatFloatUp(in.Radius.Hi)
	level, levelDelta := proofarith.FloatRat(in.CapLevel), proofarith.FloatRat(in.CapLevelDelta)
	if level == nil || levelDelta == nil || proofbound.IsNonFinite(rUpper) {
		return nil, fmt.Errorf(`%w: a curved fillet's radius or cap level is not finite`, decaderr.ErrNotFinite)
	}
	levelIv := proofbound.IntervalWiden(proofbound.PointInterval(level), levelDelta)
	one := proofbound.PointInterval(big.NewRat(1, 1))
	m := big.NewRat(int64(in.MaterialSign), 1)
	seamGap := make([]float64, len(in.Curved))
	for corner, curved := range in.Curved {
		if !curved {
			continue
		}
		prev := in.Walks[(corner+len(in.Walks)-1)%len(in.Walks)]
		cur := in.Walks[corner]
		speed, ok := capcontour.MiterLocusSpeedUpper(prev, cur, 0, rUpper, cur.StartU, cur.StartV)
		if !ok {
			return nil, fmt.Errorf(`%w: a curved fillet's offset locus folds`, decaderr.ErrUnsupported)
		}
		gap, ok := filletband.CurvedMiterChordGap(prev, cur, rUpper, n)
		if !ok {
			return nil, fmt.Errorf(`%w: a curved fillet's seam chord has no bound`, decaderr.ErrUnsupported)
		}
		seamGap[corner] = proofbound.RatFloatUp(gap)
		ci := in.CapWallStart[corner]
		for k := 1; k < n; k++ {
			phiIv := proofbound.IntervalScale(proofbound.HalfPiInterval(), big.NewRat(int64(k), int64(n)))
			sinIv, cosIv, ok := proofbound.RadSinCosSpan(phiIv)
			if !ok {
				return nil, fmt.Errorf(`%w: a curved fillet's ring angle has no enclosure`, decaderr.ErrUnsupported)
			}
			tIv := proofbound.IntervalMul(in.Radius, proofbound.IntervalSub(one, cosIv))
			phi := float64(k) * (math.Pi / 2) / float64(n)
			tHeld := in.HeldRadius * (1 - math.Cos(phi))
			p, ok := filletband.CurvedMiterPoint(prev, cur, in.HeldRadius, tHeld, cur.StartU, cur.StartV)
			if !ok {
				return nil, fmt.Errorf(`%w: a curved fillet's ring has no intersection foot`, decaderr.ErrUnsupported)
			}
			shift := proofbound.ProductUpper(speed, proofbound.IntervalFloatError(tIv, tHeld))
			u, uBound := heldMiterCoordinate(p[0])
			v, vBound := heldMiterCoordinate(p[1])
			zIv := proofbound.IntervalAdd(levelIv, proofbound.IntervalScale(
				proofbound.IntervalMul(in.Radius, proofbound.IntervalSub(one, sinIv)), m))
			z := points[k][ci].Z
			zBound := proofbound.IntervalFloatError(zIv, z)
			delta := proofbound.AbsSumUpper(proofbound.Radius2D(
				proofbound.AbsSumUpper(uBound, shift), proofbound.AbsSumUpper(vBound, shift)), zBound)
			points[k][ci] = FilletRingPoint{Point: sectionrecord.Point2{U: u, V: v}, Z: z, Delta: delta}
		}
	}
	return seamGap, nil
}

func heldMiterCoordinate(iv proofbound.RatInterval) (float64, float64) {
	held := brepgeom.Held(iv)
	return held, proofbound.IntervalFloatError(iv, held)
}
