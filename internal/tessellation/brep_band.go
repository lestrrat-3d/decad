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
	"github.com/lestrrat-3d/decad/internal/freeform"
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
	// Side and Cap are the plan samples of ring 0 and ring n. Count and
	// CapRadius are each walk's sample count and cap contour radius.
	Side, Cap []sectionrecord.Point2
	Count     []int
	CapRadius []float64
}

// CurvedMiterResult is what CurvedMiterRings proves about the rings it placed.
type CurvedMiterResult struct {
	// SeamGap is each corner's seam chord gap, zero off a curved miter.
	SeamGap []float64
	// ArcTurn and ArcRadial are set for an arc walk beside a curved miter,
	// and Arc marks it. ArcTurn bounds how far a point of the walk's cells
	// stands inside the surface of revolution for the azimuth its corners
	// span. ArcRadial bounds the corners' distance from their rings' circles.
	Arc                []bool
	ArcTurn, ArcRadial []float64
	// CapOnArc marks the cap samples whose motion is not a station's: the
	// miter foot at each curved corner and the interior samples of an arc walk
	// beside one. CapRadial is each one's distance from the cap contour circle,
	// zero at a miter foot.
	CapRadial []float64
	CapOnArc  []bool
}

// CurvedMiterRings replaces affine corner stations with offset-carrier feet,
// and places the other samples of an arc walk beside such a corner on that
// ring's own circle between the walk's two ends. An affine station between a
// side sample and a cap sample at different azimuths leaves the surface
// (agent-docs/modify-design.md Part L §7.1).
func CurvedMiterRings(points [][]FilletRingPoint, in CurvedMiterInput) (CurvedMiterResult, error) {
	n := len(points) - 1
	rUpper := proofbound.RatFloatUp(in.Radius.Hi)
	level, levelDelta := proofarith.FloatRat(in.CapLevel), proofarith.FloatRat(in.CapLevelDelta)
	if level == nil || levelDelta == nil || proofbound.IsNonFinite(rUpper) {
		return CurvedMiterResult{}, fmt.Errorf(`%w: a curved fillet's radius or cap level is not finite`, decaderr.ErrNotFinite)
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
			return CurvedMiterResult{}, fmt.Errorf(`%w: a curved fillet's offset locus folds`, decaderr.ErrUnsupported)
		}
		gap, ok := filletband.CurvedMiterChordGap(prev, cur, rUpper, n)
		if !ok {
			return CurvedMiterResult{}, fmt.Errorf(`%w: a curved fillet's seam chord has no bound`, decaderr.ErrUnsupported)
		}
		seamGap[corner] = proofbound.RatFloatUp(gap)
		ci := in.CapWallStart[corner]
		for k := 1; k < n; k++ {
			phiIv := proofbound.IntervalScale(proofbound.HalfPiInterval(), big.NewRat(int64(k), int64(n)))
			sinIv, cosIv, ok := proofbound.RadSinCosSpan(phiIv)
			if !ok {
				return CurvedMiterResult{}, fmt.Errorf(`%w: a curved fillet's ring angle has no enclosure`, decaderr.ErrUnsupported)
			}
			tIv := proofbound.IntervalMul(in.Radius, proofbound.IntervalSub(one, cosIv))
			phi := float64(k) * (math.Pi / 2) / float64(n)
			tHeld := in.HeldRadius * (1 - math.Cos(phi))
			p, ok := filletband.CurvedMiterPoint(prev, cur, in.HeldRadius, tHeld, cur.StartU, cur.StartV)
			if !ok {
				return CurvedMiterResult{}, fmt.Errorf(`%w: a curved fillet's ring has no intersection foot`, decaderr.ErrUnsupported)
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
	out := CurvedMiterResult{
		SeamGap: seamGap, Arc: make([]bool, len(in.Walks)),
		ArcTurn: make([]float64, len(in.Walks)), ArcRadial: make([]float64, len(in.Walks)),
		CapRadial: make([]float64, len(in.Cap)), CapOnArc: make([]bool, len(in.Cap)),
	}
	for corner, curved := range in.Curved {
		if curved {
			// The cap sample at the corner is the miter foot, which the
			// contour displacement alone bounds.
			out.CapOnArc[in.CapWallStart[corner]] = true
		}
	}
	for i, w := range in.Walks {
		next := (i + 1) % len(in.Walks)
		if !w.IsCircular() || !(in.Curved[i] || in.Curved[next]) {
			continue
		}
		if err := placeArcStations(points, in, i, &out); err != nil {
			return CurvedMiterResult{}, err
		}
	}
	return out, nil
}

// placeArcStations places walk i's interior columns on each ring's circle and
// records the walk's two patch charges in out. The patch is a surface of
// revolution about the walk's centre, so only a point's plan radius and level
// decide its distance from that surface: the azimuth chooses the sample and
// needs no proof.
func placeArcStations(points [][]FilletRingPoint, in CurvedMiterInput, i int, out *CurvedMiterResult) error {
	w := in.Walks[i]
	n, count, start := len(points)-1, in.Count[i], in.CapWallStart[i]
	end := (start + count) % len(in.Cap)
	sign := 1.0
	if in.CapRadius[i] < w.Radius {
		sign = -1
	}
	turn := w.Th1 - w.Th0
	refuse := func() error {
		return fmt.Errorf(`%w: a curved fillet's arc ring has no circle enclosure`, decaderr.ErrUnsupported)
	}
	cu, cv := proofarith.FloatRat(w.CU), proofarith.FloatRat(w.CV)
	radius, spread := proofarith.FloatRat(w.Radius), proofarith.FloatRat(w.RadiusBound)
	if cu == nil || cv == nil || radius == nil || spread == nil {
		return refuse()
	}
	recorded := proofbound.IntervalWiden(proofbound.PointInterval(radius), spread)
	// ringRadius encloses the floats of the circle of radius
	// recorded + sign*t about the walk's centre.
	ringRadius := func(t proofbound.RatInterval) (float64, float64) {
		ideal := proofbound.IntervalAdd(recorded, proofbound.IntervalScale(t, big.NewRat(int64(sign), 1)))
		return proofbound.RatFloatDown(ideal.Lo), proofbound.RatFloatUp(ideal.Hi)
	}
	// radial bounds a held point's distance from that circle. Each difference
	// is within half an ulp of itself and Hypot within one ulp of the root, so
	// the true distance is within 2⁻⁵⁰ of the float one, relatively; 2⁻⁴⁹
	// also covers this test's own rounding.
	radial := func(p sectionrecord.Point2, lo, hi float64) float64 {
		dist := math.Hypot(p.U-w.CU, p.V-w.CV)
		slack := dist * 0x1p-49
		return proofbound.UpRound(math.Max(math.Max(dist+slack-lo, hi-dist+slack), 0))
	}
	one := proofbound.PointInterval(big.NewRat(1, 1))
	for k := 1; k < n; k++ {
		phi := float64(k) * (math.Pi / 2) / float64(n)
		_, cosIv, ok := proofbound.RadSinCosSpan(proofbound.IntervalScale(proofbound.HalfPiInterval(), big.NewRat(int64(k), int64(n))))
		if !ok {
			return refuse()
		}
		lo, hi := ringRadius(proofbound.IntervalMul(in.Radius, proofbound.IntervalSub(one, cosIv)))
		held := w.Radius + sign*in.HeldRadius*(1-math.Cos(phi))
		a, b := points[k][start].Point, points[k][end].Point
		th0 := math.Atan2(a.V-w.CV, a.U-w.CU)
		span := math.Atan2(b.V-w.CV, b.U-w.CU) - th0
		if turn > 0 && span <= 0 {
			span += 2 * math.Pi
		}
		if turn < 0 && span >= 0 {
			span -= 2 * math.Pi
		}
		for j := 1; j < count; j++ {
			c := start + j
			p, _ := circleStation(w.CU, w.CV, held, th0, th0+span, j, count)
			gap := radial(p, lo, hi)
			if proofbound.IsNonFinite(gap) {
				return refuse()
			}
			out.ArcRadial[i] = math.Max(out.ArcRadial[i], gap)
			zBound := points[k][c].Delta // the level's own error is part of it
			points[k][c] = FilletRingPoint{Point: p, Z: points[k][c].Z, Delta: proofbound.AbsSumUpper(gap, zBound)}
		}
	}
	lo, hi := ringRadius(in.Radius)
	for j := 1; j < count; j++ {
		gap := radial(in.Cap[start+j], lo, hi)
		if proofbound.IsNonFinite(gap) {
			return refuse()
		}
		out.CapRadial[start+j], out.CapOnArc[start+j] = gap, true
		out.ArcRadial[i] = math.Max(out.ArcRadial[i], gap)
	}
	out.Arc[i] = true

	// The turn charge: a point of a cell's bilinear patch is a weighted mean
	// of its four corners, whose plan radius about the centre falls short of
	// the same mean of the corners' radii by at most the factor
	// 1 - cos(a/2), a the widest angle between two corners.
	plan := func(k, c int) sectionrecord.Point2 {
		switch k {
		case 0:
			return in.Side[c]
		case n:
			return in.Cap[c]
		}
		return points[k][c].Point
	}
	// units is one ring's unit directions from the centre, and its largest
	// plan radius.
	type spoke struct{ u, v, length float64 }
	ringAt := func(k int, dst []spoke) error {
		for j := range dst {
			c := start + j
			if j == count {
				c = end
			}
			p := plan(k, c)
			du, dv := p.U-w.CU, p.V-w.CV
			length := math.Hypot(du, dv)
			if !(length > 0) {
				return refuse()
			}
			dst[j] = spoke{u: du / length, v: dv / length, length: length}
		}
		return nil
	}
	lower, upper := make([]spoke, count+1), make([]spoke, count+1)
	if err := ringAt(0, lower); err != nil {
		return err
	}
	widest, square, product := 0.0, 0.0, 0.0
	gap2 := func(a, b spoke) float64 {
		du, dv := a.u-b.u, a.v-b.v
		return du*du + dv*dv
	}
	for k := range n {
		if err := ringAt(k+1, upper); err != nil {
			return err
		}
		for j := range count {
			a, b, c, d := lower[j], lower[j+1], upper[j], upper[j+1]
			radius := math.Max(math.Max(a.length, b.length), math.Max(c.length, d.length))
			apart := math.Max(math.Max(math.Max(gap2(a, b), gap2(a, c)), math.Max(gap2(a, d), gap2(b, c))),
				math.Max(gap2(b, d), gap2(c, d)))
			widest, square, product = math.Max(widest, radius), math.Max(square, apart), math.Max(product, radius*apart)
		}
		lower, upper = upper, lower
	}
	// Each unit component carries under 8 ulps of 1, so a true squared chord
	// is within 2⁻⁴⁴ of its float one, and each radius within 2⁻⁵⁰ of itself.
	widest = proofbound.UpRound(widest * (1 + 0x1p-49))
	square = proofbound.UpRound(square*(1+0x1p-49) + 0x1p-44)
	product = proofbound.UpRound(proofbound.UpRound(product*(1+0x1p-48)) + proofbound.ProductUpper(widest, 0x1p-44))
	// 1 - cos(a/2) = (c²/4)/(1 + sqrt(1 - c²/4)) for the chord c = 2 sin(a/2)
	// between a cell's widest pair, while four corners within c <= 1 of one
	// another lie on one arc of angle a. The walk takes its widest cell's
	// radius times squared chord, over the smallest divisor any cell has.
	out.ArcTurn[i] = widest
	if square <= 1 {
		below := freeform.DownRound(1 + freeform.DownRound(math.Sqrt(freeform.DownRound(1-square/4))))
		out.ArcTurn[i] = proofbound.UpRound(product / freeform.DownRound(4*below))
	}
	return nil
}

func heldMiterCoordinate(iv proofbound.RatInterval) (float64, float64) {
	held := brepgeom.Held(iv)
	return held, proofbound.IntervalFloatError(iv, held)
}
