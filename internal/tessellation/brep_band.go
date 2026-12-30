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
	// ContourDelta is the cap contour's displacement from the true one.
	ContourDelta float64
}

// CurvedMiterResult is what CurvedMiterRings proves about the rings it placed.
//
// Beside a curved miter each patch is read as S(phi, s): meridian angle phi,
// and s the share of the walk's true window at that level, between its two
// seam feet or end radials. Every ring stands at even shares of its own
// window, so a cell's corners are S at the cell's four parameter pairs.
type CurvedMiterResult struct {
	// SeamGap is each corner's seam chord gap, zero off a curved miter. The
	// seam's speed bounds S's speed in phi at every s, so it also bounds the
	// distance from S(phi, s) to the chord between S at the cell's two rings.
	SeamGap []float64
	// Arc marks an arc walk beside a curved miter. ArcSag bounds the distance
	// from S along a ring to that ring's chords, and ArcError the distance from
	// each placed corner to S at its parameters.
	Arc              []bool
	ArcSag, ArcError []float64
	// Unordered reports a walk that kept its affine columns, whose samples
	// pair with no known points of its patch.
	Unordered bool
}

// CurvedMiterPlaced marks the columns CurvedMiterRings places on a ring's own
// circle, the interior samples of an arc walk beside a curved miter, so that
// FilletRingGeometry need not build their affine stations.
func CurvedMiterPlaced(walks []survey2d.SideWalk, curved []bool, start, count []int, columns int) []bool {
	placed := make([]bool, columns)
	for i, w := range walks {
		if !w.IsCircular() || !curved[i] && !curved[(i+1)%len(walks)] {
			continue
		}
		for j := 1; j < count[i]; j++ {
			placed[start[i]+j] = true
		}
	}
	return placed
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
	// seamLength is each curved corner's seam length bound: a quarter turn of
	// phi times the largest speed of the seam in phi.
	seamLength := make([]float64, len(in.Curved))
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
		length, ok := filletband.CurvedMiterLength(prev, cur, rUpper)
		if !ok {
			return CurvedMiterResult{}, fmt.Errorf(`%w: a curved fillet's seam has no length bound`, decaderr.ErrUnsupported)
		}
		seamLength[corner] = proofbound.RatFloatUp(length.Hi)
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
	walks := len(in.Walks)
	out := CurvedMiterResult{
		SeamGap: seamGap, Arc: make([]bool, walks),
		ArcSag: make([]float64, walks), ArcError: make([]float64, walks),
	}
	for i, w := range in.Walks {
		next := (i + 1) % walks
		if !w.IsCircular() || !in.Curved[i] && !in.Curved[next] {
			continue
		}
		placeArcStations(points, in, i, proofbound.AbsSumUpper(seamLength[i], seamLength[next]), &out)
	}
	return out, nil
}

// ringPoint is ring k's plan point at column c and its distance from the point
// it stands for: ring 0 is the side contour, whose samples carry their own
// station bounds, and ring n the cap contour.
func ringPoint(points [][]FilletRingPoint, in CurvedMiterInput, k, c int) (sectionrecord.Point2, float64) {
	switch k {
	case 0:
		return in.Side[c], 0
	case len(points) - 1:
		return in.Cap[c], in.ContourDelta
	}
	return points[k][c].Point, points[k][c].Delta
}

// affineColumns builds the affine stations of a walk's interior columns, which
// FilletRingGeometry left to CurvedMiterRings. A station with no finite value
// stays at the walk's first cap sample, within the same width.
func affineColumns(points [][]FilletRingPoint, in CurvedMiterInput, start, count int) {
	n := len(points) - 1
	for k := 1; k < n; k++ {
		phi := float64(k) * (math.Pi / 2) / float64(n)
		fraction := 1 - math.Cos(phi)
		fRat := proofarith.FloatRat(fraction)
		_, cosIv, ok := proofbound.RadSinCosInterval(proofarith.FloatRat(phi))
		for j := 1; j < count; j++ {
			c := start + j
			held := points[k][c]
			point, finite := FilletRingPoint{}, false
			if ok && fRat != nil {
				errF := proofbound.IntervalFloatError(proofbound.IntervalSub(proofbound.PointInterval(big.NewRat(1, 1)), cosIv), fraction)
				point, finite = affineStation(in.Side[c], in.Cap[c], fraction, fRat, errF, held.Delta)
			}
			if !finite {
				point = FilletRingPoint{Point: in.Cap[start], Delta: held.Delta}
			}
			point.Z = held.Z
			points[k][c] = point
		}
	}
}

// arcRing is one ring of an arc walk: its radius enclosure and held radius,
// its two ends' angles and the window between them, and the ends' distance from
// their true feet or radials.
type arcRing struct {
	lo, hi, held, th0, window, endErr float64
}

// placeArcStations places arc walk i's interior columns at even shares of each
// ring's window and records the walk's charges in out. drift is the two seams'
// length bounds summed. A walk whose windows it cannot order keeps its affine
// columns and is charged the whole width of its patch's surroundings.
func placeArcStations(points [][]FilletRingPoint, in CurvedMiterInput, i int, drift float64, out *CurvedMiterResult) {
	w := in.Walks[i]
	n, count, start := len(points)-1, in.Count[i], in.CapWallStart[i]
	end := (start + count) % len(in.Cap)
	sign := 1.0
	if in.CapRadius[i] < w.Radius {
		sign = -1
	}
	turn, dir := math.Abs(w.Th1-w.Th0), 1.0
	if w.Th1 < w.Th0 {
		dir = -1
	}
	out.Arc[i] = true
	// Every point of the patch and of its cells lies within the larger radius
	// of the walk's centre and within the fillet's radius of one level.
	unordered := func() {
		out.Unordered = true
		affineColumns(points, in, start, count)
		out.ArcSag[i] = 0
		out.ArcError[i] = proofbound.ProductUpper(2, proofbound.AbsSumUpper(w.Radius, w.RadiusBound,
			in.HeldRadius, in.HeldRadius, in.ContourDelta))
	}
	radius, spread := proofarith.FloatRat(w.Radius), proofarith.FloatRat(w.RadiusBound)
	if radius == nil || spread == nil {
		unordered()
		return
	}
	recorded := proofbound.IntervalWiden(proofbound.PointInterval(radius), spread)
	ringRadius := func(t proofbound.RatInterval) (float64, float64) {
		ideal := proofbound.IntervalAdd(recorded, proofbound.IntervalScale(t, big.NewRat(int64(sign), 1)))
		return proofbound.RatFloatDown(ideal.Lo), proofbound.RatFloatUp(ideal.Hi)
	}
	// The least radius of any level, at the side or the cap.
	sideLo, sideHi := ringRadius(proofbound.PointInterval(new(big.Rat)))
	capLo, _ := ringRadius(in.Radius)
	least := math.Min(sideLo, capLo)
	// Between two rings the window moves by at most step: each end turns by at
	// most its seam's length over the strip count and the least radius.
	step := proofbound.UpRound(drift / freeform.DownRound(float64(n)*least))
	// ordered reports that a window known within err stands far enough inside
	// (0, 2π) that no window within one step of it leaves that range.
	ordered := func(window, err float64) bool {
		margin := proofbound.AbsSumUpper(step, err, 1e-9)
		return window > margin && window < 2*math.Pi-margin
	}
	if !(least > 0) || !ordered(turn, 0) {
		unordered()
		return
	}
	// station bounds a held point's distance from the circle point of the
	// ring's true radius at angle th.
	station := func(p sectionrecord.Point2, r arcRing, th float64) float64 {
		b := CapStationBound(w.CU, w.CV, r.held, th, p.U, p.V)
		return proofbound.AbsSumUpper(b.U, b.V, proofbound.UpRound(math.Max(math.Abs(r.held-r.lo), math.Abs(r.hi-r.held))))
	}
	// The true window starts at the recorded sweep. At each ring it is within
	// one step of the ring before, so it stays in (0, 2π) there, and the held
	// window in that range, which the same test keeps a step and both ends'
	// errors inside, is that window and not its complement or a turn past it.
	one := proofbound.PointInterval(big.NewRat(1, 1))
	rings := make([]arcRing, n+1)
	previous, previousErr := turn, 0.0
	for k := 1; k <= n; k++ {
		tIv := in.Radius
		phi := float64(k) * (math.Pi / 2) / float64(n)
		if k < n {
			_, cosIv, ok := proofbound.RadSinCosSpan(proofbound.IntervalScale(proofbound.HalfPiInterval(), big.NewRat(int64(k), int64(n))))
			if !ok {
				unordered()
				return
			}
			tIv = proofbound.IntervalMul(in.Radius, proofbound.IntervalSub(one, cosIv))
		}
		r := arcRing{held: w.Radius + sign*in.HeldRadius*(1-math.Cos(phi))}
		r.lo, r.hi = ringRadius(tIv)
		a, aErr := ringPoint(points, in, k, start)
		b, bErr := ringPoint(points, in, k, end)
		r.th0 = math.Atan2(a.V-w.CV, a.U-w.CU)
		th1 := math.Atan2(b.V-w.CV, b.U-w.CU)
		r.window = dir * (th1 - r.th0)
		if r.window <= 0 {
			r.window += 2 * math.Pi
		}
		r.endErr = math.Max(proofbound.AbsSumUpper(aErr, station(a, r, r.th0)),
			proofbound.AbsSumUpper(bErr, station(b, r, th1)))
		// Each end's angle is within twice its distance over the radius.
		angleErr := proofbound.UpRound(4 * r.endErr / least)
		if !ordered(r.window, angleErr) || !(math.Abs(r.window-previous) <= proofbound.AbsSumUpper(step, angleErr, previousErr, 1e-9)) {
			unordered()
			return
		}
		previous, previousErr = r.window, angleErr
		rings[k] = r
	}
	// unitAt is the float direction at angle th and the sum of its two
	// components' errors, +Inf when th has no enclosure.
	unitAt := func(th float64) ([2]float64, float64) {
		rt := proofarith.FloatRat(th)
		if rt == nil {
			return [2]float64{}, math.Inf(1)
		}
		sin, cos, ok := proofbound.RadSinCosInterval(rt)
		if !ok {
			return [2]float64{}, math.Inf(1)
		}
		u := [2]float64{math.Cos(th), math.Sin(th)}
		return u, proofbound.AbsSumUpper(proofbound.IntervalFloatError(cos, u[0]), proofbound.IntervalFloatError(sin, u[1]))
	}
	// A chord of the walk's circle stays within the radius times its angle
	// squared over 8 of the arc.
	sag := func(radius, window float64) float64 {
		share := proofbound.UpRound(window / float64(count))
		return proofbound.ProductUpper(radius, proofbound.UpRound(proofbound.ProductUpper(share, share)/8))
	}
	out.ArcSag[i] = sag(sideHi, turn)
	for k := 1; k <= n; k++ {
		r := rings[k]
		out.ArcSag[i] = math.Max(out.ArcSag[i], sag(r.hi, proofbound.AbsSumUpper(r.window, proofbound.UpRound(4*r.endErr/least))))
		// The even share of the two ends' angles is th0 + j*turnStep up to
		// 2⁻⁴⁷ rad. Its direction is th0's turned j times by turnStep's,
		// each enclosed once per ring, and each turn adds under 2⁻⁵⁰ of
		// rounding.
		turnStep := dir * r.window / float64(count)
		at, atErr := unitAt(r.th0)
		by, byErr := unitAt(turnStep)
		drifted := atErr
		for j := 1; j < count; j++ {
			c := start + j
			at = [2]float64{at[0]*by[0] - at[1]*by[1], at[0]*by[1] + at[1]*by[0]}
			drifted = proofbound.AbsSumUpper(drifted, byErr, 0x1p-50)
			p := in.Cap[c]
			if k < n {
				p, _ = circleStation(w.CU, w.CV, r.held, r.th0, r.th0+dir*r.window, j, count)
			}
			// away is p's distance from the circle point at that direction:
			// the float distance and the float point's own rounding, the
			// direction's error at this radius, and the radius's.
			away := proofbound.AbsSumUpper(
				proofbound.UpRound(math.Hypot(p.U-(w.CU+r.held*at[0]), p.V-(w.CV+r.held*at[1]))*(1+0x1p-49)),
				proofbound.ProductUpper(math.Abs(w.CU)+math.Abs(w.CV)+2*r.held, 0x1p-49),
				proofbound.ProductUpper(2*r.held, proofbound.UpRound(drifted*(1+0x1p-30))),
				proofbound.UpRound(math.Max(math.Abs(r.held-r.lo), math.Abs(r.hi-r.held))))
			// Each end's own error moves the share by no more than twice
			// that end's distance.
			err := proofbound.AbsSumUpper(away, r.endErr, r.endErr, proofbound.ProductUpper(r.hi, 0x1p-47))
			if proofbound.IsNonFinite(err) {
				unordered()
				return
			}
			out.ArcError[i] = math.Max(out.ArcError[i], err)
			if k < n {
				zBound := points[k][c].Delta // the level's own error is part of it
				points[k][c] = FilletRingPoint{Point: p, Z: points[k][c].Z, Delta: proofbound.AbsSumUpper(err, zBound)}
			}
		}
	}
}

func heldMiterCoordinate(iv proofbound.RatInterval) (float64, float64) {
	held := brepgeom.Held(iv)
	return held, proofbound.IntervalFloatError(iv, held)
}
