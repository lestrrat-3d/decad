package smoothloft

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/loftmesh"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/triangulation"
	"github.com/lestrrat-3d/r3"
)

// Build returns a closed held mesh and non-cancelling certificates for an
// admitted LoftSections surface. Rectangular builders also retain its exact
// height curves for an interior Section query.
type Build struct {
	Vertices             []r3.Vec
	Triangles            [][3]int
	Sources              []int
	EdgeCount            int
	SideRoles            []string
	EmergingPlaneX       *float64
	MeshBound            float64
	VolSymDiff           float64
	AreaSlack            float64
	Diameter             float64
	ArcRadii             [4]float64
	RectangularSection   *RectangularSection
	HomotheticSection    *HomotheticSection
	CircularFitPrimitive bool
	// BordersInSlack says that AreaSlack compares whole walls, so it contains what a face gains or loses along its border.
	BordersInSlack bool
	// Readings are the denoted solid's measures where the route reads them
	// from its own patches; nil elsewhere.
	Readings *Readings
	// Held is the crossing audit of the mesh where the route leaves one
	// unrun; it is nil on a route whose shell is embedded by its own proof.
	Held *topo.HeldCheck
}

// heldAudit is the crossing audit of the finished mesh, which the builder
// leaves unrun (topo.HeldCheck).
func heldAudit(verts []r3.Vec, tris [][3]int) *topo.HeldCheck {
	return topo.NewHeldCheck(func(ctx context.Context) error {
		return loftmesh.LoftCrossingAudit(proofbound.NewWorkBudget(ctx), verts, tris)
	})
}

func rint(n int64) *big.Rat      { return big.NewRat(n, 1) }
func rf(f float64) *big.Rat      { return new(big.Rat).SetFloat64(f) }
func add(x, y *big.Rat) *big.Rat { return new(big.Rat).Add(x, y) }
func sub(x, y *big.Rat) *big.Rat { return new(big.Rat).Sub(x, y) }
func mul(x, y *big.Rat) *big.Rat { return new(big.Rat).Mul(x, y) }
func div(x, y *big.Rat) *big.Rat { return new(big.Rat).Quo(x, y) }
func abs(x *big.Rat) *big.Rat    { return new(big.Rat).Abs(x) }

func maxRat(x, y *big.Rat) *big.Rat {
	if x.Cmp(y) >= 0 {
		return x
	}
	return y
}

var errInexactStation = fmt.Errorf("%w: a smooth loft station cannot be held exactly in float64", decaderr.ErrUnsupported)

func exactFloat(q *big.Rat) (float64, error) {
	f, _ := q.Float64()
	if math.IsNaN(f) || math.IsInf(f, 0) || rf(f).Cmp(q) != 0 {
		return 0, errInexactStation
	}
	return f, nil
}

func walkedPoints(profile momentinput.Profile) ([]sectionrecord.Point2, error) {
	if len(profile.Holes) != 0 || len(profile.Outer.Segments) < 3 || len(profile.Outer.Segments) > 64 {
		return nil, fmt.Errorf("%w: a three-section loft needs one whole-line outer loop of 3 to 64 edges", decaderr.ErrUnsupported)
	}
	points := make([]sectionrecord.Point2, len(profile.Outer.Segments))
	ends := make([]sectionrecord.Point2, len(points))
	for i, segment := range profile.Outer.Segments {
		line, ok := segment.(sectionrecord.LineSeg)
		if !ok {
			return nil, fmt.Errorf("%w: a three-section loft needs whole line segments", decaderr.ErrUnsupported)
		}
		switch {
		case line.TStart == 0 && line.TEnd == 1:
			points[i], ends[i] = line.Start, line.End
		case line.TStart == 1 && line.TEnd == 0:
			points[i], ends[i] = line.End, line.Start
		default:
			return nil, fmt.Errorf("%w: a three-section loft cannot use a trimmed line", decaderr.ErrUnsupported)
		}
	}
	for i := range points {
		if ends[i] != points[(i+1)%len(points)] {
			return nil, fmt.Errorf("%w: a three-section loft line loop has unequal recorded joins", decaderr.ErrUnsupported)
		}
	}
	return points, nil
}

func areaOf(points []sectionrecord.Point2) *big.Rat {
	twice := new(big.Rat)
	for i, p := range points {
		q := points[(i+1)%len(points)]
		twice = add(twice, sub(mul(rf(p.U), rf(q.V)), mul(rf(p.V), rf(q.U))))
	}
	return div(twice, rint(2))
}

// originInKernel proves every radial segment from the common scale origin
// stays inside the first CCW profile. This exact half-plane test makes all
// positive-scaled sections nested, including concave ones.
func originInKernel(points []sectionrecord.Point2) bool {
	for i, p := range points {
		q := points[(i+1)%len(points)]
		dx, dy := sub(rf(q.U), rf(p.U)), sub(rf(q.V), rf(p.V))
		cross := sub(mul(dy, rf(p.U)), mul(dx, rf(p.V)))
		if cross.Sign() < 0 {
			return false
		}
	}
	return true
}

// scaleOf compares every coordinate in exact rational arithmetic. The first
// nonzero base coordinate fixes the sole candidate scale; no residual admits
// a different correspondence. It reports false where no positive scale maps
// every corner of base onto its own corner of other.
func scaleOf(base, other []sectionrecord.Point2) (*big.Rat, bool) {
	var scale *big.Rat
	for i, p := range base {
		for axis, v := range [...]float64{p.U, p.V} {
			otherV := other[i].U
			if axis == 1 {
				otherV = other[i].V
			}
			if v == 0 {
				if otherV != 0 {
					return nil, false
				}
				continue
			}
			if scale == nil {
				scale = div(rf(otherV), rf(v))
			}
			if mul(scale, rf(v)).Cmp(rf(otherV)) != 0 {
				return nil, false
			}
		}
	}
	return scale, scale != nil && scale.Sign() > 0
}

func quadraticAt(a, b, t *big.Rat) *big.Rat {
	return add(rint(1), add(mul(b, t), mul(a, mul(t, t))))
}

func squaredIntegral(a, b *big.Rat) *big.Rat {
	coeff := [...]*big.Rat{rint(1), b, a}
	sum := new(big.Rat)
	for i, x := range coeff {
		for j, y := range coeff {
			sum = add(sum, div(mul(x, y), rint(int64(i+j+1))))
		}
	}
	return sum
}

func areaSlack(points []sectionrecord.Point2, a, b, qMax, h *big.Rat, n int) *big.Rat {
	nn := rint(int64(n))
	d := div(abs(a), mul(rint(4), mul(nn, nn)))
	dPrime := div(abs(a), nn)
	m := maxRat(abs(b), abs(add(mul(rint(2), a), b)))
	sum := new(big.Rat)
	for i, p := range points {
		q := points[(i+1)%len(points)]
		dx, dy := sub(rf(q.U), rf(p.U)), sub(rf(q.V), rf(p.V))
		lengthOne := add(abs(dx), abs(dy))
		k := abs(sub(mul(dx, rf(p.V)), mul(dy, rf(p.U))))
		leg := mul(d, add(mul(lengthOne, h), mul(k, m)))
		sum = add(sum, add(leg, mul(qMax, mul(k, dPrime))))
	}
	return sum
}

// buildMesh rings the loop scaled by the quadratic 1 + b*t + a*t².
func buildMesh(ctx context.Context, points []sectionrecord.Point2, origin r3.Vec,
	levels sectionLevels, a, b *big.Rat, n int, rounding *stationRounding) ([]r3.Vec, [][3]int, []int, error) {
	return ringMesh(ctx, points, points, origin, levels, n, func(t *big.Rat) []pair {
		scale := quadraticAt(a, b, t)
		ring := make([]pair, len(points))
		for j, p := range points {
			ring[j] = pairOf(p).scale(scale)
		}
		return ring
	}, rounding)
}

// ringMesh holds n+1 rings at equal steps of t, two triangles for each edge and band, and both end loops as caps.
func ringMesh(ctx context.Context, first, last []sectionrecord.Point2, origin r3.Vec, levels sectionLevels, n int,
	at func(t *big.Rat) []pair, rounding *stationRounding) ([]r3.Vec, [][3]int, []int, error) {
	count := len(first)
	verts := make([]r3.Vec, 0, (n+1)*count)
	for i := range n + 1 {
		if err := ctx.Err(); err != nil {
			return nil, nil, nil, err
		}
		t := div(rint(int64(i)), rint(int64(n)))
		zf, err := rounding.hold(levels.level(t))
		if err != nil {
			return nil, nil, nil, err
		}
		for _, p := range at(t) {
			xf, err := rounding.hold(add(rf(origin.X), p.x))
			if err != nil {
				return nil, nil, nil, err
			}
			yf, err := rounding.hold(add(rf(origin.Y), p.y))
			if err != nil {
				return nil, nil, nil, err
			}
			verts = append(verts, r3.Vec{X: xf, Y: yf, Z: zf})
		}
	}
	tris := make([][3]int, 0, 2*n*count+2*(count-2))
	sources := make([]int, 0, cap(tris))
	for band := range n {
		for j := range count {
			jn := (j + 1) % count
			a0, b0 := band*count+j, band*count+jn
			a1, b1 := (band+1)*count+j, (band+1)*count+jn
			tris = append(tris, [3]int{a0, b0, b1}, [3]int{a0, b1, a1})
			sources = append(sources, j, j)
		}
	}
	index := make([]int, count)
	for i := range index {
		index[i] = i
	}
	lower, err := triangulation.Triangulate(ctx, first, [][]int{index})
	if err != nil {
		return nil, nil, nil, triangulation.WrapLoftError(err)
	}
	upper := lower
	if &first[0] != &last[0] {
		if upper, err = triangulation.Triangulate(ctx, last, [][]int{index}); err != nil {
			return nil, nil, nil, triangulation.WrapLoftError(err)
		}
	}
	base := n * count
	for i := range max(len(lower), len(upper)) {
		if i < len(lower) {
			tri := lower[i]
			tris, sources = append(tris, [3]int{tri[0], tri[2], tri[1]}), append(sources, count)
		}
		if i < len(upper) {
			tri := upper[i]
			tris, sources = append(tris, [3]int{base + tri[0], base + tri[1], base + tri[2]}), append(sources, count+1)
		}
	}
	return verts, tris, sources, nil
}

func BuildThree(ctx context.Context, profiles [3]momentinput.Profile,
	planes [3]sectionrecord.PlaneRecord) (Build, error) {
	if err := ctx.Err(); err != nil {
		return Build{}, err
	}
	var points [3][]sectionrecord.Point2
	for i := range profiles {
		p, err := walkedPoints(profiles[i])
		if err != nil {
			return Build{}, err
		}
		points[i] = p
		if !proofbound.FiniteVec(planes[i].Origin) ||
			planes[i].U != (r3.Vec{X: 1}) || planes[i].V != (r3.Vec{Y: 1}) ||
			planes[i].Origin.X != planes[0].Origin.X || planes[i].Origin.Y != planes[0].Origin.Y {
			return Build{}, fmt.Errorf("%w: three-section loft planes must share world-XY axes and origin", decaderr.ErrUnsupported)
		}
	}
	levels, ok := readLevels(planes[:])
	if !ok {
		return Build{}, fmt.Errorf("%w: three-section loft planes need ascending, equally spaced Z levels", decaderr.ErrUnsupported)
	}
	area := areaOf(points[0])
	if area.Sign() <= 0 {
		return Build{}, fmt.Errorf("%w: three-section loft outer loop has no positive area", decaderr.ErrUnsupported)
	}
	if !originInKernel(points[0]) {
		return Build{}, fmt.Errorf("%w: three-section loft scale origin lies outside the profile kernel", decaderr.ErrUnsupported)
	}
	if len(points[0]) != len(points[1]) || len(points[0]) != len(points[2]) {
		return Build{}, fmt.Errorf("%w: three-section loft profiles have different edge counts", decaderr.ErrUnsupported)
	}
	q1, ok1 := scaleOf(points[0], points[1])
	q2, ok2 := scaleOf(points[0], points[2])
	if !ok1 || !ok2 {
		return buildCornerPaths(ctx, points, planes, levels)
	}
	a := mul(rint(2), add(sub(q2, mul(rint(2), q1)), rint(1)))
	b := sub(sub(q2, rint(1)), a)
	bernsteinMid := sub(mul(rint(2), q1), div(add(rint(1), q2), rint(2)))
	if bernsteinMid.Sign() < 0 {
		return Build{}, fmt.Errorf("%w: three-section loft scale has no positive Bernstein proof", decaderr.ErrUnsupported)
	}
	qMax := maxRat(maxRat(rint(1), bernsteinMid), q2)
	radiusOne := new(big.Rat)
	for _, p := range points[0] {
		radiusOne = maxRat(radiusOne, add(abs(rf(p.U)), abs(rf(p.V))))
	}
	h := levels.height()
	paths := make([]cornerPath, len(points[0]))
	for i, p := range points[0] {
		paths[i] = cornerPath{start: pairOf(p), b: pairOf(p).scale(b), a: pairOf(p).scale(a)}
	}
	gapsAt := func(n int) (wallBounds, error) {
		if err := ctx.Err(); err != nil {
			return wallBounds{}, err
		}
		q := make([]*big.Rat, n+1)
		for i := range q {
			q[i] = quadraticAt(a, b, div(rint(int64(i)), rint(int64(n))))
		}
		heldIntegral := new(big.Rat)
		for i := range n {
			heldIntegral = add(heldIntegral, add(add(mul(q[i], q[i]), mul(q[i], q[i+1])), mul(q[i+1], q[i+1])))
		}
		heldIntegral = div(heldIntegral, rint(int64(3*n)))
		areaGap := areaSlack(points[0], a, b, qMax, h, n)
		flat, flatOK := new(big.Rat), true
		for i := 0; i < len(paths) && flatOK; i++ {
			var gap *big.Rat
			if gap, flatOK = flatWallGap(paths[i], paths[(i+1)%len(paths)], levels.lowHeight(), h, n); flatOK {
				flat.Add(flat, gap)
			}
		}
		if flatOK && flat.Cmp(areaGap) < 0 {
			areaGap = flat
		}
		return wallBounds{mesh: div(mul(abs(a), radiusOne), rint(int64(4*n*n))),
			volume: mul(mul(area, h), abs(sub(squaredIntegral(a, b), heldIntegral))), area: areaGap}, nil
	}
	bands, bounds, ok, err := chooseBands(16, cornerSize(paths, h), gapsAt)
	if err != nil {
		return Build{}, err
	}
	if !ok {
		return Build{}, fmt.Errorf("%w: three-section loft exceeds its 0.05 mm mesh bound within 128 bands", decaderr.ErrUnsupported)
	}
	var rounding stationRounding
	verts, tris, sources, err := buildMesh(ctx, points[0], planes[0].Origin, levels, a, b, bands, &rounding)
	if err != nil {
		return Build{}, err
	}
	reach := diameterBound(farthest(paths), h)
	delta, volumeGap, areaGap, diameter := rounding.charge(len(tris), bounds.mesh, bounds.volume, bounds.area, reach)
	result := Build{Vertices: verts, Triangles: tris, Sources: sources, EdgeCount: len(points[0]),
		MeshBound: proofbound.RatFloatUp(delta), VolSymDiff: proofbound.RatFloatUp(volumeGap),
		AreaSlack: proofbound.RatFloatUp(areaGap), Diameter: proofbound.RatFloatUp(diameter), BordersInSlack: true}
	if levels.equal {
		result.HomotheticSection = newHomotheticSection(planes[0].Origin, planes[2].Origin.Z, points[0], a, b)
	}
	if rounding.gap != nil {
		// Rounded wall quads are no longer flat, so the shell's embedding is no part of the construction.
		result.Held = heldAudit(verts, tris)
	}
	for _, v := range [...]float64{result.MeshBound, result.VolSymDiff, result.AreaSlack, result.Diameter} {
		if math.IsNaN(v) || math.IsInf(v, 0) {
			return Build{}, fmt.Errorf("%w: three-section loft proof exceeds float64", decaderr.ErrUnsupported)
		}
	}
	return result, nil
}
