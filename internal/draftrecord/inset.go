package draftrecord

import (
	"context"
	"fmt"
	"math/bits"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/measurement"
	pb "github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

var errInset = fmt.Errorf("%w: cannot certify both rims of this inset draft", decaderr.ErrUnsupported)

type insetPoint struct {
	x, y pb.BoundedScalar
	z    float64
}

func (p insetPoint) gap(v r3.Vec) float64 {
	return pb.AbsSumUpper(pb.BoundedFloatError(p.x, v.X), pb.BoundedFloatError(p.y, v.Y), pb.BoundedFloatError(pb.ExactScalar(p.z), v.Z))
}

// Corner indices run around each recorded loop, outer then inner, near then far.
// A face mask names the only vertices its triangles can use.
type insetProof struct {
	points       [16]insetPoint
	masks        map[*topo.Face]uint16
	areas        [10]pb.BoundedScalar
	volume       pb.BoundedScalar
	center       insetPoint
	axial        pb.BoundedScalar
	delta, limit float64
}

func positive(a pb.BoundedScalar) bool { return a.Value > a.Bound && !pb.IsNonFinite(a.Value) }

func (dp Payload) insetProof(ctx context.Context, faces []*topo.Face) (*insetProof, error) {
	budget := pb.NewWorkBudget(ctx)
	pp := *dp.inset
	xy, err := r3.NewFrame(r3.Vec{}, r3.Vec{X: 1}, r3.Vec{Y: 1})
	if err != nil {
		return nil, err
	}
	if !dp.NearStart || len(dp.Kept) != 0 || dp.Frame != xy || dp.Xform != r3.Identity() || pp.Xform != dp.Xform ||
		dp.Z0Delta != 0 || dp.Z1Delta != 0 || len(dp.Patches) != 8 || len(faces) != 10 || len(dp.Far.Holes) != 1 {
		return nil, errInset
	}
	pp.Profile, pp.Frame, pp.Z0, pp.Z1 = dp.Profile, dp.Frame, dp.Z0, dp.Z1
	witness, err := pp.InsetSection(budget)
	if err != nil {
		return nil, err
	}
	if witness == nil {
		return nil, errInset
	}
	if err := budget.SpendWork(512); err != nil {
		return nil, err
	}

	exact, add, sub, mul := pb.ExactScalar, pb.BoundedAdd, pb.BoundedSub, pb.BoundedMul
	span := func(a, b float64) pb.BoundedScalar { return pb.BoundedAbs(sub(exact(a), exact(b))) }
	outer := dp.Profile.Outer.Segments
	var corners [4]sectionrecord.Point2
	if len(outer) != len(corners) || len(dp.Profile.Holes) != 1 || len(dp.Profile.Holes[0].Segments) != 4 {
		return nil, errInset
	}
	for i, segment := range outer {
		line, ok := segment.(sectionrecord.LineSeg)
		if !ok {
			return nil, errInset
		}
		corners[i] = line.Start
	}
	innerLine, ok := dp.Profile.Holes[0].Segments[0].(sectionrecord.LineSeg)
	if !ok {
		return nil, errInset
	}
	a, c := corners[0], corners[2]
	w, d := span(c.U, a.U), span(c.V, a.V)
	h := dp.height()
	q := pb.MeasuredScalar(dp.D, dp.DDelta)
	t := span(innerLine.Start.U, a.U)
	t.Bound = pb.AbsSumUpper(t.Bound, witness.LocalBound())
	twice := add(t, t)
	clearance := sub(t, add(q, q))
	inner := sub(pb.BoundedMin(w, d), twice)
	if !positive(q) || !positive(h) || !positive(inner) || !positive(clearance) {
		return nil, errInset
	}
	// Disjoint matching neighborhoods keep each held corner tied to one ideal corner.
	minSpan := pb.BoundedMin(h, pb.BoundedMin(inner, clearance))
	lo, _ := pb.BoundedEnds(minSpan)
	p := &insetProof{masks: map[*topo.Face]uint16{}, limit: lo / 4}
	factor := mul(exact(2), sub(add(w, d), twice))
	p.areas[8], p.areas[9] = mul(factor, t), mul(factor, clearance)
	p.volume = mul(mul(h, factor), sub(t, q))
	mid := func(x, y float64) pb.BoundedScalar { return mul(exact(.5), add(exact(x), exact(y))) }
	p.center.x, p.center.y = mid(a.U, c.U), mid(a.V, c.V)
	// First moment of a linear area over the unit interval is (A0+2A1)/6.
	moment := add(p.areas[8], mul(exact(2), p.areas[9]))
	p.axial = add(exact(dp.Z0), pb.BoundedDiv(mul(h, moment), mul(exact(3), add(p.areas[8], p.areas[9]))))
	p.masks[faces[8]], p.masks[faces[9]] = 255, 255<<8
	slant := pb.BoundedNorm2(h, q)
	for i, patch := range dp.Patches {
		j := i % 4
		near, far := pb.BoundedScalar{}, q
		ring := dp.Far.Outer
		k := j
		if i >= 4 {
			k = (4 - j) % 4
			near, far = t, sub(t, q)
			ring = dp.Far.Holes[0]
		}
		if len(ring.Segments) != 4 || patch.Geom.Circular {
			return nil, errInset
		}
		line, ok := ring.Segments[j].(sectionrecord.LineSeg)
		if !ok {
			return nil, errInset
		}
		next := i - j + (j+1)%4
		mask := uint16(1<<i | 1<<next)
		p.masks[faces[i]] = mask | mask<<8
		corner := corners[k]
		opposite := corners[(k+2)%4]
		shift := func(x, y float64, r pb.BoundedScalar) pb.BoundedScalar {
			if x < y {
				return add(exact(x), r)
			}
			return sub(exact(x), r)
		}
		point := func(r pb.BoundedScalar, z float64) insetPoint {
			return insetPoint{shift(corner.U, opposite.U, r), shift(corner.V, opposite.V, r), z}
		}
		p.points[i], p.points[i+8] = point(near, dp.Z0), point(far, dp.Z1)
		length := w
		adjacent := (k + 1) % 4
		if i >= 4 {
			adjacent = (k + 3) % 4
		}
		if corner.U == corners[adjacent].U {
			length = d
		}
		p.areas[i] = mul(slant, sub(length, add(near, far)))
		p.delta = max(p.delta, p.points[i+8].gap(r3.Vec{X: line.Start.U, Y: line.Start.V, Z: dp.Z1}))
	}
	for i, patch := range dp.Patches {
		g := patch.Geom
		j := i - i%4 + (i+1)%4
		for n, v := range []sectionrecord.Point2{g.SideA, g.SideB, g.CapA, g.CapB} {
			target := p.points[[4]int{i, j, i + 8, j + 8}[n]]
			p.delta = max(p.delta, target.gap(r3.Vec{X: v.U, Y: v.V, Z: target.z}))
		}
	}
	if !(p.delta < p.limit) || len(p.masks) != 10 {
		return nil, errInset
	}
	return p, nil
}

func (p *insetProof) match(v r3.Vec) (int, float64) {
	for i, c := range p.points {
		if gap := c.gap(v); gap < p.limit {
			return i, gap
		}
	}
	return -1, 0
}

func (dp *Payload) certifyInset(ctx context.Context, b *topo.Body, faces []*topo.Face) error {
	p, err := dp.insetProof(ctx, faces)
	if err != nil {
		return err
	}
	var area pb.BoundedScalar
	edges := map[*topo.Edge]struct{}{}
	for i, f := range faces {
		if i < 8 {
			f.InsetPlane, f.NormalBound, f.TagDeparture = true, 2, 2
			f.HasAxialDelta = false
		}
		f.Area, f.AreaBound = p.areas[i].Value, p.areas[i].Bound
		area = pb.BoundedAdd(area, p.areas[i])
		var mask uint16
		for _, loop := range f.Loops {
			for _, ce := range loop.CoEdges {
				e := ce.Edge
				edges[e] = struct{}{}
				for _, v := range []*topo.Vertex{e.Start, e.End} {
					k, gap := p.match(v.Position)
					if k < 0 {
						return errInset
					}
					mask |= 1 << k
					v.Bound = units.Millimeters(max(gap, v.Bound.Base()))
				}
			}
		}
		if mask != p.masks[f] {
			return errInset
		}
	}
	for e := range edges {
		e.LengthBound = pb.AbsSumUpper(e.LengthBound, e.Start.Bound.Base(), e.End.Bound.Base())
	}
	dp.FarDelta = max(dp.FarDelta, p.delta)
	for k, d := range dp.BandDelta {
		dp.BandDelta[k] = max(d, p.delta)
	}
	b.Area = measurement.Measurement{Value: units.SquareMillimeters(area.Value), Bound: units.SquareMillimeters(area.Bound), Exactness: measurement.ExactnessOf(area.Bound)}
	v := p.volume
	b.Volume = measurement.Measurement{Value: units.CubicMillimeters(v.Value), Bound: units.CubicMillimeters(v.Bound), Exactness: measurement.ExactnessOf(v.Bound)}
	x, y, z := p.center.x, p.center.y, p.axial
	gap := pb.AbsSumUpper(x.Bound, y.Bound, z.Bound)
	b.Centroid = measurement.VecMeasurement{Value: r3.NewVec(x.Value, y.Value, z.Value), Bound: units.Millimeters(gap), Exactness: measurement.ExactnessOf(gap)}
	return topobuild.ValidateAnalyticMeasurements(b)
}

// A cap triangulation maps to the ideal annulus if every oriented triangle
// keeps its sign and the two boundary cycles match. The wall quads are
// convex trapezoids, so either diagonal gives the same patch.
func (dp Payload) certifyMesh(ctx context.Context, b *topo.Body, m *topo.Mesh, chord float64) error {
	p, err := dp.insetProof(ctx, topobuild.Faces(b))
	if err != nil {
		return err
	}
	if len(m.Vertices) != 16 || len(m.Triangles) != 32 || len(m.Source) != 32 {
		return errInset
	}
	var ids [16]int
	var seen uint16
	delta := max(m.Bound, p.delta)
	for i, v := range m.Vertices {
		k, gap := p.match(v)
		if k < 0 || seen&(1<<k) != 0 {
			return errInset
		}
		ids[i] = k
		seen |= 1 << k
		delta = max(delta, gap)
	}
	if !(delta <= chord) {
		return errInset
	}
	used := map[*topo.Face]uint16{}
	for i, t := range m.Triangles {
		f := m.Source[i]
		mask := p.masks[f]
		a, b, c := ids[t[0]], ids[t[1]], ids[t[2]]
		tri := uint16(1<<a | 1<<b | 1<<c)
		if tri & ^mask != 0 || bits.OnesCount16(tri) != 3 {
			return errInset
		}
		used[f] |= tri
		if mask == 255 || mask == 255<<8 {
			x, y, z := p.points[a], p.points[b], p.points[c]
			sub, mul := pb.BoundedSub, pb.BoundedMul
			det := sub(mul(sub(y.x, x.x), sub(z.y, x.y)), mul(sub(y.y, x.y), sub(z.x, x.x)))
			if mask == 255 {
				det = pb.BoundedNeg(det)
			}
			if !positive(det) {
				return errInset
			}
		}
	}
	for f, mask := range p.masks {
		if used[f] != mask {
			return errInset
		}
	}
	beta := make([]float64, 16)
	for i := range beta {
		beta[i] = delta
	}
	topobuild.SetVertexBounds(m, beta)
	m.CoordBound = delta
	upper, allows, err := pb.PerturbedAreaUpperAllowsSerialWithBudget(pb.NewWorkBudget(ctx), m.Vertices, m.Triangles, delta)
	if err != nil {
		return err
	}
	// Opposite local area changes can cancel in the total surface area.
	// Charge every triangle before combining the two caps and eight walls.
	m.AreaSlack = pb.AbsSumUpper(allows...)
	m.VolSymDiff = pb.SweptVolumeAllow(delta, upper)
	if pb.IsNonFinite(m.VolSymDiff) || pb.IsNonFinite(m.AreaSlack) {
		return errInset
	}
	m.SymDiffOK = true
	return nil
}
