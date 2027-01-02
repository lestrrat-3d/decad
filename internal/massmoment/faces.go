package massmoment

import (
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/circularbounds"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/momentline"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/r3"
)

// FaceRecord is one face of a closed boundary, stated in the axes Embed places. A flat face holds a Region at level Z0. A
// swept one holds the Wall segment, walked with the material on its left, over [Z0, Z1].
type FaceRecord struct {
	Embed                   brepgeom.Embed
	Region                  *momentinput.Profile
	Wall                    sectionrecord.CurveSegment
	Outward                 bool
	Z0, Z1                  float64
	Delta, Z0Delta, Z1Delta float64
}

// FacesRecord is a solid stated by its faces, its blended whole-circle rims and its chamfered straight-sided rims. Every
// Embed maps into Frame.
type FacesRecord struct {
	Frame     r3.Frame
	Transform r3.Transform
	Faces     []FaceRecord
	Rims      []RimRecord
	PolyRims  []PolyRimRecord
}

// UnitInertia is the solid's centroidal inertia at density one, read about anchor.
func (p FacesRecord) UnitInertia(ctx context.Context, anchor r3.Vec) (UnitInertia, error) {
	world, err := FacesWorldMoments(ctx, p, anchor)
	if err != nil {
		return UnitInertia{}, err
	}
	return WorldUnitInertia(world)
}

// FacesWorldMoments integrates the solid about anchor in world coordinates.
func FacesWorldMoments(ctx context.Context, p FacesRecord, anchor r3.Vec) (Moments, error) {
	faces := slices.Clone(p.Faces)
	for _, rim := range p.Rims {
		discs := rim.discs()
		faces = append(faces, discs[:]...)
	}
	for _, rim := range p.PolyRims {
		discs := rim.discs()
		faces = append(faces, discs[:]...)
	}
	local, err := facesMoments(ctx, faces)
	if err != nil {
		return Moments{}, err
	}
	for _, rim := range p.Rims {
		if local, err = rim.addTo(ctx, local); err != nil {
			return Moments{}, err
		}
	}
	for _, rim := range p.PolyRims {
		if local, err = rim.addTo(ctx, local); err != nil {
			return Moments{}, err
		}
	}
	return WorldMoments(local, p.Frame, p.Transform, anchor)
}

// facesMoments sums the divergence theorem's flux over the faces, about the frames' shared origin:
//
//	V    = ⅓∮(x, y, z)·n     P_k  = ∮(x_k²/2)·n_k
//	Q_kk = ∮(x_k³/3)·n_k     Q_ab = ∮(x_a²·x_b/2)·n_a for a < b
//
// The first line is the one brepgeom.IntegrateFaces sums. Every face must use the same field, so a wall whose second
// in-plane axis is a reads −½∮u·v² du, which is ½∮u²·v dv less a quarter of the change of u²·v² along the walk.
//
// A displacement of a face changes the solid by at most the volume IntegrateFaces charges, and every point of either solid
// has each coordinate within reach. A moment of degree n changes by at most that volume times reach^n.
func facesMoments(ctx context.Context, faces []FaceRecord) (Moments, error) {
	var m Moments
	zero := proofbound.PointInterval(new(big.Rat))
	m.Volume = zero
	for i := range 3 {
		m.First[i] = zero
		for j := range 3 {
			m.Second[i][j] = zero
		}
	}
	add := func(to *proofbound.RatInterval, iv proofbound.RatInterval, factors ...*big.Rat) {
		*to = proofbound.IntervalAdd(*to, proofbound.IntervalScale(iv, proofbound.RatMul(factors...)))
	}
	half, third := big.NewRat(1, 2), big.NewRat(1, 3)
	displaced, coordUpper, delta := 0.0, 0.0, 0.0
	for _, f := range faces {
		if err := ctx.Err(); err != nil {
			return Moments{}, err
		}
		sign := func(i int) *big.Rat { return big.NewRat(int64(f.Embed.Sign[i]), 1) }
		axis := f.Embed.Axis
		z0, z1 := proofarith.FloatRat(f.Z0), proofarith.FloatRat(f.Z1)
		if z0 == nil || z1 == nil || !NonNegativeFinite(f.Delta) || !NonNegativeFinite(f.Z0Delta) || !NonNegativeFinite(f.Z1Delta) {
			return Moments{}, fmt.Errorf("%w: a face's levels and displacements are not finite", decaderr.ErrUnsupported)
		}
		delta = math.Max(delta, proofbound.AbsSumUpper(f.Delta, f.Z0Delta, f.Z1Delta))
		coordUpper = math.Max(coordUpper, math.Max(math.Abs(f.Z0), math.Abs(f.Z1)))
		if f.Region != nil {
			section, err := PrismSectionMoments(ctx, *f.Region)
			if err != nil {
				return Moments{}, err
			}
			s := big.NewRat(1, 1)
			if !f.Outward {
				s.SetInt64(-1)
			}
			add(&m.Volume, section[0], third, s, z0)
			add(&m.First[axis[2]], section[0], half, s, sign(2), z0, z0)
			add(&m.Second[axis[2]][axis[2]], section[0], third, s, z0, z0, z0)
			for i := range 2 {
				if axis[2] < axis[i] {
					add(&m.Second[axis[2]][axis[i]], section[1+i], half, s, sign(2), sign(i), z0, z0)
				}
			}
			moved, upper, err := regionReach(*f.Region, section[0], f.Delta, f.Z0Delta)
			if err != nil {
				return Moments{}, err
			}
			displaced, coordUpper = proofbound.AbsSumUpper(displaced, moved), math.Max(coordUpper, upper)
			continue
		}
		wall, walk, err := wallMoments(f.Wall)
		if err != nil {
			return Moments{}, err
		}
		h := new(big.Rat).Sub(z1, z0)
		// ∫z dz over the wall's levels.
		rise := proofbound.RatMul(half, h, new(big.Rat).Add(z0, z1))
		add(&m.Volume, wall.field[0], third, big.NewRat(2, 1), h)
		for i := range 2 {
			add(&m.First[axis[i]], wall.field[1+i], sign(i), h)
			add(&m.Second[axis[i]][axis[i]], wall.field[3+2*i], h)
			if axis[i] < axis[2] {
				add(&m.Second[axis[i]][axis[2]], wall.field[1+i], sign(i), sign(2), rise)
			}
		}
		if axis[0] < axis[1] {
			add(&m.Second[axis[0]][axis[1]], wall.field[4], sign(0), sign(1), h)
		} else {
			swapped := proofbound.IntervalSub(wall.field[4], proofbound.IntervalScale(wall.corner, big.NewRat(1, 4)))
			add(&m.Second[axis[1]][axis[0]], swapped, sign(0), sign(1), h)
		}
		height := proofbound.AbsSumUpper(proofbound.UpRound(f.Z1-f.Z0), f.Z0Delta, f.Z1Delta)
		displaced = proofbound.AbsSumUpper(displaced, proofbound.ProductUpper(height,
			proofbound.SectionDisplacementArea(f.Delta, 1, proofbound.AbsSumUpper(walk.Length, walk.LengthBound))))
		coordUpper = math.Max(coordUpper, walk.CoordUpper)
	}
	reachUpper := proofbound.AbsSumUpper(coordUpper, delta)
	if !NonNegativeFinite(displaced) || !NonNegativeFinite(reachUpper) {
		return Moments{}, fmt.Errorf("%w: the faces' displacement has no finite charge", decaderr.ErrUnsupported)
	}
	e, reach := proofarith.FloatRat(displaced), proofarith.FloatRat(reachUpper)
	first := new(big.Rat).Mul(e, reach)
	second := new(big.Rat).Mul(first, reach)
	m.Volume = proofbound.IntervalWiden(m.Volume, e)
	for i := range 3 {
		m.First[i] = proofbound.IntervalWiden(m.First[i], first)
		for j := i; j < 3; j++ {
			m.Second[i][j] = proofbound.IntervalWiden(m.Second[i][j], second)
			m.Second[j][i] = m.Second[i][j]
		}
	}
	if m.Volume.Lo.Sign() <= 0 {
		return Moments{}, fmt.Errorf("%w: volume interval does not prove positive volume", decaderr.ErrUnsupported)
	}
	return m, nil
}

// regionReach bounds the volume a flat face's level displacement moves, and the coordinates of its region.
func regionReach(region momentinput.Profile, area proofbound.RatInterval, delta, levelDelta float64) (moved, upper float64, err error) {
	work := freeform.NewFreeformWork()
	walks, err := momentinput.ResolveProfileWalks(region, work)
	if err != nil {
		return 0, 0, err
	}
	upper, err = momentinput.CoordinateEnvelope(region, work, walks)
	if err != nil || levelDelta == 0 {
		return 0, upper, err
	}
	count, perimeter := 0, 0.0
	for _, loop := range append([][]survey2d.SegmentWalk{walks.Outer}, walks.Holes...) {
		for _, w := range loop {
			count++
			perimeter = proofbound.AbsSumUpper(perimeter, w.Length, w.LengthBound)
		}
	}
	areaUpper, _ := proofbound.IntervalAbsUpper(area).Float64()
	return proofbound.ProductUpper(levelDelta, proofbound.AbsSumUpper(proofbound.UpRound(areaUpper),
		proofbound.SectionDisplacementArea(delta, count, perimeter))), upper, nil
}

// wallIntegrals are one wall segment's boundary contributions to area, ∫u, ∫v, ∫u², ∫uv and ∫v², in the forms
// freeform.ExactFreeformMoments lists, and the change of u²·v² from the walk's start to its end.
type wallIntegrals struct {
	field  [6]proofbound.RatInterval
	corner proofbound.RatInterval
}

func wallMoments(segment sectionrecord.CurveSegment) (wallIntegrals, survey2d.SegmentWalk, error) {
	var out wallIntegrals
	refuse := func(err error) (wallIntegrals, survey2d.SegmentWalk, error) {
		return wallIntegrals{}, survey2d.SegmentWalk{}, err
	}
	normalized, err := sectionrecord.NormalizeSegment(segment)
	if err != nil {
		return refuse(err)
	}
	var from, to [2]proofbound.RatInterval
	switch seg := normalized.(type) {
	case sectionrecord.LineSeg:
		for i, t := range [2]float64{seg.TStart, seg.TEnd} {
			u, v := momentline.RatLerp(seg.Start.U, seg.End.U, t), momentline.RatLerp(seg.Start.V, seg.End.V, t)
			if u == nil || v == nil {
				return refuse(fmt.Errorf("%w: a wall's line has no finite ends", decaderr.ErrUnsupported))
			}
			*[2]*[2]proofbound.RatInterval{&from, &to}[i] = [2]proofbound.RatInterval{proofbound.PointInterval(u), proofbound.PointInterval(v)}
		}
	case sectionrecord.CircleSeg, sectionrecord.ArcSeg:
		start, end := circularRange(seg)
		for i, t := range [2]*big.Rat{start, end} {
			if t == nil {
				return refuse(fmt.Errorf("%w: a wall's arc has no finite range", decaderr.ErrUnsupported))
			}
			u, v, ok := circularbounds.EndpointInterval(circularbounds.RecordSegment(seg), t)
			if !ok {
				return refuse(fmt.Errorf("%w: a wall's arc has no certified ends", decaderr.ErrUnsupported))
			}
			*[2]*[2]proofbound.RatInterval{&from, &to}[i] = [2]proofbound.RatInterval{u, v}
		}
	default:
		return refuse(fmt.Errorf("%w: a free-form wall is not charged by the face moments", decaderr.ErrUnsupported))
	}
	product := func(p [2]proofbound.RatInterval) proofbound.RatInterval {
		return proofbound.IntervalMul(proofbound.IntervalSquare(p[0]), proofbound.IntervalSquare(p[1]))
	}
	out.corner = proofbound.IntervalSub(product(to), product(from))
	walk, err := boundarywalk.WalkOf(segment, nil)
	if err != nil {
		return refuse(err)
	}
	if walk.Closed {
		out.corner = proofbound.PointInterval(new(big.Rat))
	}
	var ig momentinput.Integrals
	if err := ig.AddFor(segment, momentinput.Plan{}, sectionrecord.Point2{}, freeform.MomentSecondOrder); err != nil {
		return refuse(err)
	}
	if out.field, err = SectionIntervals(SectionInputsOf(ig)); err != nil {
		return refuse(err)
	}
	return out, walk, nil
}

func circularRange(segment sectionrecord.CurveSegment) (start, end *big.Rat) {
	switch seg := segment.(type) {
	case sectionrecord.CircleSeg:
		return proofarith.FloatRat(seg.TStart), proofarith.FloatRat(seg.TEnd)
	case sectionrecord.ArcSeg:
		return proofarith.FloatRat(seg.TStart), proofarith.FloatRat(seg.TEnd)
	}
	return nil, nil
}
