package massmoment

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/measurement"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// TaperedRecord is a solid between two polygonal sections on parallel levels, less prisms that lie inside it. Loop i of
// Near and of Far is the outer boundary (i = 0, walked CCW) or a hole (CW), and corner j of the one joins corner j of
// the other by a straight edge. Near is the recorded section; a Far corner lies within Delta of the one it denotes.
type TaperedRecord struct {
	Frame       r3.Frame
	Transform   r3.Transform
	Near, Far   []sectionrecord.LoopRecord
	NearZ, FarZ float64
	Delta       float64
	Bores       []TaperedBore
}

// TaperedBore is a round hole of radius Radius about Center, running from one level to the other.
type TaperedBore struct {
	Center sectionrecord.Point2
	Radius float64
}

// Properties publishes the solid's mass, center and inertia at density. center is the body's own centroid; the
// record's center takes its place where it is bounded closer, which it can be far from the world origin.
func (p TaperedRecord) Properties(ctx context.Context, center measurement.VecMeasurement, density units.Value) (MassReadings, error) {
	if err := ctx.Err(); err != nil {
		return MassReadings{}, err
	}
	local, origin, err := p.localMoments(ctx)
	if err != nil {
		return MassReadings{}, err
	}
	for _, bore := range p.Bores {
		part, err := bore.moments(p.NearZ, p.FarZ, origin)
		if err != nil {
			return MassReadings{}, err
		}
		local = Sub(local, part)
	}
	// The moments are read about the world image of origin, not about center: the body's centroid can be far from the
	// solid where its own bound is wide, and a long shift widens every moment.
	anchor := p.Transform.Apply(p.Frame.ToWorldUV(origin.X, origin.Y).Add(p.Frame.N().Scale(origin.Z)))
	world, err := worldMomentsAbout(local, p.Frame, p.Transform, origin, anchor)
	if err != nil {
		return MassReadings{}, err
	}
	unit, err := WorldUnitInertia(world)
	if err != nil {
		return MassReadings{}, err
	}
	var own [3]proofbound.RatInterval
	for i, x := range [3]float64{anchor.X, anchor.Y, anchor.Z} {
		offset, ok := proofbound.IntervalQuo(world.First[i], world.Volume)
		at := proofarith.FloatRat(x)
		if !ok || at == nil {
			return MassReadings{}, fmt.Errorf("%w: volume interval does not prove positive volume", decaderr.ErrUnsupported)
		}
		own[i] = proofbound.IntervalAdd(proofbound.PointInterval(at), offset)
	}
	read, err := centerReading(own)
	if err != nil {
		return MassReadings{}, err
	}
	if read.Bound.Base() < center.Bound.Base() {
		center = read
	}
	return unit.Properties(ctx, center, density)
}

// moments integrates the cylinder over the two levels about origin.
func (b TaperedBore) moments(z0, z1 float64, origin r3.Vec) (Moments, error) {
	var exact [8]*big.Rat
	for i, value := range [8]float64{b.Center.U, b.Center.V, b.Radius, z0, z1, origin.X, origin.Y, origin.Z} {
		if exact[i] = proofarith.FloatRat(value); exact[i] == nil {
			return Moments{}, fmt.Errorf("%w: a bore is not finite", decaderr.ErrUnsupported)
		}
	}
	u, v, r := new(big.Rat).Sub(exact[0], exact[5]), new(big.Rat).Sub(exact[1], exact[6]), exact[2]
	h := new(big.Rat).Sub(exact[4], exact[3])
	h.Abs(h)
	w := proofbound.RatMul(big.NewRat(1, 2), new(big.Rat).Add(exact[3], exact[4]))
	w.Sub(w, exact[7])
	half := proofbound.TwoPiInterval()
	half = proofbound.IntervalScale(half, big.NewRat(1, 2))
	m := Moments{Volume: proofbound.IntervalScale(half, proofbound.RatMul(r, r, h))}
	center := [3]*big.Rat{u, v, w}
	radial := proofbound.RatMul(big.NewRat(1, 4), r, r)
	own := [3]*big.Rat{radial, radial, proofbound.RatMul(big.NewRat(1, 12), h, h)}
	for i := range 3 {
		m.First[i] = proofbound.IntervalScale(m.Volume, center[i])
		for j := range 3 {
			factor := proofbound.RatMul(center[i], center[j])
			if i == j {
				factor.Add(factor, own[i])
			}
			m.Second[i][j] = proofbound.IntervalScale(m.Volume, factor)
		}
	}
	return m, nil
}

// localMoments integrates the polyhedron along the frame's axes about origin, the middle of its corners' box, so the
// displacement charge grows with the solid's size and not with its distance from the frame's origin. It sums the signed tetrahedra of the
// walls and of a fan over each cap loop exactly on the held corners. A level's section is the interpolation of the two
// loops' corners, so a Far displacement of at most Delta changes each section's area by at most what
// proofbound.SectionDisplacementArea states for the longer of the two perimeters.
func (p TaperedRecord) localMoments(ctx context.Context) (Moments, r3.Vec, error) {
	refuse := func() (Moments, r3.Vec, error) {
		return Moments{}, r3.Vec{}, fmt.Errorf("%w: a tapered solid's sections do not state closed polygons with matching corners", decaderr.ErrUnsupported)
	}
	if len(p.Near) == 0 || len(p.Near) != len(p.Far) || !NonNegativeFinite(p.Delta) || p.NearZ == p.FarZ {
		return refuse()
	}
	bottom, top := p.Near, p.Far
	bottomZ, topZ := p.NearZ, p.FarZ
	if p.FarZ < p.NearZ {
		bottom, top, bottomZ, topZ = p.Far, p.Near, p.FarZ, p.NearZ
	}
	var verts []r3.Vec
	var tris [][3]int
	count, perimeter := 0, 0.0
	for li := range bottom {
		low, ok := polygonCorners(bottom[li])
		high, okHigh := polygonCorners(top[li])
		if !ok || !okHigh || len(low) != len(high) {
			return refuse()
		}
		n, base := len(low), len(verts)
		var lengths [2]float64
		for side, corners := range [2][]sectionrecord.Point2{low, high} {
			z := [2]float64{bottomZ, topZ}[side]
			for i, c := range corners {
				verts = append(verts, r3.Vec{X: c.U, Y: c.V, Z: z})
				d := corners[(i+1)%n]
				lengths[side] = proofbound.AbsSumUpper(lengths[side], d.U-c.U, d.V-c.V)
			}
		}
		count, perimeter = count+n, proofbound.AbsSumUpper(perimeter, math.Max(lengths[0], lengths[1]))
		for i := range n {
			j := (i + 1) % n
			tris = append(tris, [3]int{base + i, base + j, base + n + j}, [3]int{base + i, base + n + j, base + n + i})
			if i != 0 && j != 0 {
				tris = append(tris, [3]int{base, base + j, base + i}, [3]int{base + n, base + n + i, base + n + j})
			}
		}
	}
	lo, hi := verts[0], verts[0]
	for _, v := range verts {
		lo = r3.Vec{X: math.Min(lo.X, v.X), Y: math.Min(lo.Y, v.Y), Z: math.Min(lo.Z, v.Z)}
		hi = r3.Vec{X: math.Max(hi.X, v.X), Y: math.Max(hi.Y, v.Y), Z: math.Max(hi.Z, v.Z)}
	}
	origin := r3.Vec{X: lo.X/2 + hi.X/2, Y: lo.Y/2 + hi.Y/2, Z: lo.Z/2 + hi.Z/2}
	vertices, scale, _, err := scaledVertices(proofbound.NewWorkBudget(ctx), verts, origin)
	if err != nil {
		return Moments{}, r3.Vec{}, err
	}
	sums := newTetraMoments(len(vertices), tris)
	for _, tri := range tris {
		sums.add(vertices, tri)
	}
	volume, first, second := sums.moments(scale)

	height := proofbound.BoundedSub(proofbound.MeasuredScalar(topZ, 0), proofbound.MeasuredScalar(bottomZ, 0))
	displaced := proofbound.SectionDisplacementArea(p.Delta, count, perimeter)
	if !p.outboundsChords(displaced) {
		return refuse()
	}
	charge := proofarith.FloatRat(proofbound.ProductUpper(proofbound.AbsSumUpper(height.Value, height.Bound), displaced))
	if charge == nil {
		return refuse()
	}
	var reach [3]*big.Rat
	for _, v := range verts {
		for i, x := range [3]float64{v.X, v.Y, v.Z} {
			at, from := proofarith.FloatRat(x), proofarith.FloatRat([3]float64{origin.X, origin.Y, origin.Z}[i])
			if at == nil || from == nil {
				return refuse()
			}
			at.Sub(at, from).Abs(at)
			at.Add(at, proofarith.FloatRat(p.Delta))
			if reach[i] == nil || at.Cmp(reach[i]) > 0 {
				reach[i] = at
			}
		}
	}
	widen := func(value *big.Rat, factors ...*big.Rat) proofbound.RatInterval {
		return proofbound.IntervalWiden(proofbound.PointInterval(value), proofbound.RatMul(append(factors, charge)...))
	}
	var m Moments
	m.Volume = widen(volume)
	for i := range 3 {
		m.First[i] = widen(first[i], reach[i])
		for j := i; j < 3; j++ {
			m.Second[i][j] = widen(second[i][j], reach[i], reach[j])
			m.Second[j][i] = m.Second[i][j]
		}
	}
	return m, origin, nil
}

// chordShare is how far below the bores' own discs the record's displaced area has to stay. A mesh of the solid draws
// each bore with chords, and the area between them and the circle, at least a hundredth of the radius squared at the
// mass ladder's coarse steps, is charged to every reading of that mesh.
const chordShare = 1e-4

// outboundsChords says that the record's displacement charge stays well below the mesh's chord charge, so the record's
// readings are bounded closer. Where it does not, as with a bore of almost no radius or a far section held far from the
// one it denotes, the mesh reads the solid.
func (p TaperedRecord) outboundsChords(displaced float64) bool {
	radii := 0.0
	for _, bore := range p.Bores {
		radii += bore.Radius * bore.Radius
	}
	return displaced <= chordShare*radii
}

// polygonCorners lists the corners of a loop of whole straight segments that meet exactly.
func polygonCorners(loop sectionrecord.LoopRecord) ([]sectionrecord.Point2, bool) {
	n := len(loop.Segments)
	if n < 3 {
		return nil, false
	}
	corners := make([]sectionrecord.Point2, n)
	ends := make([]sectionrecord.Point2, n)
	for i, segment := range loop.Segments {
		normalized, err := sectionrecord.NormalizeSegment(segment)
		if err != nil {
			return nil, false
		}
		line, ok := normalized.(sectionrecord.LineSeg)
		switch {
		case ok && line.TStart == 0 && line.TEnd == 1:
			corners[i], ends[i] = line.Start, line.End
		case ok && line.TStart == 1 && line.TEnd == 0:
			corners[i], ends[i] = line.End, line.Start
		default:
			return nil, false
		}
	}
	for i := range corners {
		if ends[i] != corners[(i+1)%n] {
			return nil, false
		}
	}
	return corners, true
}
