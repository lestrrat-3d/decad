package tiltedcut

import (
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/slantend"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// nearPlane is the least distance, as a share of the pair's size, that keeps a point off a plane.
const nearPlane = 1e-6

// maxSlope bounds how steep, and how flat, the cutting plane may be against the target's section.
const maxSlope = 50

// Plane is the one face of a convex tool that crosses the target: the points x with Normal·x = Offset, Normal pointing out
// of the tool.
type Plane struct {
	Face   *topo.Face
	Normal [3]*big.Rat
	Offset *big.Rat
}

type ratVec = [3]*big.Rat

// Stretch is how much longer a step across target's sweep becomes on the plane, at most maxSlope. A mesh request
// divided by it keeps the cut edge as close to the true one as the walls are.
func (p Plane) Stretch(target *topo.Body) float64 {
	pp, ok := straight(target)
	if !ok {
		return 1
	}
	n, _, _ := p.unit()
	if along := math.Abs(n.Dot(pp.Xform.ApplyDir(pp.Frame.N()))); along*maxSlope > 1 {
		return 1 / along
	}
	return maxSlope
}

func dot(a, b ratVec) *big.Rat {
	out := new(big.Rat)
	for i := range a {
		out.Add(out, new(big.Rat).Mul(a[i], b[i]))
	}
	return out
}

func rat(v r3.Vec) (ratVec, bool) { return massmoment.ExactVec(v) }

// straight reports a prism whose record is its whole denotation. A held cavity that stands for an inset is not, even at
// zero SectionDelta.
func straight(b *topo.Body) (prismrecord.Payload, bool) {
	p, ok := b.Payload.(prismrecord.Payload)
	return p, ok && b.Kind == topo.BodySolid && !p.SurfaceResult && !prismrecord.HasInset(p) &&
		p.SectionDelta == 0 && p.Z0Delta == 0 && p.Z1Delta == 0 && p.Z0 < p.Z1
}

// Candidate reports whether Cut could take target and tool, from their records and boxes alone.
func Candidate(target, tool *topo.Body) bool {
	p, ok := straight(target)
	if !ok {
		return false
	}
	q, ok := straight(tool)
	if !ok || len(q.Profile.Holes) > 0 || len(q.Profile.Outer.Segments) > 16 {
		return false
	}
	for _, seg := range q.Profile.Outer.Segments {
		if _, ok := seg.(sectionrecord.LineSeg); !ok {
			return false
		}
	}
	for _, loop := range loopsOf(p.Profile) {
		for _, seg := range loop.Segments {
			switch seg.(type) {
			case sectionrecord.LineSeg, sectionrecord.CircleSeg, sectionrecord.ArcSeg:
			default:
				return false
			}
		}
	}
	// A plane that crosses the target alone is parallel to no axis of a target along that axis, so the tool is turned.
	up := p.Xform.ApplyDir(p.Frame.N())
	n := q.Xform.ApplyDir(q.Frame.N())
	c := math.Abs(up.Dot(n))
	return c > 1e-3 && c < 1-1e-6 || c <= 1e-3 && len(q.Profile.Outer.Segments) > 2
}

// CrossingPlane finds the one face of tool that crosses target's box while the box lies strictly inside every other face.
// The faces are read exactly from tool's record. ok is false where there is no such face, or tool is not convex.
func CrossingPlane(target, tool *topo.Body) (Plane, bool) {
	pp, ok := straight(tool)
	if !ok {
		return Plane{}, false
	}
	l, err := massmoment.PrismRotation(pp.Frame, pp.Xform)
	if err != nil {
		return Plane{}, false
	}
	origin, ok := originOf(pp)
	z0, z1 := proofarith.FloatRat(pp.Z0), proofarith.FloatRat(pp.Z1)
	if !ok || z0 == nil || z1 == nil {
		return Plane{}, false
	}
	turned := func(v ratVec) (out ratVec) {
		for i := range out {
			out[i] = dot(l[i], v)
		}
		return out
	}
	zero, one := new(big.Rat), big.NewRat(1, 1)
	up := turned(ratVec{zero, zero, one})
	face := func(at, along, across ratVec) Plane {
		n := cross(along, across)
		return Plane{Normal: n, Offset: new(big.Rat).Add(dot(n, origin), dot(n, turned(at)))}
	}
	x, y := turned(ratVec{one, zero, zero}), turned(ratVec{zero, one, zero})
	planes := []Plane{face(ratVec{zero, zero, z0}, y, x), face(ratVec{zero, zero, z1}, x, y)}
	segments := pp.Profile.Outer.Segments
	turn := 0.0
	for i, seg := range segments {
		line, _ := seg.(sectionrecord.LineSeg)
		next, _ := segments[(i+1)%len(segments)].(sectionrecord.LineSeg)
		p, q := slantend.LineEnds(line)
		if p[0] == nil || p[1] == nil || q[0] == nil || q[1] == nil {
			return Plane{}, false
		}
		// A strictly convex outline turns the same way at every corner.
		du, dv := line.End.U-line.Start.U, line.End.V-line.Start.V
		eu, ev := next.End.U-next.Start.U, next.End.V-next.Start.V
		bend := (du*ev - dv*eu) / (math.Hypot(du, dv) * math.Hypot(eu, ev))
		if !(math.Abs(bend) > nearPlane) || bend*turn < 0 || line.TStart != 0 || line.TEnd != 1 {
			return Plane{}, false
		}
		turn = bend
		along := turned(ratVec{new(big.Rat).Sub(q[0], p[0]), new(big.Rat).Sub(q[1], p[1]), zero})
		if bend > 0 {
			planes = append(planes, face(ratVec{p[0], p[1], zero}, along, up))
		} else {
			planes = append(planes, face(ratVec{p[0], p[1], zero}, up, along))
		}
	}
	box := target.Bounds
	margin := nearPlane*(box.Max.Sub(box.Min).Len()+box.Min.Len()+box.Max.Len()) + box.Bound.Base()
	var crossing Plane
	for _, plane := range planes {
		n, d, ok := plane.unit()
		if !ok {
			return Plane{}, false
		}
		lowest, highest := math.Inf(1), math.Inf(-1)
		for i := range 8 {
			corner := r3.NewVec([2]float64{box.Min.X, box.Max.X}[i&1], [2]float64{box.Min.Y, box.Max.Y}[i>>1&1], [2]float64{box.Min.Z, box.Max.Z}[i>>2])
			h := n.Dot(corner) - d
			lowest, highest = min(lowest, h), max(highest, h)
		}
		if highest < -margin {
			continue
		}
		if !(lowest < -margin) || crossing.Normal[0] != nil {
			return Plane{}, false
		}
		crossing = plane
	}
	if crossing.Normal[0] == nil {
		return Plane{}, false
	}
	crossing.Face = crossing.faceOf(tool, margin)
	return crossing, crossing.Face != nil
}

// Reaches reports whether p may cross a wall of target between its caps, at a slope and on an axis that Build takes. It
// reads the recorded outline alone, so that a pair Build would decline costs no mesh. An arc counts as its whole circle:
// Build still decides.
func (p Plane) Reaches(target *topo.Body) bool {
	pp, ok := straight(target)
	if !ok {
		return false
	}
	n, d, ok := p.unit()
	if !ok {
		return false
	}
	// A wall that leans this much shifts its upper end by more than floats round, even in the thinnest target Build takes.
	up := pp.Xform.ApplyDir(pp.Frame.N())
	if !(max(math.Abs(up.X), math.Abs(up.Y), math.Abs(up.Z)) > 1-1e-6) {
		return false
	}
	const slack = 1e-9
	rise := n.Dot(up)
	fall, run := math.Abs(rise), n.Cross(up).Len()
	// Build reads the slope along the world axis, which lies within 2e-3 of up.
	if run > fall*maxSlope*1.2 || fall > run*maxSlope*1.2 {
		return false
	}
	// Over the section the height above the plane is a·u + b·v + rise·z + at. Its terms may be large and cancel, so size sums
	// the lengths that go into them, and no difference below slack·size counts.
	origin, shift := pp.Frame.Origin(), pp.Xform.Translation()
	size := math.Abs(d) + math.Abs(pp.Z0) + math.Abs(pp.Z1) + origin.Len() + shift.Len()
	reach := 0.0
	a, b := n.Dot(pp.Xform.ApplyDir(pp.Frame.U())), n.Dot(pp.Xform.ApplyDir(pp.Frame.V()))
	at := n.Dot(pp.Xform.Apply(origin)) - d
	lowest, highest := math.Inf(1), math.Inf(-1)
	grow := func(p sectionrecord.Point2, radius float64) {
		h, r := a*p.U+b*p.V, radius*math.Hypot(a, b)
		lowest, highest = min(lowest, h-r), max(highest, h+r)
		reach = max(reach, math.Abs(p.U)+math.Abs(p.V)+radius)
	}
	for _, seg := range pp.Profile.Outer.Segments {
		switch s := seg.(type) {
		case sectionrecord.LineSeg:
			grow(s.Start, 0)
			grow(s.End, 0)
		case sectionrecord.CircleSeg:
			grow(s.Center, s.Radius.Base())
		case sectionrecord.ArcSeg:
			grow(s.Center, math.Hypot(s.Start.U-s.Center.U, s.Start.V-s.Center.V))
		}
	}
	z0, z1 := rise*pp.Z0, rise*pp.Z1
	off := slack * (size + reach)
	return lowest+min(z0, z1)+at < off && highest+max(z0, z1)+at > -off
}

// unit is p in floats, with a normal of length 1.
func (p Plane) unit() (r3.Vec, float64, bool) {
	size := proofbound.RatSqrtUp(dot(p.Normal, p.Normal))
	var c [4]float64
	for i, q := range []*big.Rat{p.Normal[0], p.Normal[1], p.Normal[2], p.Offset} {
		c[i], _ = q.Float64()
		c[i] /= size
	}
	return r3.NewVec(c[0], c[1], c[2]), c[3], size > 0 && !proofbound.IsNonFinite(size) && !proofbound.IsNonFinite(c[3])
}

// faceOf is the one face of tool whose surface lies on p within margin, or nil.
func (p Plane) faceOf(tool *topo.Body, margin float64) *topo.Face {
	n, d, _ := p.unit()
	var found *topo.Face
	for _, f := range topobuild.Faces(tool) {
		s, ok := f.Surface.(surfacegeom.Plane)
		if !ok || s.Frame.N().Cross(n).Len() > nearPlane/2 || math.Abs(n.Dot(s.Frame.Origin())-d) > margin {
			continue
		}
		if found != nil {
			return nil
		}
		found = f
	}
	return found
}

func cross(a, b ratVec) (out ratVec) {
	for i := range out {
		j, k := (i+1)%3, (i+2)%3
		out[i] = new(big.Rat).Sub(new(big.Rat).Mul(a[j], b[k]), new(big.Rat).Mul(a[k], b[j]))
	}
	return out
}

// Reading is what the closed forms prove of the piece, in the world's coordinates.
type Reading struct {
	Volume   measurement.Measurement
	Area     measurement.Measurement
	Centroid measurement.VecMeasurement
}

// Read measures the part of target on one side of p: outside the tool with outside set, inside it otherwise. ok is false
// where it cannot be proved.
func Read(ctx context.Context, target *topo.Body, p Plane, outside bool) (Reading, bool, error) {
	pp, ok := straight(target)
	if !ok {
		return Reading{}, false, nil
	}
	l, err := massmoment.PrismRotation(pp.Frame, pp.Xform)
	if err != nil {
		return Reading{}, false, nil //nolint:nilerr // the ordinary route reports it
	}
	charge, err := massmoment.MapChargeOf(l)
	if err != nil {
		return Reading{}, false, nil //nolint:nilerr // the ordinary route reports it
	}
	origin, ok := originOf(pp)
	if !ok {
		return Reading{}, false, nil
	}
	// The kept points x have side·(Normal·x - Offset) >= 0. Read in the section's coordinates that is linear.
	var c [3]*big.Rat
	for k := range c {
		c[k] = dot(p.Normal, ratVec{l[0][k], l[1][k], l[2][k]})
	}
	c0 := new(big.Rat).Sub(dot(p.Normal, origin), p.Offset)
	if !outside {
		c0.Neg(c0)
		for k := range c {
			c[k].Neg(c[k])
		}
	}
	z0, z1 := proofarith.FloatRat(pp.Z0), proofarith.FloatRat(pp.Z1)
	if z0 == nil || z1 == nil || c[2].Sign() == 0 {
		return Reading{}, false, nil
	}
	// The height t runs from the cap that the kept side holds: from Z0 upwards, or from Z1 downwards.
	down := c[2].Sign() > 0
	base, along := z0, big.NewRat(1, 1)
	if down {
		base, along = z1, big.NewRat(-1, 1)
	}
	c0.Add(c0, new(big.Rat).Mul(c[2], base))
	fall := new(big.Rat).Abs(c[2])
	h := slantend.End{A: new(big.Rat).Quo(c[0], fall), B: new(big.Rat).Quo(c[1], fall), C: new(big.Rat).Quo(c0, fall)}
	piece, ok, err := Measure(ctx, pp.Profile, h, new(big.Rat).Sub(z1, z0))
	if err != nil || !ok {
		return Reading{}, false, err
	}
	det := massmoment.Determinant(l)
	var out Reading
	if out.Volume, ok = measured(proofbound.IntervalScale(piece.Volume, det.Abs(det)), units.CubicMillimeters); !ok {
		return Reading{}, false, nil
	}
	if out.Area, ok = measured(charge.AreaInterval(piece.Area), units.SquareMillimeters); !ok {
		return Reading{}, false, nil
	}
	var local [3]proofbound.RatInterval
	for i := range local {
		if local[i], ok = proofbound.IntervalQuo(piece.First[i], piece.Volume); !ok {
			return Reading{}, false, nil
		}
	}
	local[2] = proofbound.IntervalAdd(proofbound.PointInterval(base), proofbound.IntervalScale(local[2], along))
	var at [3]float64
	worst := 0.0
	for i := range at {
		sum := proofbound.PointInterval(origin[i])
		for k := range local {
			sum = proofbound.IntervalAdd(sum, proofbound.IntervalScale(local[k], l[i][k]))
		}
		m, ok := measured(sum, units.Millimeters)
		if !ok {
			return Reading{}, false, nil
		}
		at[i], worst = m.Value.Base(), max(worst, m.Bound.Base())
	}
	bound := proofbound.Radius3D(worst)
	out.Centroid = measurement.VecMeasurement{Value: r3.NewVec(at[0], at[1], at[2]), Exactness: measurement.ExactnessOf(bound),
		Bound: units.Millimeters(bound)}
	return out, true, nil
}

// originOf is the exact world point of pp's section origin.
func originOf(pp prismrecord.Payload) (ratVec, bool) {
	basis, err := massmoment.PlacementRotation(pp.Xform)
	if err != nil {
		return ratVec{}, false
	}
	o, ok := rat(pp.Frame.Origin())
	if !ok {
		return ratVec{}, false
	}
	shift, ok := rat(pp.Xform.Translation())
	if !ok {
		return ratVec{}, false
	}
	for i := range shift {
		shift[i].Add(shift[i], dot(basis[i], o))
	}
	return shift, true
}

// measured is a float in the middle of iv with a bound that covers iv.
func measured(iv proofbound.RatInterval, unit func(float64) units.Value) (measurement.Measurement, bool) {
	mid := new(big.Rat).Add(iv.Lo, iv.Hi)
	v, _ := mid.Mul(mid, big.NewRat(1, 2)).Float64()
	at := proofarith.FloatRat(v)
	if at == nil {
		return measurement.Measurement{}, false
	}
	off := new(big.Rat).Sub(iv.Hi, at)
	if d := new(big.Rat).Sub(at, iv.Lo); d.Cmp(off) > 0 {
		off = d
	}
	bound := proofbound.RatFloatUp(off)
	return measurement.Measurement{Value: unit(v), Exactness: measurement.ExactnessOf(bound), Bound: unit(bound)}, !proofbound.IsNonFinite(bound)
}
