package massmoment

import (
	"context"
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/brepgeom"
	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveangle"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// RimRecord is the turned piece between a whole circle's blended rim and its axis: the disc of CapRadius at CapZ, the disc
// of SideRadius at SideZ and the blend between them. The blend is a cone, or for Round the quarter circle about the point
// CapRadius from the axis at SideZ. Delta bounds how far a point of the denoted blend lies from the recorded one.
type RimRecord struct {
	Embed                 brepgeom.Embed
	Center                sectionrecord.Point2
	SideRadius, CapRadius float64
	SideZ, CapZ           float64
	Delta                 float64
	Round                 bool
	// Void says that the piece lies outside the body, as at a hole's rim.
	Void bool
}

// discs are the piece's two flat ends as faces that close the body's own faces without the blend: against the piece's
// outward side at the cap level and along it at the side level where the body holds the piece, and the other way round
// where it does not.
func (r RimRecord) discs() [2]FaceRecord {
	disc := func(radius, z float64, outward bool) FaceRecord {
		return FaceRecord{Embed: r.Embed, Z0: z, Z1: z, Outward: outward, Region: circleProfile(r.Center, radius)}
	}
	up := (r.CapZ > r.SideZ) != r.Void
	return [2]FaceRecord{disc(r.CapRadius, r.CapZ, !up), disc(r.SideRadius, r.SideZ, up)}
}

func circleProfile(center sectionrecord.Point2, radius float64) *momentinput.Profile {
	return &momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{
		sectionrecord.CircleSeg{Center: center, Radius: units.Millimeters(radius), CCW: true, TEnd: 1}}}}
}

// moments integrates the piece about the origin of Embed's axes, along the axes Embed maps into.
func (r RimRecord) moments(ctx context.Context) (Moments, error) {
	refuse := func() (Moments, error) {
		return Moments{}, fmt.Errorf("%w: a blended rim has no turned piece", decaderr.ErrUnsupported)
	}
	if !(r.SideRadius > 0) || !(r.CapRadius > 0) || r.SideZ == r.CapZ || !NonNegativeFinite(r.Delta) {
		return refuse()
	}
	// The section is drawn with the axis along u and the radius along v.
	point := func(z, radius float64) sectionrecord.Point2 { return sectionrecord.Point2{U: z, V: radius} }
	line := func(from, to sectionrecord.Point2) sectionrecord.CurveSegment {
		return sectionrecord.LineSeg{Start: from, End: to, TEnd: 1}
	}
	low, high := point(r.SideZ, r.SideRadius), point(r.CapZ, r.CapRadius)
	if r.CapZ < r.SideZ {
		low, high = high, low
	}
	blend, delta := line(high, low), r.Delta
	if r.Round {
		center := point(r.SideZ, r.CapRadius)
		turn := (high.U-center.U)*(low.V-center.V) - (high.V-center.V)*(low.U-center.U)
		if turn > 0 {
			blend = sectionrecord.ArcSeg{Center: center, Start: high, End: low, TEnd: 1}
		} else {
			blend = sectionrecord.ArcSeg{Center: center, Start: low, End: high, TStart: 1}
		}
		// The two ends lie at slightly different distances from the centre where the setback was rounded.
		across, along := math.Abs(r.SideRadius-r.CapRadius), math.Abs(r.CapZ-r.SideZ)
		delta = proofbound.AbsSumUpper(delta, proofbound.UpRound(math.Abs(across-along)), proofbound.UlpOf(across), proofbound.UlpOf(along))
	}
	foot, top := point(low.U, 0), point(high.U, 0)
	local, err := RevolveProfileMoments(ctx, RevolveRecord{
		Profile: momentinput.Profile{Outer: sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{
			line(foot, top), line(top, high), blend, line(low, foot)}}},
		Den: revolveangle.FullTurn(), Phi1: 2 * math.Pi, DU: 1, SectionDelta: delta,
	})
	if err != nil {
		return Moments{}, err
	}
	u, v := proofarith.FloatRat(r.Center.U), proofarith.FloatRat(r.Center.V)
	if u == nil || v == nil {
		return refuse()
	}
	// The local axes are the turning axis and two radial directions, which stand for z, u and v.
	var linear [3][3]*big.Rat
	for i := range linear {
		for j := range linear[i] {
			linear[i][j] = new(big.Rat)
		}
	}
	for k, axis := range [3]int{2, 0, 1} {
		linear[r.Embed.Axis[axis]][k].SetInt64(int64(r.Embed.Sign[axis]))
	}
	var shift [3]*big.Rat
	shift[r.Embed.Axis[0]] = proofbound.RatMul(big.NewRat(int64(r.Embed.Sign[0]), 1), u)
	shift[r.Embed.Axis[1]] = proofbound.RatMul(big.NewRat(int64(r.Embed.Sign[1]), 1), v)
	shift[r.Embed.Axis[2]] = new(big.Rat)
	return Shift(Transform(roundOut(local), linear), shift), nil
}

// addTo adds the piece to a body's moments, or takes it off where it is a void.
func (r RimRecord) addTo(ctx context.Context, body Moments) (Moments, error) {
	piece, err := r.moments(ctx)
	if err != nil {
		return Moments{}, err
	}
	if r.Void {
		return Sub(body, piece), nil
	}
	return Add(body, piece), nil
}

// BlendedPrism is a prism with blended whole-circle rims. The rims' records use the prism's own frame.
type BlendedPrism struct {
	Prism PrismRecord
	Rims  []RimRecord
}

// OwnAxes places a rim in the axes of the frame that states it.
func OwnAxes() brepgeom.Embed {
	return brepgeom.Embed{Axis: [3]int{0, 1, 2}, Sign: [3]float64{1, 1, 1}}
}

// UnitInertia is the body's centroidal inertia at density one, read about anchor.
func (p BlendedPrism) UnitInertia(ctx context.Context, anchor r3.Vec) (UnitInertia, error) {
	world, err := p.WorldMoments(ctx, anchor)
	if err != nil {
		return UnitInertia{}, err
	}
	return worldUnitInertia(world)
}

// WorldMoments integrates the body about anchor: the sharp prism, less the straight piece between each rim's two levels
// (more where it is a void), and with the blended piece in its place.
func (p BlendedPrism) WorldMoments(ctx context.Context, anchor r3.Vec) (Moments, error) {
	local, err := prismFrameMoments(ctx, p.Prism)
	if err != nil {
		return Moments{}, err
	}
	for _, rim := range p.Rims {
		straight, err := prismFrameMoments(ctx, PrismRecord{Profile: *circleProfile(rim.Center, rim.SideRadius),
			Z0: math.Min(rim.SideZ, rim.CapZ), Z1: math.Max(rim.SideZ, rim.CapZ)})
		if err != nil {
			return Moments{}, err
		}
		if rim.Void {
			local = Add(local, straight)
		} else {
			local = Sub(local, straight)
		}
		if local, err = rim.addTo(ctx, local); err != nil {
			return Moments{}, err
		}
	}
	return worldMoments(local, p.Prism.Frame, p.Prism.Transform, anchor)
}
