package prismrecord

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/r3"
)

// Build refuses a record whose area, box or centroid is not finite, and a wall with no direction. ReadVolume answers only
// inside these limits, where none of those can happen, and leaves every other record to Build.
const (
	// volumeReadLimit is the largest magnitude of any recorded length or parameter.
	volumeReadLimit = 1e30
	// volumeReadFloor is the least region area, line chord and circular radius.
	volumeReadFloor = 1e-30
	// volumeReadResult is the largest area bound, perimeter and volume.
	volumeReadResult = 1e100
)

// ReadVolume reads the volume and bound Build publishes for pp, bit for bit, without building the body. charge is the map
// charge of pp's own frame and placement. It covers a solid with no hole, blend, inset or kept walks whose section holds
// only lines, arcs and circles. ok is false for every other record and for any Build might refuse: the caller builds it,
// and Build answers as it always does.
func ReadVolume(ctx context.Context, pp Payload, charge massmoment.MapCharge) (float64, float64, bool) {
	if ctx.Err() != nil || ctx.Value(prismWitnessKey{}) != nil || !volumeReadable(pp) {
		return 0, 0, false
	}
	work := freeform.NewFreeformWork()
	ig, captured, err := pp.Profile.EvaluatorAreaWithAnalyticWalksContext(ctx, work)
	if err != nil || !(ig.Area >= volumeReadFloor) {
		return 0, 0, false
	}
	height := proofbound.BoundedSub(pp.Z1Scalar(), pp.Z0Scalar())
	if !(height.Value > 0) {
		return 0, 0, false
	}
	walks := captured
	if walks.Reusable(pp.Profile) {
		walks.Profile = pp.Profile
	} else if walks, err = momentinput.ResolveProfileWalks(pp.Profile, work); err != nil {
		return 0, 0, false
	}

	// The builder's own order: each recorded walk's length with the section's
	// displacement, added along the loop, then the loop added to the perimeter.
	allow := proofbound.SectionDisplacementLength(pp.SectionDelta, 1)
	total := proofbound.BoundedScalar{}
	for _, w := range walks.LoopWalks(0) {
		switch w.Kind {
		case survey2d.WalkLine:
			if !(max(math.Abs(w.TanInU), math.Abs(w.TanInV)) >= volumeReadFloor) {
				return 0, 0, false
			}
		case survey2d.WalkCircular:
			if !(w.Radius >= volumeReadFloor) {
				return 0, 0, false
			}
		default:
			return 0, 0, false
		}
		total = proofbound.BoundedAdd(total, proofbound.MeasuredScalar(w.Length, proofbound.AbsSumUpper(w.LengthBound, allow)))
	}
	perimeter := proofbound.BoundedAdd(proofbound.BoundedScalar{}, total)
	regionArea := sectionRegionArea(pp, ig, len(pp.Profile.Outer.Segments), perimeter)
	volume := proofbound.BoundedMul(regionArea, height)
	bound := volume.Bound
	if charge != (massmoment.MapCharge{}) {
		bound = charge.VolumeOf(volume).Bound
	}
	for _, v := range [...]float64{regionArea.Bound, perimeter.Value, perimeter.Bound, volume.Value, bound} {
		if !(math.Abs(v) <= volumeReadResult) {
			return 0, 0, false
		}
	}
	if ctx.Err() != nil {
		return 0, 0, false
	}
	return volume.Value, bound, true
}

// volumeReadable reports whether pp is in ReadVolume's class with every recorded number within volumeReadLimit.
func volumeReadable(pp Payload) bool {
	if pp.SurfaceResult || pp.tube != nil || pp.Walks != nil || len(pp.BlendSegs) != 0 || len(pp.Profile.Holes) != 0 {
		return false
	}
	within := func(values ...float64) bool {
		for _, v := range values {
			if !(math.Abs(v) <= volumeReadLimit) {
				return false
			}
		}
		return true
	}
	vec := func(v r3.Vec) bool { return within(v.X, v.Y, v.Z) }
	point := func(p sectionrecord.Point2) bool { return within(p.U, p.V) }
	if !within(pp.Z0, pp.Z1, pp.Z0Delta, pp.Z1Delta, pp.SectionDelta) ||
		!vec(pp.Frame.Origin()) || !vec(pp.Xform.Translation()) {
		return false
	}
	for _, segment := range pp.Profile.Outer.Segments {
		switch s := segment.(type) {
		case sectionrecord.LineSeg:
			if !point(s.Start) || !point(s.End) || !within(s.TStart, s.TEnd) {
				return false
			}
		case sectionrecord.ArcSeg:
			if !point(s.Center) || !point(s.Start) || !point(s.End) || !within(s.TStart, s.TEnd) {
				return false
			}
		case sectionrecord.CircleSeg:
			if !point(s.Center) || !within(s.Radius.Base(), s.TStart, s.TEnd) {
				return false
			}
		default:
			return false
		}
	}
	return true
}
