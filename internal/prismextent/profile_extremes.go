package prismextent

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// ProfileBoundaryExtremes is ProfileBoundaryReach with the larger of its two
// bounds standing for both ends.
func ProfileBoundaryExtremes(ctx context.Context, profile momentinput.Profile, gu, gv float64, work *freeform.FreeformWork, walks *momentinput.ProfileWalks) (float64, float64, float64, error) {
	reach, err := ProfileBoundaryReach(ctx, profile, gu, gv, work, walks)
	if err != nil {
		return 0, 0, 0, err
	}
	return reach.Lo, reach.Hi, math.Max(reach.LoBound, reach.HiBound), nil
}

// ProfileBoundaryReach reads the boundary extremes of a recorded profile's
// outer loop and holes along (gu, gv), resolving each segment walk or reading
// it from walks.
func ProfileBoundaryReach(ctx context.Context, profile momentinput.Profile, gu, gv float64, work *freeform.FreeformWork, walks *momentinput.ProfileWalks) (Reach, error) {
	if err := freeform.RequireFiniteDirection(gu, gv); err != nil {
		return Reach{}, err
	}
	if walks != nil && !walks.Matches(profile) {
		return Reach{}, momentinput.ErrResolvedWalksMismatch
	}
	loops := append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...)
	counts := make([]int, len(loops))
	for li, loop := range loops {
		counts[li] = len(loop.Segments)
	}
	return BoundaryReachContext(ctx, gu, gv, work, counts, func(li, si int) (survey2d.SegmentWalk, error) {
		return momentinput.ResolveOrRead(loops[li].Segments[si], work, walks, li, si)
	})
}

// FreeformReach is ProfileBoundaryReach over the profile's free-form segments
// alone. It reports false when the profile has none.
func FreeformReach(ctx context.Context, profile momentinput.Profile, gu, gv float64, work *freeform.FreeformWork) (Reach, bool, error) {
	if err := freeform.RequireFiniteDirection(gu, gv); err != nil {
		return Reach{}, false, err
	}
	var walks []survey2d.SegmentWalk
	for _, loop := range append([]sectionrecord.LoopRecord{profile.Outer}, profile.Holes...) {
		for _, seg := range loop.Segments {
			w, err := boundarywalk.WalkOf(seg, work)
			if err != nil {
				return Reach{}, false, err
			}
			if w.Kind == survey2d.WalkFreeform {
				walks = append(walks, w)
			}
		}
	}
	if len(walks) == 0 {
		return Reach{}, false, nil
	}
	reach, err := BoundaryReachContext(ctx, gu, gv, work, []int{len(walks)}, func(_, si int) (survey2d.SegmentWalk, error) {
		return walks[si], nil
	})
	return reach, err == nil, err
}
