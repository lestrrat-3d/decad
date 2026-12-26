package revolveplan

import (
	"context"
	"errors"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// AxisCorners reports that the outer loop may touch the axis at a corner between two swept walls. In a solid's partial turn
// the walls and the two caps close one ring of faces about that point. A full turn has no caps there, nor has a sheet, so
// the two walls would meet in the point alone.
func (rp Payload) AxisCorners() bool { return !rp.Full && !rp.SurfaceResult }

// PinchedOnAxis reports that the body meets itself at a single point of its axis. It reads the walls that the build and the
// mesh read, where a corner within Ax.SnapTol of the axis lies on it, also one that is proven clear of it.
func (rp Payload) PinchedOnAxis(ctx context.Context) (bool, error) {
	return rp.pinchedOnAxis(ctx, nil)
}

func (rp Payload) pinchedOnAxis(ctx context.Context, walks *momentinput.ProfileWalks) (bool, error) {
	walks = walks.Uncharged(rp.Profile)
	for li, loop := range append([]sectionrecord.LoopRecord{rp.Profile.Outer}, rp.Profile.Holes...) {
		if li == 0 && rp.AxisCorners() {
			continue
		}
		resolved, err := revolveaxis.ResolveLoopWithFreeform(ctx, loop, freeform.NewFreeformWork(), "the axis contact audit",
			rp.ChargedWalk, rp.Ax.SnapTol, rp.Ax.FreeformLower, loopWalks(walks, li))
		if err != nil {
			return false, err
		}
		if resolved.AxisCorner() {
			return true, nil
		}
	}
	return false, nil
}

// RefusePinch refuses a drawn section whose sweep would pinch on the axis. A Boolean keeps such a result, and Verify
// reports it. walks, which may be nil, is what the recorded-area check kept of the profile.
func (rp Payload) RefusePinch(ctx context.Context, walks *momentinput.ProfileWalks) error {
	pinched, err := rp.pinchedOnAxis(ctx, walks)
	if err == nil && pinched {
		err = fmt.Errorf(`%w: the boundary touches the revolve axis at a corner, where this sweep pinches the surface to a single point`, decaderr.ErrDegenerate)
	}
	return err
}

// loopWalks is loop li of an uncharged resolution, and nil of none.
func loopWalks(walks *momentinput.ProfileWalks, li int) []survey2d.SegmentWalk {
	if walks == nil {
		return nil
	}
	return walks.LoopWalks(li)
}

// ResolveDrawnProfile is ResolveAxisSide for a solid's section. Where the axis audit refuses a whole circle that touches
// the axis, the profile it returns is that circle cut at the touching point. A circle that the audit takes keeps its record.
func ResolveDrawnProfile(
	ctx context.Context, profile momentinput.Profile, line revolveaxis.Line2, work *freeform.FreeformWork,
	walks *momentinput.ProfileWalks,
) (momentinput.Profile, revolveaxis.Frame, float64, error) {
	ax, side, err := resolveAxisSide(ctx, profile, line, work, walks)
	if errors.Is(err, revolveaxis.ErrClosedContact) {
		if cut, ok := openAtAxis(profile, line); ok {
			profile = cut
			ax, side, err = ResolveAxisSide(ctx, profile, line, work)
		}
	}
	return profile, ax, side, err
}

// openAtAxis cuts a whole outer circle at its point nearest the axis, so that its record has a corner there. The axis audit
// has decided that the circle touches the axis.
// ok is false for any other profile.
// Both pieces keep the circle's own center and radius, so they denote the drawn curve wherever the cut is rounded to.
func openAtAxis(profile momentinput.Profile, line revolveaxis.Line2) (cut momentinput.Profile, ok bool) {
	if len(profile.Outer.Segments) != 1 {
		return profile, false
	}
	circle, ok := profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok || math.Abs(circle.TEnd-circle.TStart) != 1 {
		return profile, false
	}
	rho := (circle.Center.V-line.AV)*line.DU - (circle.Center.U-line.AU)*line.DV
	at := math.Atan2(-rho*line.DU, rho*line.DV) / (2 * math.Pi)
	if at < 0 {
		at++
	}
	if at <= 0 || at >= 1 { // the touching point is the circle's own start
		at = 0.5
	}
	first, second := circle, circle
	first.TEnd, second.TStart = at, at
	profile.Outer = sectionrecord.LoopRecord{Segments: []sectionrecord.CurveSegment{first, second}}
	return profile, true
}
