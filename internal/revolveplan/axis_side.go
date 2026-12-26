package revolveplan

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismextent"
	"github.com/lestrrat-3d/decad/internal/revolveaxis"
)

// ResolveAxisSide scans the record, asks revolveaxis to decide its side, then
// audits each walk for axis contact and charges any snapped endpoint.
func ResolveAxisSide(
	ctx context.Context, profile momentinput.Profile, line revolveaxis.Line2, work *freeform.FreeformWork,
) (revolveaxis.Frame, float64, error) {
	return resolveAxisSide(ctx, profile, line, work, nil)
}

// resolveAxisSide is ResolveAxisSide reading walks, which may be nil, where they are profile's own uncharged resolution.
func resolveAxisSide(
	ctx context.Context, profile momentinput.Profile, line revolveaxis.Line2, work *freeform.FreeformWork,
	walks *momentinput.ProfileWalks,
) (revolveaxis.Frame, float64, error) {
	walks = walks.Uncharged(profile)
	nU, nV := -line.DV, line.DU
	radial, err := prismextent.ProfileBoundaryReach(ctx, profile, nU, nV, work, walks)
	if err != nil {
		return revolveaxis.Frame{}, 0, err
	}
	zlo, zhi, zBound, err := prismextent.ProfileBoundaryExtremes(ctx, profile, line.DU, line.DV, work, walks)
	if err != nil {
		return revolveaxis.Frame{}, 0, err
	}

	// The side gate charges the scan's dot-product rounding separately from
	// the positional bounds returned with the extremes.
	coordUpper, err := momentinput.CoordinateEnvelope(profile, work, walks)
	if err != nil {
		return revolveaxis.Frame{}, 0, err
	}
	resolved, err := revolveaxis.ResolveSide(line, revolveaxis.SideExtremes{
		RLo: radial.Lo, RHi: radial.Hi, RLoBound: radial.LoBound, RHiBound: radial.HiBound,
		ZLo: zlo, ZHi: zhi, ZBound: zBound,
		CoordUpper: coordUpper,
	})
	if err != nil {
		return revolveaxis.Frame{}, 0, err
	}
	ax := resolved.Frame
	ax.RadialAdmitAllow = resolved.RadialAdmitAllow
	ax.RadialProof = resolved.RadialProof
	ax.AxialExtentUpper = resolved.AxialExtentUpper
	ax.FreeformLower = ax.RadialLower
	if ax.FreeformLower <= 0 {
		// The region reaches the axis. Its free-form segments may still be
		// clear of it, which is all their wall needs.
		reach, found, err := prismextent.FreeformReach(ctx, profile, nU, nV, work)
		if err != nil {
			return revolveaxis.Frame{}, 0, err
		}
		if found {
			ax.FreeformLower = revolveaxis.ClearanceBelow(line, resolved.Side,
				reach.Lo, reach.Hi, reach.LoBound, reach.HiBound, coordUpper)
		}
	}
	snap, err := revolveaxis.AuditProfileAxisContact(ax, profile, work, walks)
	if err != nil {
		return revolveaxis.Frame{}, 0, err
	}
	ax.Snap = snap
	return ax, resolved.Side, nil
}
