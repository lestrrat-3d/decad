package breprecord

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/filletband"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/loopmotion"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// bandEndsOnFaces reports that fillet band b reaches no farther along the world
// axis g than the body's faces do, so the body's box need not read it. False
// proves nothing: the band's extent is then read.
//
// In the frame of the band's face F, a point of a patch is given by its place
// along the walk or around its centre and by its offset t from the walk, 0 to
// the radius r. At a fixed place its position in F's plane is linear in t, and
// its height runs from the side level to F's level without turning back. So
// along an axis in F's plane, and along F's normal, each such arc has both ends
// of its extent at t = 0 or t = r: on the side contour or on the cap contour. A
// straight walk's patch is a trapezoid in F's plane, so the ends of its cut
// rulings lie on the contours as well. (Along a slanted direction an arc's
// farthest point can lie between, and a sphere corner's patch has an arc of its
// own at the side level. Neither is answered here.)
//
// Both contours are edges of the body, so each lies on a second face. The cap
// contour lies on F. The side contour lies on the wall beside F, or on another
// band where two bands meet. Bands of one face F round different edges of F, so
// their side contours lie on different walls, and where every band belongs to F
// that second face is no band. The box reads every such face and charges the
// largest Delta, Z0Delta and Z1Delta among them, which hold what the rewrite
// added for an inexact radius or side level.
//
// Each such face shares an edge with the band, so the band's lump holds it. The box of that lump alone, which the search for
// a cavity's owner reads, therefore needs the band no more than the body's box does.
//
// The patches must have the shapes above: no corner restates its walks or
// widens a patch, the loop does not move, and the body stands where its record
// does.
func (bp Payload) bandEndsOnFaces(ctx context.Context, b LoopBand, g r3.Vec, work *freeform.FreeformWork) (bool, error) {
	f := bp.Faces[b.Face]
	if b.Kind != BandFillet || bp.Xform != r3.Identity() || len(bp.Junctions) != 0 ||
		b.Walks != nil || b.Corners != nil || b.SphereFaces != nil ||
		b.Motion != (loopmotion.Motion{}) {
		return false, nil
	}
	for _, axis := range []r3.Vec{f.Frame.U(), f.Frame.V(), f.Frame.N()} {
		if d := axis.Dot(g); d != 0 && d != 1 && d != -1 {
			return false, nil
		}
	}
	for _, o := range bp.LoopBands {
		if o.Face != b.Face {
			return false, nil
		}
	}
	fr, err := bp.Reads.Of(proofbound.NewWorkBudget(ctx), b.Orig, b.Setback.Dc, b.Setback.DcDelta, f.Role, work)
	if err != nil {
		return false, err
	}
	if fr.Loop.Gap != nil {
		return false, nil
	}
	for _, c := range fr.Loop.Corners {
		if c != filletband.Miter && c != filletband.Tangent && c != filletband.Reflex {
			return false, nil
		}
	}
	return true, nil
}
