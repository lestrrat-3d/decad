package export

import (
	"context"
	"fmt"

	"github.com/lestrrat-3d/decad"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/step"
	"github.com/lestrrat-3d/step/ap214"
	"github.com/lestrrat-3d/units"
)

// supportsAnalyticSpherePatch admits a sphere face of one loop that is either
// one full circle, of any size, or at least three arcs of great circles, centred on the
// sphere within statedUncertainty. A box corner's fillet ball is three quarter arcs
// about the corner's three axes; a ball that sinks into a flat wall, and a revolved hemisphere, are bounded by one
// circle. A sphere with no loop is
// the complete-surface arm's (admitClosedSTEP).
func supportsAnalyticSpherePatch(loop *decad.Loop, sphere decad.Sphere) bool {
	if supportsAnalyticCircleLoop(loop) {
		return true
	}
	coedges := loop.CoEdges()
	for _, ce := range coedges {
		arc, ok := ce.Edge().Curve().(decad.Arc3)
		if !ok || !(arc.Center.Sub(sphere.Center).Len() <= statedUncertainty) {
			return false
		}
	}
	return len(coedges) >= 3
}

// addSphereFace writes a sphere patch (supportsAnalyticSpherePatch) as a
// SPHERICAL_SURFACE at its Center with its Radius, placed about the world's
// z axis. The STEP surface's normal points away from the centre, so the
// face sense is the face's outward normal at its first vertex against that
// direction, and its loop is walked as patchWalks decided.
func (b *analyticSTEPBuilder) addSphereFace(ctx context.Context, face *decad.Face, sphere decad.Sphere) (step.Reference, error) {
	radius, err := sphere.Radius.In(units.Millimeter)
	if err != nil {
		return 0, err
	}
	p := face.Loops()[0].CoEdges()[0].Start().Position().Value
	own, ok := p.Sub(sphere.Center).Normalize()
	if !ok {
		return 0, fmt.Errorf("%w: sphere patch vertex is its centre", decad.ErrDegenerate)
	}
	normal, err := face.NormalAt(p)
	if err != nil {
		return 0, err
	}
	placement := b.addPlacement(sphere.Center, r3.NewVec(0, 0, 1), r3.NewVec(1, 0, 0))
	surface := b.Add(ap214.SphericalSurface("", placement, step.Real(radius)))
	return b.addWalkedLoopFace(ctx, face, surface, normal.Value.Dot(own) > 0)
}
