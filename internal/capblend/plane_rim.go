package capblend

import (
	"math"

	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/capplane"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// rimBand is a circular chamfer band patch whose cap directrix is a whole-circle cap edge, kept until the cap face
// that owns the edge exists.
type rimBand struct {
	patch *topo.Face
	edge  *topo.Edge
	start bool
}

// rimBandOf reads a built band for the PlaneRim producer: a single circular patch whose only cap coedge is a whole
// circle (wholeCircleEdge) with a proven zero curve bound. Anything else states no record and refuses nothing.
func rimBandOf(band BandResult, start, draft bool) (rimBand, bool) {
	if draft || len(band.Patches) != 1 || len(band.CapCo) != 1 {
		return rimBand{}, false
	}
	patch, edge := band.Patches[0], band.CapCo[0].Edge
	if _, cone := patch.Surface.(surfacegeom.Cone); !cone {
		return rimBand{}, false
	}
	if _, circle := edge.Curve.(surfacegeom.Circle3); !circle || edge.Start != edge.End ||
		!edge.CurveBounded || edge.CurveBound != 0 {
		return rimBand{}, false
	}
	return rimBand{patch: patch, edge: edge, start: start}, true
}

// setPlaneRim states the band's PlaneRim (agent-docs/faceted-source-retention-design.md §3.6) on its patch, given
// capFace, the cap face that holds the band's cap edge in its loops.
//
// The cap edge's zero curve bound (prismrecord.CircleCurveBound is a sum of proven terms) says the held circle is
// the denoted cap directrix. The denoted band runs from that directrix at the cap level to the side directrix at
// the side level, and every other point lies strictly between the two levels, so the patch meets the cap plane only
// in its directrix (Claim P) and lies on the body's side of it (Claim S). The plane is the cap face's tag plane,
// which must be exactly the plane the cap's record denotes, and the held circle's centre and axis must lie in it
// and along its normal exactly. A condition that fails gives no record.
func setPlaneRim(capFace *topo.Face, b rimBand) {
	plane, ok := capplane.OfFace(capFace)
	if !ok {
		return
	}
	tag, ok := capFace.Surface.(surfacegeom.Plane)
	if !ok || !plane.HoldsFrame(tag.Frame) {
		return
	}
	circle, ok := b.edge.Curve.(surfacegeom.Circle3)
	if !ok {
		return
	}
	radius, err := circle.Radius.In(units.Millimeter)
	if err != nil || !(radius > 0) || math.IsInf(radius, 0) || !plane.Holds(circle.Center) {
		return
	}
	normal, okN := massmoment.ExactVec(tag.Frame.N())
	axis, okA := massmoment.ExactVec(circle.Axis)
	if !okN || !okA || !capplane.Parallel(normal, axis) {
		return
	}
	// The cap face's outward normal is the tag's N, or its negation on a reversed face, and the body lies on the
	// other side of the cap plane.
	side := int8(-1)
	if capFace.Reversed {
		side = 1
	}
	b.patch.PlaneRim = &topo.PlaneRim{
		O: tag.Frame.Origin(), N: tag.Frame.N(), C: circle.Center, R: radius, Side: side,
	}
}
