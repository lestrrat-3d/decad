package capblend

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/capplane"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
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
	rim := &topo.PlaneRim{
		O: tag.Frame.Origin(), N: tag.Frame.N(), C: circle.Center, R: radius, Side: side,
	}
	rim.K, rim.H = bandSlope(b, circle, rim)
	b.patch.PlaneRim = rim
}

// bandSlope reads the band's Claim C (agent-docs/faceted-source-retention-design.md §3.6): the slope K and height H
// of the ruled cone between the cap directrix and a side directrix that is also a whole circle with a zero curve
// bound on the same axis. Both are zero when any condition fails. The denoted band is the cone between two exact
// coaxial circles (coneSurface), so K = (sideRadius - capRadius)/(sideLevel - capLevel) is exact when the held
// circles are the denoted ones. The record's N must be exactly a unit vector, so a level difference is a depth, and
// K and H must be floats that equal the exact quotient and level difference.
func bandSlope(b rimBand, capCircle surfacegeom.Circle3, rim *topo.PlaneRim) (k, h float64) {
	normal, ok := massmoment.ExactVec(rim.N)
	if !ok || capplane.Dot(normal, normal).Cmp(big.NewRat(1, 1)) != 0 {
		return 0, 0
	}
	var side *topo.Edge
	for _, loop := range b.patch.Loops {
		for _, ce := range loop.CoEdges {
			e := ce.Edge
			if e == b.edge {
				continue
			}
			if _, circle := e.Curve.(surfacegeom.Circle3); circle && e.Start == e.End && e.CurveBounded && e.CurveBound == 0 {
				if side != nil && side != e {
					return 0, 0
				}
				side = e
			}
		}
	}
	if side == nil {
		return 0, 0
	}
	sideCircle, ok := side.Curve.(surfacegeom.Circle3)
	if !ok {
		return 0, 0
	}
	capR, errC := capCircle.Radius.In(units.Millimeter)
	sideR, errS := sideCircle.Radius.In(units.Millimeter)
	axis, okA := massmoment.ExactVec(sideCircle.Axis)
	if errC != nil || errS != nil || !okA || !(sideR > 0) || !capplane.Parallel(normal, axis) {
		return 0, 0
	}
	centres := [2][3]*big.Rat{}
	for i, c := range []r3.Vec{capCircle.Center, sideCircle.Center} {
		if centres[i], ok = massmoment.ExactVec(c); !ok {
			return 0, 0
		}
	}
	var diff [3]*big.Rat
	for i := range diff {
		diff[i] = new(big.Rat).Sub(centres[1][i], centres[0][i])
	}
	if !capplane.Parallel(normal, diff) {
		return 0, 0
	}
	level := capplane.Dot(diff, normal)
	if rim.Side < 0 {
		level.Neg(level)
	}
	dr := new(big.Rat).Sub(proofarith.FloatRat(sideR), proofarith.FloatRat(capR))
	if level.Sign() <= 0 || dr.Sign() == 0 {
		return 0, 0
	}
	slope := new(big.Rat).Quo(dr, level)
	kf, _ := slope.Float64()
	hf, _ := level.Float64()
	if exact := proofarith.FloatRat(kf); exact == nil || exact.Cmp(slope) != 0 {
		return 0, 0
	}
	if exact := proofarith.FloatRat(hf); exact == nil || exact.Cmp(level) != 0 {
		return 0, 0
	}
	return kf, hf
}
