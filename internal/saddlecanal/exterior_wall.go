package saddlecanal

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// ExteriorWallFacet bounds the departure of a triangular facet from the
// wall graph over its XZ projection. Stretch bounds the graph's lift of
// distances in that projection. Patch builders account for the positions of
// their chart boundaries separately.
type ExteriorWallFacet struct{ Departure, Stretch float64 }

// BoundWallFacet reads a facet belonging to one of the two source wall charts.
// The caller identifies the wall from its source record before using the
// returned bounds.
func (s ExteriorCollar) BoundWallFacet(p [3]r3.Vec) (ExteriorWallFacet, error) {
	lo, hi := math.Inf(1), math.Inf(-1)
	for _, v := range p {
		if !proofbound.FiniteVec(v) {
			return ExteriorWallFacet{}, exteriorWallRefusal()
		}
		lo, hi = min(lo, v.X), max(hi, v.X)
	}
	join := s.WallOrigins[0].X
	if join != s.WallOrigins[1].X || lo < join && hi > join {
		return ExteriorWallFacet{}, exteriorWallRefusal()
	}
	chart := 0
	if lo >= join {
		chart = 1
	}
	if !(s.WallRadii[chart] > 0) || proofbound.IsNonFinite(s.WallRadii[chart]) {
		return ExteriorWallFacet{}, exteriorWallRefusal()
	}
	r := intervaljet.Point(s.WallRadii[chart])
	o := s.WallOrigins[chart]
	x := intervaljet.Interval{Lo: lo, Hi: hi}.Sub(intervaljet.Point(o.X))
	height, ok := r.Sq().Sub(x.Sq()).Sqrt()
	if !ok || !height.FiniteOrdered() || height.Lo <= 0 {
		return ExteriorWallFacet{}, exteriorWallRefusal()
	}
	var corner float64
	for _, v := range p {
		d := intervaljet.Point(v.X).Sub(intervaljet.Point(o.X))
		height, ok := r.Sq().Sub(d.Sq()).Sqrt()
		if !ok {
			return ExteriorWallFacet{}, exteriorWallRefusal()
		}
		corner = max(corner, height.Add(intervaljet.Point(o.Y)).Sub(intervaljet.Point(v.Y)).Abs())
	}
	slope, ok := x.Div(height)
	curvature, curvOK := r.Sq().Div(height.Sq().Mul(height))
	stretch, stretchOK := intervaljet.Point(1).Add(slope.Sq()).Sqrt()
	if !ok || !curvOK || !stretchOK {
		return ExteriorWallFacet{}, exteriorWallRefusal()
	}
	width := intervaljet.Interval{Lo: lo, Hi: hi}.Width()
	chord := proofbound.ProductUpper(curvature.Hi, proofbound.DivUpper(proofbound.ProductUpper(width, width), 8))
	departure := proofbound.AbsSumUpper(chord, corner)
	if proofbound.IsNonFinite(departure) || !stretch.FiniteOrdered() {
		return ExteriorWallFacet{}, exteriorWallRefusal()
	}
	return ExteriorWallFacet{Departure: departure, Stretch: stretch.Hi}, nil
}

func exteriorWallRefusal() error {
	return fmt.Errorf("%w: exterior wall facet has no finite chart enclosure", decaderr.ErrUnsupported)
}
