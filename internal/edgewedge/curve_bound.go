package edgewedge

import (
	"math"
	"math/big"

	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// curveBound is the proven distance from every point of e's true curve to
// the held supporting circle: the bound the edge states, or, for a mesh
// Boolean result's retained rim, the one retainedRimBound proves from its two
// tags. It says nothing about where an open arc ends; the callers charge each
// end's own vertex bound. An edge with neither gives no bound.
func curveBound(e *topo.Edge) (float64, bool) {
	if e.CurveBounded {
		return e.CurveBound, true
	}
	return retainedRimBound(e)
}

// retainedRimBound proves a curve bound for a retained Circle3 or Arc3 of a
// mesh Boolean result (agent-docs/faceted-source-retention-design.md §10.2),
// which states none. It reads only a rim between a retained Plane and a
// retained Cylinder whose tags state no departure, whose plane normal U × V,
// cylinder axis and circle axis are exactly parallel, and whose circle radius
// is the cylinder's radius, both held in millimetres. The tags are then the
// true surfaces, and the true rim is the circle of the cylinder's radius about
// the exact point c* where the cylinder's axis meets the plane, in a plane
// parallel to the held circle's. Every true point therefore lies within
// |c* − c| of the held circle about c, and the bound is that distance, its
// three components summed and rounded upward from the exact rationals. Any
// other edge gives no bound.
func retainedRimBound(e *topo.Edge) (float64, bool) {
	if !e.RetainedCurve || len(e.Faces) != 2 {
		return 0, false
	}
	var center, axis r3.Vec
	var radius units.Value
	switch c := e.Curve.(type) {
	case surfacegeom.Circle3:
		center, axis, radius = c.Center, c.Axis, c.Radius
	case surfacegeom.Arc3:
		center, axis, radius = c.Center, c.Axis, c.Radius
	default:
		return 0, false
	}
	var plane surfacegeom.Plane
	var cyl surfacegeom.Cylinder
	var havePlane, haveCyl bool
	for _, f := range e.Faces {
		if !exactTag(f) {
			return 0, false
		}
		switch s := f.Surface.(type) {
		case surfacegeom.Plane:
			plane, havePlane = s, true
		case surfacegeom.Cylinder:
			cyl, haveCyl = s, true
		}
	}
	if !havePlane || !haveCyl || radius.Unit() != units.Millimeter || cyl.Radius.Unit() != units.Millimeter {
		return 0, false
	}
	held, err := radius.In(units.Millimeter)
	if err != nil {
		return 0, false
	}
	if tag, err := cyl.Radius.In(units.Millimeter); err != nil || tag != held {
		return 0, false
	}
	o, u, v := plane.Frame.Origin(), plane.Frame.U(), plane.Frame.V()
	for _, w := range []r3.Vec{center, axis, o, u, v, cyl.Origin, cyl.Axis} {
		if !proofbound.FiniteVec(w) {
			return 0, false
		}
	}
	n := proofarith.DvCross(proofarith.DyVec(u), proofarith.DyVec(v))
	a := proofarith.DyVec(cyl.Axis)
	if !proofarith.DvIsZero(proofarith.DvCross(n, a)) || !proofarith.DvIsZero(proofarith.DvCross(n, proofarith.DyVec(axis))) {
		return 0, false
	}
	den := proofarith.DvDot(n, a)
	if den.IsZero() {
		return 0, false
	}
	origin := proofarith.DyVec(cyl.Origin)
	// c* = O + a·t with t = n·(o − O) / (n·a): the axis line meets the plane.
	t := new(big.Rat).Quo(proofarith.DvDot(n, proofarith.DvSub(proofarith.DyVec(o), origin)).Rat(), den.Rat())
	bound := 0.0
	for i, c := range []float64{center.X, center.Y, center.Z} {
		exact := new(big.Rat).Mul(a[i].Rat(), t)
		exact.Add(exact, origin[i].Rat())
		bound = proofbound.AbsSumUpper(bound, proofarith.RationalFloatError(exact, c))
	}
	if math.IsNaN(bound) || math.IsInf(bound, 0) {
		return 0, false
	}
	return bound, true
}

// exactTag reports whether f is a retained face whose tag is its true
// surface: a mesh Boolean result's retained tag that states no departure, no
// wall charge and no extent displacement, and no revolve denotation.
func exactTag(f *topo.Face) bool {
	return f != nil && f.RetainedTag && f.TagDeparture == 0 && f.ExtentDelta == 0 &&
		(!f.HasAxialDelta || f.AxialDelta == 0) && f.Denoted == nil
}
