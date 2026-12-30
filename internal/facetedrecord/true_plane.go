package facetedrecord

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/capplane"
	"github.com/lestrrat-3d/decad/internal/massmoment"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/surfaceplace"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// SourceTruePlane returns the TruePlane of the group g that a mesh Boolean copies from the operand face f
// (agent-docs/faceted-source-retention-design.md §3.7). A face that carries one for its tag hands it on, whatever
// departure the group states. A face its feature built speaks by FaceTruePlane, unless the group states a departure. It is
// nil for a group that is no retained plane, for a face whose corners fix no plane, and for a retained face that carries
// none: what its corners reach is for the reader to say. A NoTruePlane goes on whatever the group is.
func SourceTruePlane(g Group, f *topo.Face) *topo.TruePlane {
	if f.TruePlane.Unproven() {
		return f.TruePlane
	}
	tag, ok := g.Surface.(surfacegeom.Plane)
	if !ok || !g.Retained {
		return nil
	}
	if f.TruePlane.Names(tag) {
		return f.TruePlane
	}
	if f.RetainedTag || g.Denoted != nil || g.NormalBound != 0 || g.AxialDelta != 0 || g.ExtentDelta != 0 {
		return nil
	}
	return FaceTruePlane(tag, f).WithDrawn(f.Truth().Drawn)
}

// SourceAreaPlane returns the AreaPlane of the group g that a mesh Boolean copies from the operand face f, g holding its
// TruePlane already. A face that carries one for its tag hands it on. placed says that a placement's rounding is all that
// g departs from its tag by: the corners of a face its feature built still show its true plane then.
func SourceAreaPlane(g Group, f *topo.Face, placed bool) *topo.TruePlane {
	tag, ok := g.Surface.(surfacegeom.Plane)
	if !ok || g.TruePlane != nil || !g.onOnePlane() {
		return nil
	}
	if stated := f.Truth().AreaPlane; stated.Names(tag) {
		return stated
	}
	if !placed || f.RetainedTag {
		return nil
	}
	return FaceTruePlane(tag, f)
}

// forArea is g with its AreaPlane for its TruePlane.
func (g Group) forArea() Group {
	g.TruePlane = g.AreaPlane
	return g
}

// PlacedAreaPlane is PlacedTruePlane for g's AreaPlane.
func PlacedAreaPlane(g Group, moved surfacegeom.Surface, delta r3.Transform) *topo.TruePlane {
	return PlacedTruePlane(g.forArea(), moved, delta)
}

// FaceTruePlane reads a TruePlane for tag from f: the tag itself when it holds the plane f's CapRecord denotes exactly,
// which its maker states whatever corners the cap has, and otherwise what the corners of f show (CornersTruePlane).
func FaceTruePlane(tag surfacegeom.Plane, f *topo.Face) *topo.TruePlane {
	if recorded, ok := capplane.OfFace(f); ok && recorded.HoldsFrame(tag.Frame) {
		return topo.ExactTruePlane(tag)
	}
	return CornersTruePlane(tag, faceCorners(f))
}

// CornersTruePlane reads a TruePlane for tag from corners, each of which the true plane passes by within its bound. It is
// nil when no three of them lie apart: fewer fix no plane, however exact they are. It is the tag itself when the corners
// fix a plane, all of them are exact and all lie in the plane of tag, decided in exact arithmetic, and otherwise three
// corners with their bounds.
func CornersTruePlane(tag surfacegeom.Plane, corners []topo.TrueCorner) *topo.TruePlane {
	apart, ok := CornersApart(corners)
	if !ok {
		return nil
	}
	if cornersOnTag(tag, corners) && fixPlane(apart) {
		return topo.ExactTruePlane(tag)
	}
	return topo.TruePlaneThrough(tag, apart)
}

// fixPlane reports whether three exact corners lie on no common line, decided in exact arithmetic: the floats of
// CornersApart may part corners that lie on one.
func fixPlane(c [3]topo.TrueCorner) bool {
	var at [3][3]*big.Rat
	for i := range c {
		p, ok := massmoment.ExactVec(c[i].At)
		if !ok {
			return false
		}
		at[i] = p
	}
	for i := 1; i < 3; i++ {
		for k := range 3 {
			at[i][k] = new(big.Rat).Sub(at[i][k], at[0][k])
		}
	}
	return !ratZero(ratCross(at[1], at[2]))
}

// faceCorners lists the start and the end of every edge use of f. A face with a corner that has no finite reading has none.
func faceCorners(f *topo.Face) []topo.TrueCorner {
	var out []topo.TrueCorner
	for _, loop := range f.Loops {
		for _, ce := range loop.CoEdges {
			for _, v := range [2]*topo.Vertex{ce.Edge.Start, ce.Edge.End} {
				if v == nil {
					continue
				}
				c := topo.TrueCorner{At: v.Position, Bound: v.Bound.Base()}
				if !(c.Bound >= 0) || proofbound.IsNonFinite(c.Bound) || !finitePoint(c.At) {
					return nil
				}
				out = append(out, c)
			}
		}
	}
	return out
}

// ClosestFacePlane is the plane through three corners that fixes the true plane of f most closely: those truth or the
// AreaPlane of f states, or three of f's own (TightCorners). f has one true plane, and truth states it. No distance of a
// true point from it is stated.
func ClosestFacePlane(f *topo.Face, truth *topo.TruePlane) (meshbool.SourcePlane, bool) {
	own, _ := TightCorners(faceCorners(f))
	return closestPlane(0, own, truth, areaPlaneOf(f))
}

func areaPlaneOf(f *topo.Face) *topo.TruePlane {
	if stated := f.Truth().AreaPlane; stated.Names(f.Surface) {
		return stated
	}
	return nil
}

// closestPlane is the plane through own, or through the corners one of stated names, that lies closest to the true one,
// for a true piece within reach of every one of those corners. own all in one point names none.
func closestPlane(reach float64, own [3]topo.TrueCorner, stated ...*topo.TruePlane) (best meshbool.SourcePlane, ok bool) {
	try := func(corners [3]topo.TrueCorner) {
		if p, named := meshbool.SourcePlaneOfCorners(corners, reach); named && (!ok || p.Tilt() < best.Tilt()) {
			best, ok = p, true
		}
	}
	try(own)
	for _, s := range stated {
		if corners, through := s.Corners(); through {
			try(corners)
		}
	}
	return best, ok
}

func finitePoint(p r3.Vec) bool {
	return !proofbound.IsNonFinite(p.X) && !proofbound.IsNonFinite(p.Y) && !proofbound.IsNonFinite(p.Z)
}

// cornersOnTag reports whether every corner is exact and lies in the plane of tag.
func cornersOnTag(tag surfacegeom.Plane, corners []topo.TrueCorner) bool {
	for _, c := range corners {
		if c.Bound != 0 {
			return false
		}
	}
	o, u, v := tag.Frame.Origin(), tag.Frame.U(), tag.Frame.V()
	// A normal along one axis leaves one coordinate to compare.
	switch {
	case u.X == 0 && v.X == 0:
		return !cornerOff(corners, func(p r3.Vec) bool { return p.X != o.X })
	case u.Y == 0 && v.Y == 0:
		return !cornerOff(corners, func(p r3.Vec) bool { return p.Y != o.Y })
	case u.Z == 0 && v.Z == 0:
		return !cornerOff(corners, func(p r3.Vec) bool { return p.Z != o.Z })
	}
	ro, okO := massmoment.ExactVec(o)
	ru, okU := massmoment.ExactVec(u)
	rv, okV := massmoment.ExactVec(v)
	if !okO || !okU || !okV {
		return false
	}
	n := ratCross(ru, rv)
	if ratZero(n) {
		return false
	}
	return !cornerOff(corners, func(p r3.Vec) bool {
		rp, ok := massmoment.ExactVec(p)
		if !ok {
			return true
		}
		s := new(big.Rat)
		for k := range 3 {
			d := new(big.Rat).Sub(rp[k], ro[k])
			s.Add(s, d.Mul(d, n[k]))
		}
		return s.Sign() != 0
	})
}

func cornerOff(corners []topo.TrueCorner, off func(p r3.Vec) bool) bool {
	for _, c := range corners {
		if off(c.At) {
			return true
		}
	}
	return false
}

// CornersApart picks three corners that fix a plane well: the first, the one farthest from it, and the one farthest from
// the line through those two, the earlier one of equals. The order of corners alone decides, and the choice only says how
// wide the reading is, so plain floats make it. It is false when all corners lie on one line.
func CornersApart(corners []topo.TrueCorner) ([3]topo.TrueCorner, bool) {
	if len(corners) < 3 {
		return [3]topo.TrueCorner{}, false
	}
	out := [3]topo.TrueCorner{corners[0], corners[0], corners[0]}
	far := 0.0
	for _, c := range corners {
		d := c.At.Sub(out[0].At)
		if l := d.Dot(d); l > far {
			far, out[1] = l, c
		}
	}
	along := out[1].At.Sub(out[0].At)
	wide := 0.0
	for _, c := range corners {
		n := along.Cross(c.At.Sub(out[0].At))
		if l := n.Dot(n); l > wide {
			wide, out[2] = l, c
		}
	}
	return out, wide > 0
}

// PlacedTruePlane returns what a placement by delta leaves of g's TruePlane, g the group before the move and moved its tag
// after it.
func PlacedTruePlane(g Group, moved surfacegeom.Surface, delta r3.Transform) *topo.TruePlane {
	if _, ok := moved.(surfacegeom.Plane); !ok || g.TruePlane.Unproven() || !g.TruePlane.Names(g.Surface) {
		return g.TruePlane.Untagged()
	}
	linear, err := massmoment.PlacementRotation(delta)
	if err != nil {
		return nil
	}
	charge, err := massmoment.MapChargeOf(linear)
	if err != nil {
		return nil
	}
	shift, ok := massmoment.ExactVec(delta.Translation())
	if !ok {
		return nil
	}
	return mappedTruePlane(g, moved, linear, shift, proofbound.AbsSumUpper(1, charge.Stretch))
}

// mappedTruePlane returns what the exact affine map x -> linear*x + shift, which lengthens no distance by more than the
// factor grow, leaves of g's TruePlane. The corners take the same map and state the rounding of their new coordinates. A
// tag that is the true plane stays so only when the map carries it exactly onto moved. Where either fails nothing is left:
// the corners of the moved face still fix its one plane. NoTruePlane stays what it is under every map. The result is a new
// statement, and g keeps its own.
func mappedTruePlane(g Group, moved surfacegeom.Surface, linear [3][3]*big.Rat, shift [3]*big.Rat, grow float64) *topo.TruePlane {
	tag, ok := g.Surface.(surfacegeom.Plane)
	next, okNext := moved.(surfacegeom.Plane)
	if !ok || !okNext || g.TruePlane.Unproven() || !g.TruePlane.Names(tag) {
		return g.TruePlane.Untagged()
	}
	corners, through := g.TruePlane.Corners()
	if !through {
		if !planeImageIsTag(tag, next, linear, shift) {
			return nil
		}
		return topo.ExactTruePlane(next)
	}
	for i, c := range corners {
		at, ok := massmoment.ExactVec(c.At)
		if !ok {
			return nil
		}
		held, gap, err := PointPlaneRound(exactImage(linear, shift, at))
		if err != nil {
			return nil
		}
		corners[i] = topo.TrueCorner{At: held, Bound: proofbound.AbsSumUpper(proofbound.ProductUpper(c.Bound, grow), gap)}
		if proofbound.IsNonFinite(corners[i].Bound) {
			return nil
		}
	}
	return topo.TruePlaneThrough(next, corners).WithDrawn(mappedDrawn(g.TruePlane.Drawn(), linear, shift))
}

// mappedDrawn is the exact image of d under x -> linear*x + shift, or nil where d is.
func mappedDrawn(d *topo.DrawnPlane, linear [3][3]*big.Rat, shift [3]*big.Rat) *topo.DrawnPlane {
	if d == nil {
		return nil
	}
	return &topo.DrawnPlane{From: d, Linear: linear, Shift: shift}
}

// scaledTruePlane returns what the similarity x -> anchor + s*(x - anchor) leaves of g's TruePlane.
func scaledTruePlane(g Group, moved surfacegeom.Surface, anchor r3.Vec, s float64) *topo.TruePlane {
	about, ok := massmoment.ExactVec(anchor)
	factor, finite := proofbound.RatOf(s)
	if g.TruePlane == nil {
		return nil
	}
	if !ok || !finite {
		return g.TruePlane.Untagged()
	}
	linear := identityRat()
	var shift [3]*big.Rat
	rest := new(big.Rat).Sub(big.NewRat(1, 1), factor)
	for i := range linear {
		linear[i][i] = factor
		shift[i] = new(big.Rat).Mul(about[i], rest)
	}
	return mappedTruePlane(g, moved, linear, shift, math.Abs(s))
}

// exactImage is linear*x + shift.
func exactImage(linear [3][3]*big.Rat, shift, x [3]*big.Rat) [3]*big.Rat {
	var out [3]*big.Rat
	for i := range out {
		out[i] = new(big.Rat).Set(shift[i])
		for k := range x {
			out[i].Add(out[i], new(big.Rat).Mul(linear[i][k], x[k]))
		}
	}
	return out
}

// placedTrueCylinder returns what a placement by delta leaves of g's TrueCylinder, g the group before the move, moved its
// tag after it, and verts and reach the held mesh and its reach before it. Tag and cylinder must both map with no rounding:
// their exact images are then the placed tag and the cylinder the moved patch lies on. Any other placement states none.
func placedTrueCylinder(g Group, moved surfacegeom.Surface, delta r3.Transform, verts []r3.Vec, reach float64) *topo.TrueCylinder {
	cylinder, stated := g.TrueCylinder.Of(g.Surface)
	tag, ok := moved.(surfacegeom.Cylinder)
	if !stated || !ok {
		return nil
	}
	image, err := surfaceplace.TransformSurface(cylinder, delta)
	if err != nil {
		return nil
	}
	next, ok := image.(surfacegeom.Cylinder)
	if !ok {
		return nil
	}
	for _, pair := range [2][2]surfacegeom.Surface{{g.Surface, tag}, {cylinder, next}} {
		if gap, stated := PlacedTagDeparture(pair[0], pair[1], delta, verts, reach); !stated || gap != 0 {
			return nil
		}
	}
	return &topo.TrueCylinder{Tag: tag, Cylinder: next}
}
