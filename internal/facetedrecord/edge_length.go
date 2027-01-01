package facetedrecord

import (
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stitchflux"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// retainedLength is the later length reading of a retained rim whose chord chain bounds no length
// (agent-docs/faceted-source-retention-design.md §10.7). e is the edge as built: its retained curve, its two vertices
// and its two faces. The edge-curve rules name a curve within a tolerance, which is enough to name it and not to
// measure it: a nearly parallel pair meets in a curve that vertex bounds cannot limit. A length is read only where the
// two tags meet in that line or circle exactly (exactSupport). Every other rim, and a body that states a wide bound,
// reads nothing.
func retainedLength(e *topo.Edge) func() (proofbound.BoundedScalar, bool) {
	return func() (proofbound.BoundedScalar, bool) {
		none := proofbound.BoundedScalar{}
		if e.Start == nil || e.End == nil || e.Start.WideBound() != nil || e.End.WideBound() != nil {
			return none, false
		}
		for _, f := range e.Faces {
			if f.Body != nil && f.Body.SettledWide(context.Background()) != nil {
				return none, false
			}
		}
		var length proofbound.RatInterval
		var ok bool
		switch c := e.Curve.(type) {
		case surfacegeom.Line3:
			if straightSupport(e) {
				length, ok = lineLength(e.Start, e.End)
			}
		case surfacegeom.Circle3:
			var radius *big.Rat
			if _, _, radius, ok = circleSupport(e, c.Axis, c.Radius.Base()); ok {
				length = proofbound.IntervalScale(proofbound.TwoPiInterval(), radius)
			}
		case surfacegeom.Arc3:
			length, ok = arcLength(e, c)
		}
		if !ok {
			return none, false
		}
		mid := new(big.Rat).Add(length.Lo, length.Hi)
		value, _ := mid.Quo(mid, big.NewRat(2, 1)).Float64()
		bound := proofbound.IntervalFloatError(length, value)
		if proofbound.IsNonFinite(value) || proofbound.IsNonFinite(bound) {
			return none, false
		}
		return proofbound.MeasuredScalar(value, bound), true
	}
}

// exactPoint is p's coordinates as rationals.
func exactPoint(p r3.Vec) ([3]*big.Rat, bool) {
	var out [3]*big.Rat
	for i, x := range [3]float64{p.X, p.Y, p.Z} {
		if proofbound.IsNonFinite(x) {
			return out, false
		}
		out[i] = new(big.Rat).SetFloat64(x)
	}
	return out, true
}

// lineLength encloses the distance between the true corners of a straight rim, each within its own bound of its vertex.
func lineLength(start, end *topo.Vertex) (proofbound.RatInterval, bool) {
	none := proofbound.RatInterval{}
	a, aok := exactPoint(start.Position)
	b, bok := exactPoint(end.Position)
	sa, sb := start.Bound.Base(), end.Bound.Base()
	if !aok || !bok || !(sa >= 0) || !(sb >= 0) || math.IsInf(sa, 0) || math.IsInf(sb, 0) {
		return none, false
	}
	sum := new(big.Rat)
	for i := range a {
		d := new(big.Rat).Sub(b[i], a[i])
		sum.Add(sum, d.Mul(d, d))
	}
	lo := proofbound.RatSqrtDown(sum)
	hi := proofbound.RatSqrtUp(sum)
	if proofbound.IsNonFinite(lo) || proofbound.IsNonFinite(hi) {
		return none, false
	}
	slack := new(big.Rat).Add(new(big.Rat).SetFloat64(sa), new(big.Rat).SetFloat64(sb))
	low := new(big.Rat).Sub(new(big.Rat).SetFloat64(lo), slack)
	if low.Sign() < 0 {
		low.SetInt64(0)
	}
	return proofbound.Interval(low, new(big.Rat).Add(new(big.Rat).SetFloat64(hi), slack)), true
}

// exactTag reports whether f's tag is the surface the face lies on, with no stated displacement.
func exactTag(f *topo.Face) bool {
	return !tagDeparts(f) && f.ExtentDelta == 0 && (!f.HasAxialDelta || f.AxialDelta == 0)
}

// exactNormal is the exact cross product of the frame's stored U and V. Frame.N is that product rounded, and a
// component that rounds to zero does not put the axis in the plane.
func exactNormal(f r3.Frame) ([3]*big.Rat, bool) {
	var n [3]*big.Rat
	u, uok := exactPoint(f.U())
	v, vok := exactPoint(f.V())
	if !uok || !vok {
		return n, false
	}
	for k := range n {
		i, j := (k+1)%3, (k+2)%3
		n[k] = new(big.Rat).Sub(new(big.Rat).Mul(u[i], v[j]), new(big.Rat).Mul(u[j], v[i]))
	}
	return n, true
}

// straightSupport reports whether e's two tags meet exactly in lines: every face is a cylinder along one coordinate
// axis or a plane whose normal has no component along it, and at least one is a cylinder.
func straightSupport(e *topo.Edge) bool {
	if len(e.Faces) != 2 {
		return false
	}
	k := -1
	for _, f := range e.Faces {
		if cyl, ok := f.Surface.(surfacegeom.Cylinder); ok {
			j, ok := coordinateAxis(cyl.Axis)
			if !ok || (k >= 0 && j != k) {
				return false
			}
			k = j
		}
	}
	if k < 0 {
		return false
	}
	for _, f := range e.Faces {
		if !exactTag(f) {
			return false
		}
		switch s := f.Surface.(type) {
		case surfacegeom.Cylinder:
		case surfacegeom.Plane:
			if n, ok := exactNormal(s.Frame); !ok || n[k].Sign() != 0 {
				return false
			}
		default:
			return false
		}
	}
	return true
}

// circleSupport finds the cylinder and the plane that meet exactly in e's circle: the cylinder's radius is the
// circle's, and the cylinder's axis, the plane's normal and the circle's axis are one coordinate axis. It returns that
// axis' index (0, 1, 2 for X, Y, Z), the exact coordinates of a point on the cylinder's axis and the exact radius in
// millimetres.
func circleSupport(e *topo.Edge, axis r3.Vec, held float64) (int, [3]*big.Rat, *big.Rat, bool) {
	var origin [3]*big.Rat
	k, ok := coordinateAxis(axis)
	if !ok || len(e.Faces) != 2 {
		return 0, origin, nil, false
	}
	a, b := e.Faces[0], e.Faces[1]
	if _, ok := a.Surface.(surfacegeom.Cylinder); !ok {
		a, b = b, a
	}
	cyl, cok := a.Surface.(surfacegeom.Cylinder)
	plane, pok := b.Surface.(surfacegeom.Plane)
	if !cok || !pok || !exactTag(a) || !exactTag(b) {
		return 0, origin, nil, false
	}
	if j, ok := coordinateAxis(cyl.Axis); !ok || j != k {
		return 0, origin, nil, false
	}
	if n, ok := exactNormal(plane.Frame); !ok || n[(k+1)%3].Sign() != 0 || n[(k+2)%3].Sign() != 0 || n[k].Sign() == 0 {
		return 0, origin, nil, false
	}
	radius, ok := stitchflux.RatMillimetres(cyl.Radius)
	if !ok || radius.Sign() <= 0 {
		return 0, origin, nil, false
	}
	// The circle rules publish the cylinder's radius as a float of millimetres, so any other radius is not this
	// cylinder's circle.
	if r, _ := radius.Float64(); r != held {
		return 0, origin, nil, false
	}
	origin, ok = exactPoint(cyl.Origin)
	return k, origin, radius, ok
}

// coordinateAxis is the index of the coordinate axis v lies exactly along, in either sense.
func coordinateAxis(v r3.Vec) (int, bool) {
	c := [3]float64{v.X, v.Y, v.Z}
	for k := range c {
		if math.Abs(c[k]) == 1 && c[(k+1)%3] == 0 && c[(k+2)%3] == 0 {
			return k, true
		}
	}
	return 0, false
}

// arcLength encloses the length of an open circular rim, swept counter-clockwise about its Axis from its true Start to
// its true End. A true corner lies on the circle of radius r within its vertex bound δ of the held vertex, so its angle
// about the axis differs from the held vertex's by at most asin(δ/r) ≤ x + x³, where x = δ/r ≤ 1/2. A sweep that the
// two corners could carry across zero or a whole turn declines.
func arcLength(e *topo.Edge, arc surfacegeom.Arc3) (proofbound.RatInterval, bool) {
	none := proofbound.RatInterval{}
	k, origin, radius, ok := circleSupport(e, arc.Axis, arc.Radius.Base())
	if !ok {
		return none, false
	}
	sense := [3]float64{arc.Axis.X, arc.Axis.Y, arc.Axis.Z}[k]
	var angle [2]proofbound.RatInterval
	slack := new(big.Rat)
	for i, v := range [2]*topo.Vertex{e.Start, e.End} {
		p, ok := exactPoint(v.Position)
		delta := v.Bound.Base()
		if !ok || !(delta >= 0) || math.IsInf(delta, 0) {
			return none, false
		}
		x := new(big.Rat).SetFloat64(delta)
		if x.Quo(x, radius).Cmp(big.NewRat(1, 2)) > 0 {
			return none, false
		}
		cube := new(big.Rat).Mul(x, x)
		slack.Add(slack, cube.Mul(cube, x).Add(cube, x))
		u := new(big.Rat).Sub(p[(k+1)%3], origin[(k+1)%3])
		w := new(big.Rat).Sub(p[(k+2)%3], origin[(k+2)%3])
		if u.Sign() == 0 && w.Sign() == 0 {
			return none, false
		}
		if sense < 0 {
			w.Neg(w)
		}
		angle[i] = proofbound.Atan2Interval(w, u, false)
	}
	sweep := proofbound.IntervalSub(angle[1], angle[0])
	turn := proofbound.TwoPiInterval()
	// Atan2Interval answers in [−π, π], so one added turn puts a sweep that runs past the branch back in (0, 2π).
	if sweep.Hi.Sign() <= 0 {
		sweep = proofbound.IntervalAdd(sweep, turn)
	}
	lo := new(big.Rat).Sub(sweep.Lo, slack)
	hi := new(big.Rat).Add(sweep.Hi, slack)
	if lo.Sign() <= 0 || hi.Cmp(turn.Lo) >= 0 {
		return none, false
	}
	return proofbound.IntervalScale(proofbound.Interval(lo, hi), radius), true
}
