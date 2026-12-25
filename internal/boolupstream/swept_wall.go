package boolupstream

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// carriesWallNames reports whether a wall of the result may take a name from o: o is a Sweep read as a prism, or its
// own walls already hold such a name.
func carriesWallNames(o operand) bool {
	for _, g := range o.faces {
		if o.swept || g.face.CapRecord == nil && len(g.face.Upstream) > 0 {
			return true
		}
	}
	return false
}

// sweptWall is attribute for a result wall. A wall lies inside the operands' faces, so when every operand face but one
// is certainly on another surface or elsewhere on its own, the wall lies inside that one. It inherits that face's names
// where the face is a Sweep's or already holds inherited wall names, and nothing otherwise.
func sweptWall(f *topo.Face, operands []operand) ([]provenance.Ref, bool) {
	if f.CapRecord != nil {
		return nil, false
	}
	var found *topo.Face
	carry := false
	for _, o := range operands {
		for _, g := range o.faces {
			if surfacesApart(f, g.face) || outlinesApart(f, g.face) {
				continue
			}
			if found != nil {
				return nil, false
			}
			found = g.face
			carry = o.swept || g.face.CapRecord == nil && len(g.face.Upstream) > 0
		}
	}
	if !carry {
		return nil, false
	}
	return distinctOrigins(found)
}

// surfacesApart reports that two faces certainly meet in no area: a plane against a cylinder, or two planes or two
// cylinders further apart than rounding explains. false decides nothing.
func surfacesApart(f, g *topo.Face) bool {
	const rounding = 1e-9
	if f.RetainedTag || g.RetainedTag {
		return false
	}
	far := func(offset, a, b r3.Vec) bool { return offset.Len() > rounding*(1+a.Len()+b.Len()) }
	switch a := f.Surface.(type) {
	case surfacegeom.Plane:
		switch b := g.Surface.(type) {
		case surfacegeom.Cylinder:
			return true
		case surfacegeom.Plane:
			n, p, q := a.Frame.N(), a.Frame.Origin(), b.Frame.Origin()
			return n.Cross(b.Frame.N()).Len() > rounding || far(n.Scale(q.Sub(p).Dot(n)), p, q)
		}
	case surfacegeom.Cylinder:
		switch b := g.Surface.(type) {
		case surfacegeom.Plane:
			return true
		case surfacegeom.Cylinder:
			gap := a.Radius.Base() - b.Radius.Base()
			return a.Axis.Cross(b.Axis).Len() > rounding || far(b.Origin.Sub(a.Origin).Cross(a.Axis), a.Origin, b.Origin) ||
				far(a.Axis.Scale(gap), a.Origin, b.Origin)
		}
	}
	return false
}

// outlinesApart reports that a plane lies between two flat or cylindrical faces, so they meet in no area even on one
// surface. Such a face lies in the hull of its outline: through each point of a cylinder's face runs a straight line of
// the cylinder that ends on the outline both ways. The planes tried are square to the line between the middles of the two
// faces' vertices, and the outlines must keep further from each other than rounding explains. false decides nothing.
func outlinesApart(f, g *topo.Face) bool {
	for _, face := range []*topo.Face{f, g} {
		if face.RetainedTag {
			return false
		}
		switch face.Surface.(type) {
		case surfacegeom.Plane, surfacegeom.Cylinder:
		default:
			return false
		}
	}
	from, okF := middle(f)
	to, okG := middle(g)
	dir, ok := to.Sub(from).Normalize()
	if !okF || !okG || !ok {
		return false
	}
	top, okF := reach(f, dir)
	bottom, okG := reach(g, dir.Scale(-1))
	return okF && okG && -bottom-top > 1e-9*(1+from.Len()+to.Len())
}

func middle(f *topo.Face) (r3.Vec, bool) {
	var sum r3.Vec
	n := 0
	for _, l := range f.Loops {
		for _, c := range l.CoEdges {
			sum = sum.Add(c.Edge.Start.Position).Add(c.Edge.End.Position)
			n += 2
		}
	}
	if n == 0 {
		return sum, false
	}
	return sum.Scale(1 / float64(n)), true
}

// reach is the farthest a face's outline goes along the unit direction dir, with its vertices' stated bounds. ok is
// false where an edge's curve is not one it reads.
func reach(f *topo.Face, dir r3.Vec) (float64, bool) {
	far := math.Inf(-1)
	for _, l := range f.Loops {
		for _, c := range l.CoEdges {
			start, end := c.Edge.Start.Position, c.Edge.End.Position
			far = max(far, start.Dot(dir)+c.Edge.Start.Bound.Base(), end.Dot(dir)+c.Edge.End.Bound.Base())
			switch curve := c.Edge.Curve.(type) {
			case surfacegeom.Line3:
			case surfacegeom.Circle3:
				far = max(far, curve.Center.Dot(dir)+curve.Radius.Base()*curve.Axis.Cross(dir).Len())
			case surfacegeom.Ellipse3:
				far = max(far, curve.Center.Dot(dir)+curve.SemiMajor.Base()*curve.Axis.Cross(dir).Len())
			case surfacegeom.Arc3:
				turn := func(to r3.Vec) float64 {
					from := start.Sub(curve.Center)
					angle := math.Atan2(from.Cross(to).Dot(curve.Axis), from.Dot(to))
					if angle < 0 {
						angle += 2 * math.Pi
					}
					return angle
				}
				if turn(curve.Axis.Cross(dir).Cross(curve.Axis)) <= turn(end.Sub(curve.Center))+1e-9 {
					far = max(far, curve.Center.Dot(dir)+curve.Radius.Base()*curve.Axis.Cross(dir).Len())
				}
			default:
				return 0, false
			}
		}
	}
	return far, !math.IsInf(far, -1)
}
