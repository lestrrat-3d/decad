package boolupstream

import (
	"context"
	"math"
	"slices"
	"strings"

	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// rounding is the relative distance below which two held numbers may state one
// value. It decides names only, never geometry.
const rounding = 1e-9

// outline is what outlinesApart reads of one face.
type outline struct {
	face *topo.Face
	// hull reports that lo, hi and middle hold: the face's box and the middle
	// of its vertices.
	hull           bool
	lo, hi, middle r3.Vec
	// bound is the largest stated bound of the face's vertices.
	bound float64
}

func readOutline(f *topo.Face) outline {
	out := outline{face: f}
	if f.RetainedTag {
		return out
	}
	n := 0
	for _, l := range f.Loops {
		for _, c := range l.CoEdges {
			for _, v := range []*topo.Vertex{c.Edge.Start, c.Edge.End} {
				out.middle = out.middle.Add(v.Position)
				out.bound = max(out.bound, v.Bound.Base())
				n++
			}
		}
	}
	if n == 0 {
		return out
	}
	out.middle = out.middle.Scale(1 / float64(n))
	var far [6]float64
	for i, dir := range [...]r3.Vec{{X: 1}, {Y: 1}, {Z: 1}, {X: -1}, {Y: -1}, {Z: -1}} {
		var ok bool
		if far[i], ok = reach(f, dir); !ok {
			return out
		}
	}
	out.lo, out.hi = r3.Vec{X: -far[3], Y: -far[4], Z: -far[5]}, r3.Vec{X: far[0], Y: far[1], Z: far[2]}
	out.hull = true
	return out
}

// sourceFace is attribute for a face no exact plane decides: a wall, a band, or a
// flat face with an operand face attribute cannot place. A result's boundary
// lies in its operands' boundaries, so when every operand face but one is on
// another surface, bounds the other side, or holds no area of f, f lies inside
// that one and inherits its names. Where several are left, as for a face that both
// operands' faces merged into, f inherits the names of each that is proven to share
// area with it (mergedOrigins), or else the names that all of them carry
// (sharedOrigins). ok is false where there is no such name.
//
// blended reports that f may be a new face, which lies in no operand face. Then
// an operand face that is not ruled out holds f only if both surfaces are read and,
// for a blend's face, both outlines too.
func sourceFace(ctx context.Context, f *topo.Face, operands []operand, blended bool) ([]provenance.Ref, bool, error) {
	mark := markOf(f)
	var in outline
	var found []*topo.Face
	for i := range operands {
		o := &operands[i]
		slack := 16 * rounding * (1 + mark.size + o.size)
		for j, other := range o.marks {
			switch {
			case mark.kind == surfaceUnread || other.kind == surfaceUnread:
				if blended {
					continue
				}
			case mark.kind != other.kind || math.Abs(mark.key-other.key) > slack:
				continue
			}
			g := o.faces[j].face
			if surfacesApart(f, g, o.flip) {
				continue
			}
			if in.face == nil {
				in = readOutline(f)
			}
			out := readOutline(g)
			if outlinesApart(in, out) || blended && (!in.hull || !out.hull) && blendFace(f) {
				continue
			}
			found = append(found, g)
		}
	}
	switch len(found) {
	case 0:
		return nil, false, nil
	case 1:
		names, ok := originsOf(found[0])
		return names, ok, nil
	default:
		names, ok, err := mergedOrigins(ctx, f, found)
		if ok || err != nil {
			return names, ok, err
		}
		names = sharedOrigins(found)
		return names, len(names) > 0, nil
	}
}

// sharedOrigins lists the names that every face of on carries. A face that lies
// inside them together has each of those names, whichever of them it is in: the
// two walls of a shaft whose circle is held as two arcs are both the shaft's.
func sharedOrigins(on []*topo.Face) []provenance.Ref {
	names, _ := originsOf(on[0])
	out := slices.Clone(names)
	for _, g := range on[1:] {
		other, _ := originsOf(g)
		out = slices.DeleteFunc(out, func(ref provenance.Ref) bool { return !slices.Contains(other, ref) })
	}
	return out
}

// blendFace reports that f carries the role of a fillet's or a chamfer's face, as
// also a blend that was on the body before does.
func blendFace(f *topo.Face) bool {
	return slices.ContainsFunc(f.Origins, func(o provenance.Ref) bool { return blendRole(o.Role) })
}

func blendRole(role string) bool {
	return strings.HasPrefix(role, "fillet") || strings.HasPrefix(role, "chamfer")
}

// surfaceMark is one number of the surface a face lies on, with its kind: two
// faces whose marks differ lie on different surfaces. It passes over most pairs
// of faces before surfacesApart reads all their numbers.
type surfaceMark struct {
	kind surfaceMarkKind
	key  float64
	// size is the largest length the key was formed from, for its rounding.
	size float64
}

type surfaceMarkKind uint8

const (
	surfaceUnread surfaceMarkKind = iota
	surfacePlane
	surfaceCylinder
	surfaceCone
	surfaceSphere
	surfaceTorus
)

func markOf(f *topo.Face) surfaceMark {
	if f.RetainedTag {
		return surfaceMark{}
	}
	// The weights only keep the rows and columns of a grid of axes apart.
	at := func(p r3.Vec) float64 { return 0.53*p.X + 0.79*p.Y + 0.31*p.Z }
	// foot is the axis's point nearest the origin, the same for any point given.
	foot := func(p, axis r3.Vec) r3.Vec { return p.Sub(axis.Scale(p.Dot(axis))) }
	switch s := f.Surface.(type) {
	case surfacegeom.Plane:
		p := s.Frame.Origin()
		return surfaceMark{kind: surfacePlane, key: math.Abs(p.Dot(s.Frame.N())), size: p.Len()}
	case surfacegeom.Cylinder:
		r := s.Radius.Base()
		return surfaceMark{kind: surfaceCylinder, key: at(foot(s.Origin, s.Axis)) + r, size: s.Origin.Len() + r}
	case surfacegeom.Cone:
		return surfaceMark{kind: surfaceCone, key: at(foot(s.Origin, s.Axis)), size: s.Origin.Len()}
	case surfacegeom.Sphere:
		r := s.Radius.Base()
		return surfaceMark{kind: surfaceSphere, key: at(s.Center) + r, size: s.Center.Len() + r}
	case surfacegeom.Torus:
		r := s.Major.Base() + s.Minor.Base()
		return surfaceMark{kind: surfaceTorus, key: at(s.Center) + r, size: s.Center.Len() + r}
	default:
		return surfaceMark{}
	}
}

// originsOf lists every name of a face once. A face's inherited names are
// distinct already, so only its own can repeat one.
func originsOf(f *topo.Face) ([]provenance.Ref, bool) {
	out := make([]provenance.Ref, 0, len(f.Origins)+len(f.Upstream))
	for _, ref := range f.Origins {
		if !slices.Contains(out, ref) && !slices.Contains(f.Upstream, ref) {
			out = append(out, ref)
		}
	}
	out = append(out, f.Upstream...)
	return out, len(out) > 0
}

// surfacesApart reports that f and g certainly share no area for the surfaces
// they lie on: surfaces of two kinds, two of one kind whose numbers differ by
// more than rounding, or one surface that f and g bound from opposite sides.
// flip turns g's side over, for a Cut's tool. false decides nothing.
func surfacesApart(f, g *topo.Face, flip bool) bool {
	if f.RetainedTag || g.RetainedTag {
		return false
	}
	far := func(offset, a, b r3.Vec) bool { return offset.Len() > rounding*(1+a.Len()+b.Len()) }
	differ := func(a, b float64) bool { return math.Abs(a-b) > rounding*(1+math.Abs(a)+math.Abs(b)) }
	skew := func(a, b r3.Vec) bool { return a.Cross(b).Len() > rounding }
	opposed := (f.Reversed != g.Reversed) != flip
	switch a := f.Surface.(type) {
	case surfacegeom.Plane:
		b, ok := g.Surface.(surfacegeom.Plane)
		if !ok {
			return curved(g)
		}
		n, p, q := a.Frame.N(), a.Frame.Origin(), b.Frame.Origin()
		if n.Dot(b.Frame.N()) < 0 {
			opposed = !opposed
		}
		return skew(n, b.Frame.N()) || far(n.Scale(q.Sub(p).Dot(n)), p, q) || opposed
	case surfacegeom.Cylinder:
		b, ok := g.Surface.(surfacegeom.Cylinder)
		if !ok {
			return tagged(g)
		}
		return skew(a.Axis, b.Axis) || far(b.Origin.Sub(a.Origin).Cross(a.Axis), a.Origin, b.Origin) ||
			differ(a.Radius.Base(), b.Radius.Base()) || opposed
	case surfacegeom.Cone:
		b, ok := g.Surface.(surfacegeom.Cone)
		if !ok {
			return tagged(g)
		}
		between := a.Origin.Sub(b.Origin)
		at := b.Radius.Base() + between.Dot(b.Axis)*math.Tan(b.HalfAngle.Base())
		return skew(a.Axis, b.Axis) || a.Axis.Dot(b.Axis) < 0 || differ(a.HalfAngle.Base(), b.HalfAngle.Base()) ||
			far(between.Cross(a.Axis), a.Origin, b.Origin) ||
			math.Abs(at-a.Radius.Base()) > rounding*(1+a.Origin.Len()+b.Origin.Len()+a.Radius.Base()+b.Radius.Base()) || opposed
	case surfacegeom.Sphere:
		b, ok := g.Surface.(surfacegeom.Sphere)
		if !ok {
			return tagged(g)
		}
		return far(b.Center.Sub(a.Center), a.Center, b.Center) || differ(a.Radius.Base(), b.Radius.Base()) || opposed
	case surfacegeom.Torus:
		b, ok := g.Surface.(surfacegeom.Torus)
		if !ok {
			return tagged(g)
		}
		return skew(a.Axis, b.Axis) || far(b.Center.Sub(a.Center), a.Center, b.Center) ||
			differ(a.Major.Base(), b.Major.Base()) || differ(a.Minor.Base(), b.Minor.Base()) || opposed
	}
	return false
}

// curved reports that g lies on a curved surface its tag states exactly.
func curved(g *topo.Face) bool {
	_, plane := g.Surface.(surfacegeom.Plane)
	return !plane && tagged(g)
}

// tagged reports that g's tag states the exact surface it lies on.
func tagged(g *topo.Face) bool {
	switch g.Surface.(type) {
	case surfacegeom.Plane, surfacegeom.Cylinder, surfacegeom.Cone, surfacegeom.Sphere, surfacegeom.Torus:
		return true
	default:
		return false
	}
}

// outlinesApart reports that a plane keeps f outside g, though both lie on one
// surface: they are certainly apart, or touch along a line while f goes on well
// past it. The planes tried are square to the axes and to the line between the
// middles of the two outlines. false decides nothing.
func outlinesApart(f, g outline) bool {
	if !f.hull || !g.hull {
		return false
	}
	slack := rounding*(1+f.middle.Len()+g.middle.Len()) + f.bound + g.bound
	// overlap is how far f and g reach over each other, and depth how far f goes.
	outside := func(overlap, depth float64) bool {
		return overlap < -slack || overlap <= slack && depth > 4*slack
	}
	for _, axis := range [...][4]float64{
		{f.lo.X, f.hi.X, g.lo.X, g.hi.X}, {f.lo.Y, f.hi.Y, g.lo.Y, g.hi.Y}, {f.lo.Z, f.hi.Z, g.lo.Z, g.hi.Z},
	} {
		if outside(min(axis[1]-axis[2], axis[3]-axis[0]), axis[1]-axis[0]) {
			return true
		}
	}
	dir, ok := g.middle.Sub(f.middle).Normalize()
	if !ok {
		return false
	}
	back := dir.Scale(-1)
	top, okF := reach(f.face, dir)
	bottom, okG := reach(g.face, back)
	low, okLow := reach(f.face, back)
	return okF && okG && okLow && outside(top+bottom, top+low)
}

// reach is the farthest a face goes along the unit direction dir, or a little
// more. A flat or cylindrical face lies in the hull of its outline: through each
// point of a cylinder's face runs a straight line of the cylinder that ends on
// the outline both ways. A cone's face may also hold its apex. A sphere's and a
// torus's face is read as the whole surface. ok is false where the face or an
// edge's curve is not one it reads.
func reach(f *topo.Face, dir r3.Vec) (float64, bool) {
	far := math.Inf(-1)
	switch s := f.Surface.(type) {
	case surfacegeom.Plane, surfacegeom.Cylinder:
	case surfacegeom.Cone:
		apex := s.Origin.Sub(s.Axis.Scale(s.Radius.Base() / math.Tan(s.HalfAngle.Base())))
		far = apex.Dot(dir)
	case surfacegeom.Sphere:
		return s.Center.Dot(dir) + s.Radius.Base(), true
	case surfacegeom.Torus:
		return s.Center.Dot(dir) + s.Major.Base()*s.Axis.Cross(dir).Len() + s.Minor.Base(), true
	default:
		return 0, false
	}
	for _, l := range f.Loops {
		for _, c := range l.CoEdges {
			start, end := c.Edge.Start.Position, c.Edge.End.Position
			far = max(far, start.Dot(dir), end.Dot(dir))
			switch curve := c.Edge.Curve.(type) {
			case surfacegeom.Line3:
			case surfacegeom.Circle3:
				far = max(far, curve.Center.Dot(dir)+curve.Radius.Base()*curve.Axis.Cross(dir).Len())
			case surfacegeom.Ellipse3:
				far = max(far, curve.Center.Dot(dir)+curve.SemiMajor.Base()*curve.Axis.Cross(dir).Len())
			case surfacegeom.Arc3:
				top := curve.Center.Add(curve.Axis.Cross(dir).Cross(curve.Axis))
				if turnTo(curve, start, top) <= turnTo(curve, start, end)+rounding {
					far = max(far, curve.Center.Dot(dir)+curve.Radius.Base()*curve.Axis.Cross(dir).Len())
				}
			default:
				return 0, false
			}
		}
	}
	return far, !math.IsNaN(far) && !math.IsInf(far, 0)
}
