package booleaneval

import (
	"math"

	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"

	"github.com/lestrrat-3d/decad/internal/booloperand"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// clipOverlapDiameter estimates the diameter of the part of a Cut target's
// boundary that lies in a prism tool's own box: the tool's section box over
// its levels, in the tool's frame. Only there can the two boundaries meet and
// a rim form. The target's boundary is its held mesh when it holds one, else
// its own box's faces (targetCorners). Each facet is clipped to the tool's box in the tool's
// coordinates and the clipped points' box measured, so a straight tool that
// crosses a long diagonal bar reads the short crossing, not the boxes'
// common part along the bar. It is a chord choice only, read in floats: the
// meshes chorded by it publish the bounds they take, and a Cut refused at this
// chord is run again at the pair's own (booleandispatch.BodyScaled). It
// answers false when the tool is not a prism or nothing of the target's
// boundary lies in the tool's box.
func clipOverlapDiameter(a, b *topo.Body) (float64, bool) {
	d, _, ok, _ := clipOverlap(a, b)
	return d, ok
}

// clipOverlap is clipOverlapDiameter's reading, and beside it the same reading
// for the tool lengthened along its own axis without end: the diameter of the
// target's boundary in the tool's section box at any level. The two differ
// when the tool ends inside the target, as a blind bore does. through is then
// what a tool of the same section that passes through would read.
func clipOverlap(a, b *topo.Body) (ended, through float64, endedOK, throughOK bool) {
	tool, ok := b.Payload.(prismrecord.Payload)
	if !ok {
		return 0, 0, false, false
	}
	lo, hi, ok := sectionBox(tool.Profile.Outer)
	if !ok {
		return 0, 0, false, false
	}
	z0, z1 := min(tool.Z0, tool.Z1), max(tool.Z0, tool.Z1)
	inv, err := tool.Xform.Inverse()
	if err != nil {
		return 0, 0, false, false
	}
	o, u, v, n := tool.Frame.Origin(), tool.Frame.U(), tool.Frame.V(), tool.Frame.N()
	local := func(p r3.Vec) r3.Vec {
		q := inv.Apply(p).Sub(o)
		return r3.Vec{X: q.Dot(u), Y: q.Dot(v), Z: q.Dot(n)}
	}
	boxLo, boxHi := r3.Vec{X: lo[0], Y: lo[1], Z: z0}, r3.Vec{X: hi[0], Y: hi[1], Z: z1}
	fp, isF := a.Payload.(facetedrecord.Payload)
	useFacets := isF && len(fp.Tris) > 0
	var boxTris [][3]r3.Vec
	triangleCount := len(fp.Tris)
	if !useFacets {
		boxTris = boxFaces(targetCorners(a))
		triangleCount = len(boxTris)
	}
	var within, column pointBox
	// A triangle clipped by six planes has at most nine corners, so two lists serve every facet.
	var bufA, bufB [9]r3.Vec
	for i := range triangleCount {
		var t [3]r3.Vec
		if useFacets {
			indices := fp.Tris[i]
			t = [3]r3.Vec{fp.Verts[indices[0]], fp.Verts[indices[1]], fp.Verts[indices[2]]}
		} else {
			t = boxTris[i]
		}
		poly := append(bufA[:0], local(t[0]), local(t[1]), local(t[2]))
		for axis := range 3 {
			if axis == 2 {
				// The section's two axes are done: this is the part in the tool's column.
				column.add(poly...)
			}
			poly = clipAxis(bufB[:0], poly, axis, coord(boxLo, axis), true)
			poly = clipAxis(bufA[:0], poly, axis, coord(boxHi, axis), false)
		}
		within.add(poly...)
	}
	ended, endedOK = within.diameter()
	through, throughOK = column.diameter()
	return ended, through, endedOK, throughOK
}

// lengthenedTool is the chord share of a prism tool lengthened along its own
// axis until it passes the target's box at both ends: the share a through tool
// of the same section has that ends where the target's box does.
func lengthenedTool(a, b *topo.Body) (meshbool.ChordOperand, bool) {
	tool, ok := b.Payload.(prismrecord.Payload)
	if !ok {
		return meshbool.ChordOperand{}, false
	}
	lo, hi, ok := sectionBox(tool.Profile.Outer)
	if !ok {
		return meshbool.ChordOperand{}, false
	}
	inv, err := tool.Xform.Inverse()
	if err != nil {
		return meshbool.ChordOperand{}, false
	}
	o, u, v, n := tool.Frame.Origin(), tool.Frame.U(), tool.Frame.V(), tool.Frame.N()
	z0, z1 := min(tool.Z0, tool.Z1), max(tool.Z0, tool.Z1)
	for i := range 8 {
		z := inv.Apply(boxCorner(a.Bounds.Min, a.Bounds.Max, i)).Sub(o).Dot(n)
		z0, z1 = min(z0, z), max(z1, z)
	}
	var world pointBox
	for i := range 8 {
		c := boxCorner(r3.Vec{X: lo[0], Y: lo[1], Z: z0}, r3.Vec{X: hi[0], Y: hi[1], Z: z1}, i)
		world.add(tool.Xform.Apply(o.Add(u.Scale(c.X)).Add(v.Scale(c.Y)).Add(n.Scale(c.Z))))
	}
	pad := booloperand.Extent(b).Hi.Sub(b.Bounds.Max)
	return meshbool.ChordOperand{Lo: world.lo.Sub(pad), Hi: world.hi.Add(pad)}, true
}

// boxCorner is corner i of the box lo-hi, i's three low bits choosing hi on X, Y and Z.
func boxCorner(lo, hi r3.Vec, i int) r3.Vec {
	v := lo
	if i&1 != 0 {
		v.X = hi.X
	}
	if i&2 != 0 {
		v.Y = hi.Y
	}
	if i&4 != 0 {
		v.Z = hi.Z
	}
	return v
}

// pointBox is the box of the points added to it.
type pointBox struct {
	lo, hi r3.Vec
	seen   bool
}

func (b *pointBox) add(points ...r3.Vec) {
	for _, p := range points {
		if !b.seen {
			b.lo, b.hi, b.seen = p, p, true
			continue
		}
		b.lo = r3.Vec{X: math.Min(b.lo.X, p.X), Y: math.Min(b.lo.Y, p.Y), Z: math.Min(b.lo.Z, p.Z)}
		b.hi = r3.Vec{X: math.Max(b.hi.X, p.X), Y: math.Max(b.hi.Y, p.Y), Z: math.Max(b.hi.Z, p.Z)}
	}
}

// diameter is the box's diagonal, and false for no point or no finite positive length.
func (b *pointBox) diameter() (float64, bool) {
	if !b.seen {
		return 0, false
	}
	d := b.hi.Sub(b.lo).Len()
	if !(d > 0) || math.IsInf(d, 0) || math.IsNaN(d) {
		return 0, false
	}
	return d, true
}

func coord(v r3.Vec, axis int) float64 {
	switch axis {
	case 0:
		return v.X
	case 1:
		return v.Y
	}
	return v.Z
}

// clipAxis keeps the part of a convex polygon on one side of the plane
// coordinate(axis) = c: above it when keepAbove, else below. It appends the kept
// part to out, which must not share poly's storage.
func clipAxis(out, poly []r3.Vec, axis int, c float64, keepAbove bool) []r3.Vec {
	inside := func(p r3.Vec) bool {
		if keepAbove {
			return coord(p, axis) >= c
		}
		return coord(p, axis) <= c
	}
	for i, p := range poly {
		q := poly[(i+1)%len(poly)]
		pin, qin := inside(p), inside(q)
		if pin {
			out = append(out, p)
		}
		if pin != qin {
			t := (c - coord(p, axis)) / (coord(q, axis) - coord(p, axis))
			out = append(out, p.Add(q.Sub(p).Scale(t)))
		}
	}
	return out
}

// targetCorners is the corners of a target's own box, in boxCorner's order. A
// prism is boxed in its own frame: the box along the world's axes of a bar laid
// diagonally is far larger than the bar, and a tool that passes through the bar
// could end inside that box and read as a blind one. Any other target takes its
// bounds.
func targetCorners(a *topo.Body) [8]r3.Vec {
	var corners [8]r3.Vec
	if p, ok := a.Payload.(prismrecord.Payload); ok {
		if lo, hi, ok := sectionBox(p.Profile.Outer); ok {
			o, u, v, n := p.Frame.Origin(), p.Frame.U(), p.Frame.V(), p.Frame.N()
			z0, z1 := min(p.Z0, p.Z1), max(p.Z0, p.Z1)
			for i := range corners {
				c := boxCorner(r3.Vec{X: lo[0], Y: lo[1], Z: z0}, r3.Vec{X: hi[0], Y: hi[1], Z: z1}, i)
				corners[i] = p.Xform.Apply(o.Add(u.Scale(c.X)).Add(v.Scale(c.Y)).Add(n.Scale(c.Z)))
			}
			return corners
		}
	}
	for i := range corners {
		corners[i] = boxCorner(a.Bounds.Min, a.Bounds.Max, i)
	}
	return corners
}

// boxFaces is the twelve triangles of the box with corners c, in boxCorner's order.
func boxFaces(c [8]r3.Vec) [][3]r3.Vec {
	quads := [][4]int{{0, 1, 3, 2}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 3, 7, 6}, {0, 2, 6, 4}, {1, 3, 7, 5}}
	var out [][3]r3.Vec
	for _, q := range quads {
		out = append(out, [3]r3.Vec{c[q[0]], c[q[1]], c[q[2]]}, [3]r3.Vec{c[q[0]], c[q[2]], c[q[3]]})
	}
	return out
}

// sectionBox bounds a section loop in its own coordinates: lines by their
// ends, circles and arcs by their whole circle.
func sectionBox(loop sectionrecord.LoopRecord) ([2]float64, [2]float64, bool) {
	lo := [2]float64{math.Inf(1), math.Inf(1)}
	hi := [2]float64{math.Inf(-1), math.Inf(-1)}
	add := func(u, v float64) {
		lo = [2]float64{math.Min(lo[0], u), math.Min(lo[1], v)}
		hi = [2]float64{math.Max(hi[0], u), math.Max(hi[1], v)}
	}
	for _, seg := range loop.Segments {
		switch s := seg.(type) {
		case sectionrecord.LineSeg:
			add(s.Start.U, s.Start.V)
			add(s.End.U, s.End.V)
		case sectionrecord.CircleSeg:
			r, err := s.Radius.In(units.Millimeter)
			if err != nil {
				return lo, hi, false
			}
			add(s.Center.U-r, s.Center.V-r)
			add(s.Center.U+r, s.Center.V+r)
		case sectionrecord.ArcSeg:
			r := math.Hypot(s.Start.U-s.Center.U, s.Start.V-s.Center.V)
			add(s.Center.U-r, s.Center.V-r)
			add(s.Center.U+r, s.Center.V+r)
		default:
			return lo, hi, false
		}
	}
	return lo, hi, lo[0] <= hi[0] && lo[1] <= hi[1]
}
