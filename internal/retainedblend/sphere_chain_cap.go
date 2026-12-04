package retainedblend

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/spherepipe"
	"github.com/lestrrat-3d/r3"
)

// The window of a K member on its cap (agent-docs/modify-design.md Part E §4.11, "Corner sphere members"): the cap
// face of a corner sphere the ball touches is cut out of a window on the corner sphere, as a cylinder wall's face is
// cut out of its window. This file also holds the arc positions along a circle seam, which the line-seam steps of the
// rewrite read as positions along a line.

// seamArcPos is the signed arc length R2·θ from e to p along a circle seam: θ is the turn from e − C2 to p − C2
// about the seam's axis â_Y, θ = atan2(â_Y·((e − C2) × (p − C2)), (e − C2)·(p − C2)). It reads only the seam's
// centre, axis and radius.
func seamArcPos(seam chainSeam, e, p r3.Vec) float64 {
	a, b := e.Sub(seam.centre), p.Sub(seam.centre)
	return seam.radius * math.Atan2(seam.axis.Dot(a.Cross(b)), a.Dot(b))
}

// onCircleSeam reports whether p lies on the circle seam within tol: in the seam's plane and on its sphere. Both
// distances are measured from the seam's own data, the plane through C2 normal to â_Y and the sphere about C2.
func onCircleSeam(seam chainSeam, p r3.Vec, tol float64) bool {
	d := p.Sub(seam.centre)
	return math.Abs(seam.axis.Dot(d)) <= tol && math.Abs(d.Len()-seam.radius) <= tol
}

// newCapWindow sets up an open cap window that checks all holding sides and all possible crossings.
func newCapWindow(face int, centre r3.Vec) *chainWindow {
	return &chainWindow{face: face, ends: [2]int{-1, -1}, close: -1, centre: centre, strict: true}
}

// capWindow cuts the K member k's window on its cap face: great circles of K through corners r/32 of arc beyond the
// wall contact T2(u) on the great circle from the edge point E(u) through T2(u), from Q_J at one junction to Q_J
// at the other, sectors and margins as the open base window's (agent-docs/modify-design.md Part E §4.11 "Windows").
//
// An interior corner is C2 + R2·(cos γ·n̂ + sin γ·d̂), n̂ the unit direction of T2 from C2, d̂ the unit part of
// T2 − E normal to n̂ and γ = f·r/(32·R2). Its sector plane holds C2, E(u) and T2(u), so the edge enters the sector at
// its corner's station. The seam planes Π of the two junctions fill the end slots in the sector list. Each side
// is the plane through C2 and its two corners.
func (r *chainRewrite) capWindow(plan *chainWindows, k int, f, shift float64) error {
	ch := r.ch
	n := len(ch.members)
	m := ch.members[k]
	s := r.strips[k]
	centre, radius := m.spec.Point, m.spec.Radius
	win := newCapWindow(r.faceIndex[m.wall], centre)
	edges, ok := r.edgeCurves()
	if !ok {
		return errWindow(win.face)
	}
	mr := len(r.rows) - 1
	last := len(s.grid) - 1
	jPrev, jNext := (k+n-1)%n, k
	gamma := r.rho * windowMargin * f / radius
	cs := make([]cornerAt, last+1)
	inner := make([]r3.Vec, last+1)
	for i := range cs {
		at := shift
		if r.fixedColumn(k, i) {
			at = 0
		}
		cs[i] = r.cornerStation(k, i, mr, at, float64(i))
		inner[i] = cs[i].t2
		switch i {
		case 0, last:
			jk := jPrev
			if i == last {
				jk = jNext
			}
			win.ends[min(i, 1)] = plan.corners[jk]
			win.corners = append(win.corners, r.verts[plan.corners[jk]])
			win.cpos = append(win.cpos, cs[i].pos)
			win.sectors = append(win.sectors, sidePlane{n: ch.seams[jk].axis, o: ch.seams[jk].centre})
			continue
		}
		e, ok0 := spherepipe.CurvePoint(edges[k], midpointOf(cs[i].u))
		rad, ok1 := cs[i].t2.Sub(centre).Normalize()
		d := cs[i].t2.Sub(e)
		d, ok2 := d.Sub(rad.Scale(d.Dot(rad))).Normalize()
		if !ok0 || !ok1 || !ok2 {
			return errWindow(win.face)
		}
		win.corners = append(win.corners, centre.Add(rad.Scale(radius*math.Cos(gamma)).Add(d.Scale(radius*math.Sin(gamma)))))
		win.cpos = append(win.cpos, cs[i].pos)
		win.sectors = append(win.sectors, sidePlane{n: e.Sub(centre).Cross(cs[i].t2.Sub(centre)), o: centre})
	}
	win.setInner(inner)
	nc := len(win.corners)
	for i := range nc {
		// Each sector plane is positive past its corner in station order.
		ref := inner[min(i+1, nc-1)]
		if i == nc-1 {
			ref = inner[nc-2]
		}
		if (win.sectors[i].at(ref) < 0) != (i == nc-1) {
			win.sectors[i].n = win.sectors[i].n.Scale(-1)
		}
		if i == nc-1 {
			continue
		}
		sd := sidePlane{n: win.corners[i].Sub(centre).Cross(win.corners[i+1].Sub(centre)), o: centre}
		if sd.at(inner[i]) > 0 {
			sd.n = sd.n.Scale(-1)
		}
		win.sides = append(win.sides, sd)
	}
	win.leftIn = leftInside(win, inner, centre, false, r3.Vec{})
	if err := r.proveMargins(win, cs, 1); err != nil {
		return err
	}
	facets := facetsOfFace(r.fp.FaceOf, win.face)
	loops, err := boundaryLoops(r.fp.Tris, facets)
	if err != nil {
		return err
	}
	extra := slices.Clone(inner)
	for _, v := range r.oldHeld(k) {
		extra = append(extra, r.verts[v])
	}
	grow := 4 * chainMargin(m.spec, r.rho) * f
	near := r.windowFacets(facets, win, extra, grow+0.5)
	if err := r.checkClear(win, near, grow); err != nil {
		return err
	}
	ring, err := r.clipByWindow(win, near, loops, plan.replaced, r.slack)
	if err != nil {
		return err
	}
	plan.walls[k], plan.wallRings[k], plan.wallCorners[k] = win, ring, cs
	return nil
}
