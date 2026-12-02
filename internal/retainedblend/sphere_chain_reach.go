package retainedblend

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// The reach gate of a sphere chain (agent-docs/modify-design.md Part E §4.11, "Reach and bounds", D6.6).

// checkReach builds one box per station cell, holding the cell's strip vertices grown by eps, its window corners
// and cut vertices on every face and the held edge's vertices nearest it, and refuses when a facet of a face other
// than the base, the walls and the end planes, or a boundary segment of the base, a wall or an end plane outside the
// replaced runs, meets a box grown by its own bound plus slack (D6.6, D7 row 22). Exempt are a seam's segment from
// the replaced run to beyond its corner, an end circle's segment from the replaced arc to beyond Q_end, and the
// segments on an end's generator G ∩ wall beyond V_e. An open end's last cell also holds the cap: the wall's cut
// vertices on G ∩ wall and Q_end.
func (r *chainRewrite) checkReach(plan *chainWindows, eps float64) error {
	ch := r.ch
	var boxes []facetBox
	grow := func(b facetBox, d float64) facetBox {
		v := r3.Vec{X: d, Y: d, Z: d}
		return facetBox{lo: b.lo.Sub(v), hi: b.hi.Add(v)}
	}
	point := func(p r3.Vec) facetBox { return facetBox{lo: p, hi: p} }
	ringIn := func(ring []ringPt, lo, hi float64, b facetBox) facetBox {
		for _, p := range ring {
			if p.ang >= lo && p.ang <= hi {
				b = b.join(point(r.verts[p.idx]))
			}
		}
		return b
	}
	cells := len(plan.stations)
	if !ch.closed {
		cells--
	}
	for g := range cells {
		st := plan.stations[g]
		s := r.strips[st.k]
		b := point(r.verts[s.grid[st.i][0]])
		for _, col := range [][]int{s.grid[st.i], s.grid[st.i+1]} {
			for _, v := range col {
				b = b.join(point(r.verts[v]))
			}
		}
		b = grow(b, eps)
		base := plan.base
		b = b.join(point(base.corners[g])).join(point(base.corners[(g+1)%len(base.corners)]))
		b = ringIn(plan.baseRing, float64(g), float64(g+1), b)
		if win := plan.walls[st.k]; win != nil {
			off := plan.wallOff[st.k]
			b = b.join(point(win.corners[st.i+off])).join(point(win.corners[st.i+1+off]))
			b = ringIn(plan.wallRings[st.k], float64(st.i), float64(st.i+1), b)
		}
		for i, ec := range plan.ends {
			if ec == nil || (i == 0 && g != 0) || (i == 1 && g != cells-1) {
				continue
			}
			b = b.join(point(r.verts[ec.baseCorner])).join(point(r.verts[ch.ends[i].held]))
			for _, v := range ec.capSide {
				b = b.join(point(r.verts[v]))
			}
			if win := plan.walls[ec.k]; win != nil {
				for _, v := range win.closing {
					b = b.join(point(r.verts[v]))
				}
			}
		}
		boxes = append(boxes, b)
	}
	// The held edge's vertices, removed with the base's and the walls' facets beside them, join the box of the
	// cell nearest each.
	for k := range ch.members {
		for _, v := range r.oldHeld(k) {
			p := r.verts[v]
			best, at := math.Inf(1), 0
			for g := range cells {
				st := plan.stations[g]
				if d := r.verts[r.strips[st.k].grid[st.i][0]].Sub(p).Len(); d < best {
					best, at = d, g
				}
			}
			boxes[at] = boxes[at].join(grow(point(p), proofbound.AbsSumUpper(r.beta[v], r.slack)))
		}
	}
	// A bridged corner's cap, deleted whole, lies in its bridge box (D4.5).
	boxes = append(boxes, r.bridgeBoxes()...)
	grid := newBoxGrid(boxes)
	var near []int
	meets := func(b facetBox) bool {
		near = grid.near(b, near[:0])
		for _, i := range near {
			if b.meets(boxes[i]) {
				return true
			}
		}
		return false
	}
	own := map[int]bool{r.faceIndex[ch.base]: true}
	for fi := range plan.wallFaces {
		own[fi] = true
	}
	for fi := range plan.endFaces {
		own[fi] = true
	}
	caps := r.capFaces()
	for t, tri := range r.fp.Tris {
		if own[r.fp.FaceOf[t]] || caps[r.fp.FaceOf[t]] {
			continue
		}
		if meets(grow(boxOf(r.verts, tri), proofbound.AbsSumUpper(r.facetBound(tri), r.slack))) {
			return errReach()
		}
	}
	tol := func(v int) float64 { return proofbound.AbsSumUpper(r.beta[v], r.slack) }
	// onSeam reports whether v lies on junction k's seam line, and where along it from the corner Q_J: positive
	// beyond the corner, away from the edge.
	onSeam := func(v, k int) (float64, bool) {
		seam := ch.seams[k]
		if distToLine(r.verts[v], seam.g0, seam.dir) > tol(v) {
			return 0, false
		}
		e, q := r.verts[seam.vertex], r.verts[plan.corners[k]]
		along := q.Sub(e).Dot(seam.dir)
		return (r.verts[v].Sub(e).Dot(seam.dir) - along) * math.Copysign(1, along), true
	}
	// exempt reports a held segment that runs on from a replaced run along its own line or arc (D6.6): a seam's
	// past its corner Q_J, which the window clip splits there; an end circle's from its replaced arc past Q_end,
	// which the base's clip splits there and the end plane's rebuild takes; and an end's generator G ∩ wall beyond
	// V_e, which the end plane and the wall past it keep.
	exempt := func(a, b int) bool {
		for k := range ch.joins {
			sa, oka := onSeam(a, k)
			sb, okb := onSeam(b, k)
			if oka && okb && ((plan.replaced[a] && sb > 0) || (plan.replaced[b] && sa > 0)) {
				return true
			}
		}
		for i, end := range ch.ends {
			if end == nil {
				continue
			}
			ec := plan.ends[i]
			n, _ := end.plane.Normal.Normalize()
			onPlane := func(v int) bool { return math.Abs(n.Dot(r.verts[v].Sub(end.plane.Origin))) <= tol(v) }
			onSphere := func(v int) bool {
				return math.Abs(r.verts[v].Sub(ch.sphere.Centre).Len()-ch.sphere.Radius) <= tol(v)
			}
			if onPlane(a) && onPlane(b) && onSphere(a) && onSphere(b) && (plan.replaced[a] != plan.replaced[b]) {
				return true
			}
			onLine := func(v int) bool { return v == end.held || ec.onLine[v] }
			if onLine(a) && onLine(b) {
				return true
			}
		}
		return false
	}
	for fi := range own {
		loops, err := boundaryLoops(r.fp.Tris, facetsOfFace(r.fp.FaceOf, fi))
		if err != nil {
			return err
		}
		for _, loop := range loops {
			for i, a := range loop {
				b := loop[(i+1)%len(loop)]
				if (plan.replaced[a] && plan.replaced[b]) || exempt(a, b) {
					continue
				}
				bx := boxOf(r.verts, [3]int{a, b, b})
				if meets(grow(bx, proofbound.AbsSumUpper(max(r.beta[a], r.beta[b]), r.slack))) {
					return errReach()
				}
			}
		}
	}
	return nil
}
