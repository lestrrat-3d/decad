package capedge

import (
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
)

// minBevelEndTurn is the cosine of the smallest turn at which a bevel may end beside an unbevelled edge. A smaller
// turn lets the bevel's run-out onto the next wall pass 5.7 times its setback and meet that wall within 10 degrees of
// grazing (agent-docs/modify-design.md Part R §8.3.2 and §8.3.3).
var minBevelEndTurn = math.Cos(10 * math.Pi / 180)

// CheckBevels refuses a cap's bevel set on a strictly convex polygon (vertices in ConvexVertices walk order;
// edge i runs from vertices[i] to vertices[i+1]); dc[i], ds[i] > 0 bevel edge i, both zero leave it sharp.
// It returns nil or an error wrapping decaderr.ErrUnsupported with Table CX's CX4, CX5 or CX6 text
// (agent-docs/modify-design.md Part R §8.3.3).
//
// The turn's sine and cosine come from the unit edge directions with no trig call, and every product that feeds a sum
// is written float64(a*b), so the gates decide alike where the hardware fuses a multiply with an add. The checks are
// reject-only: they construct nothing and no result depends on them being close.
func CheckBevels(vertices []sectionrecord.Point2, dc, ds []float64) error {
	n := len(vertices)
	if n < 3 || len(dc) != n || len(ds) != n {
		return fmt.Errorf("%w: a bevel set needs a polygon of at least three edges and one setback pair per edge",
			decaderr.ErrUnsupported)
	}
	type dir struct{ x, y float64 }
	t := make([]dir, n)
	length := make([]float64, n)
	lo, hi := vertices[0], vertices[0]
	for i, v := range vertices {
		w := vertices[(i+1)%n]
		dx, dy := w.U-v.U, w.V-v.V
		length[i] = math.Hypot(dx, dy)
		if !(length[i] > 0) {
			return fmt.Errorf("%w: section edge %d has no length", decaderr.ErrUnsupported, i)
		}
		t[i] = dir{dx / length[i], dy / length[i]}
		lo = sectionrecord.Point2{U: min(lo.U, v.U), V: min(lo.V, v.V)}
		hi = sectionrecord.Point2{U: max(hi.U, v.U), V: max(hi.V, v.V)}
	}
	diag := math.Hypot(hi.U-lo.U, hi.V-lo.V)
	// cos and sin are the turn at vertex k, from incoming edge k-1 to outgoing edge k.
	cos, sin := make([]float64, n), make([]float64, n)
	for k := range vertices {
		in, out := t[(k+n-1)%n], t[k]
		cos[k] = float64(in.x*out.x) + float64(in.y*out.y)
		sin[k] = math.Abs(float64(in.x*out.y) - float64(in.y*out.x))
		if !(sin[k] > 0) {
			return fmt.Errorf("%w: the section is not strictly convex at vertex %d", decaderr.ErrUnsupported, k)
		}
	}
	bevelled := func(i int) bool { return dc[i] > 0 && ds[i] > 0 }

	// CX4 and CX5: a corner where a bevel meets an unbevelled edge.
	for k := range vertices {
		in, out := (k+n-1)%n, k
		if bevelled(in) == bevelled(out) {
			continue
		}
		bev, other := in, out
		if bevelled(out) {
			bev, other = out, in
		}
		if cos[k] > minBevelEndTurn {
			return fmt.Errorf("%w: the bevel of section edge %d ends at a corner turned %.4g degrees, "+
				"under the 10 degrees a bevel end needs (modify-reach §8.3.3)", decaderr.ErrUnsupported, bev,
				math.Atan2(sin[k], cos[k])*180/math.Pi)
		}
		if cos[k] > 0 && float64(length[other]*sin[k]) < float64(1.5*dc[bev]) {
			return fmt.Errorf("%w: section edge %d is %.6g mm long, shorter than the %.6g mm the bevel of edge %d "+
				"runs out along it (modify-reach §8.3.3)", decaderr.ErrUnsupported, other, length[other],
				1.5*dc[bev]/sin[k], bev)
		}
	}

	// CX6: at every depth where a bevel's slope changes, each edge of the moved section keeps a positive length.
	depths := []float64{0}
	for i := range ds {
		if bevelled(i) {
			depths = append(depths, ds[i])
		}
	}
	slices.Sort(depths)
	depths = slices.Compact(depths)
	floor := 1e-9 * diag
	offset := make([]float64, n)
	for _, z := range depths {
		for i := range offset {
			offset[i] = 0
			if bevelled(i) {
				offset[i] = float64(dc[i] * max(0, 1-z/ds[i]))
			}
		}
		for i := range n {
			end, start := (i+1)%n, i
			prev, next := (i+n-1)%n, (i+1)%n
			l := length[i] +
				(float64(offset[i]*cos[end])-offset[next])/sin[end] +
				(float64(offset[i]*cos[start])-offset[prev])/sin[start]
			if !(l > floor) {
				return fmt.Errorf("%w: the bevels consume section edge %d at %.6g mm below the cap (modify-reach SX7)",
					decaderr.ErrUnsupported, i, z)
			}
		}
	}
	return nil
}

// BevelToolMesh is the closed outward triangle mesh of one bevel's tool in world coordinates: the pentagon
// A=(-dc(1+o/ds), o), B=(o, -ds(1+o/dc)), C=(R, B.v), D=(R, R), E=(A.u, R) in frame's (u, v), swept along
// frame.N() from -span to +span, with o = max(dc, ds)/2 and R = 4·max(dc, ds) + o. AB lies in the bevel plane.
//
// The caller's frame has u the wall's outward normal and v the cap's outward normal at the chamfered edge, so the
// pentagon holds the material above the plane through (-dc, 0) and (0, -ds) and a margin of the cap and wall's outside
// for the mesh Boolean to cross. Vertex k in 0..4 (A..E) sits at w = -span and 5+k at w = +span.
func BevelToolMesh(frame r3.Frame, dc, ds, span float64) ([]r3.Vec, [][3]int) {
	m := max(dc, ds)
	o := m / 2
	r := float64(4*m) + o
	a := [2]float64{float64(-dc * (1 + o/ds)), o}
	b := [2]float64{o, float64(-ds * (1 + o/dc))}
	pent := [5][2]float64{a, b, {r, b[1]}, {r, r}, {a[0], r}}
	verts := make([]r3.Vec, 0, 10)
	axis := frame.N()
	for _, w := range [2]float64{-span, span} {
		for _, p := range pent {
			verts = append(verts, frame.ToWorldUV(p[0], p[1]).Add(axis.Scale(w)))
		}
	}
	tris := [][3]int{{5, 6, 7}, {5, 7, 8}, {5, 8, 9}, {0, 2, 1}, {0, 3, 2}, {0, 4, 3}}
	for k := range 5 {
		k1 := (k + 1) % 5
		tris = append(tris, [3]int{k, k1, 5 + k1}, [3]int{k, 5 + k1, 5 + k})
	}
	return verts, tris
}
