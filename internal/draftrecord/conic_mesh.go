package draftrecord

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/tessellation"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/decad/internal/triangulation"
	"github.com/lestrrat-3d/r3"
)

// This file meshes a draft body with parabolic corner edges
// (agent-docs/modify-design.md Part D §15): level rings at equal steps of the
// offset amount, each wall a strip between consecutive rings. Every vertex has
// a denoted station exactly on the surface, and β, its distance from that
// station, is measured over rational intervals. A facet of denoted stations of a cone whose vertices span an angle φ and radii Δr
// apart stands within r·φ²/8 + Δr·φ/4 of it, and a chord of a parabola over a
// parameter step h within |C|·h²/4 of it, C its square coefficient. A face's
// bound is its chord term plus its largest β, both rounded outward. The mesh
// states no occupied-volume proof, so mesh Booleans refuse it.

const conicMeshLimit = 1 << 20 // cells of one wall strip set

// TessellateConic meshes body, whose payload is cp, to within chord.
func TessellateConic(ctx context.Context, body *topo.Body, cp ConicPayload, chord float64) (*topo.Mesh, error) {
	loops, d, tan, err := cp.analysis(ctx)
	if err != nil {
		return nil, err
	}
	dp := cp.draft
	rise, err := quo(ivQ(1, 1), tan)
	if err != nil {
		return nil, err
	}
	nearZ, _, farZ, _ := dp.Levels()
	dir := math.Copysign(1, farZ-nearZ)
	budget := proofbound.NewWorkBudget(ctx)

	// Refine until every wall's departure is within chord.
	levels, counts := 4, make([][]int, len(loops))
	for li := range loops {
		counts[li] = make([]int, len(loops[li].walks))
		for i := range counts[li] {
			counts[li][i] = 1
			if loops[li].walks[i].IsCircular() {
				counts[li][i] = 8
			}
		}
	}
	var bounds [][]float64 // per loop, per walk
	// The rest of chord is left for the stations' own displacement.
	target := chord * (63.0 / 64)
	for {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		over := false
		bounds = make([][]float64, len(loops))
		cells := 0
		for li := range loops {
			cl := &loops[li]
			bounds[li] = make([]float64, len(cl.walks))
			for i := range cl.walks {
				w := &cl.walks[i]
				b, err := wallDeparture(cl, w, d, rise, levels, counts[li][i])
				if err != nil {
					return nil, err
				}
				bounds[li][i] = b
				cells += levels * counts[li][i]
				if b <= target {
					continue
				}
				over = true
				if w.IsCircular() {
					counts[li][i] *= 2
				}
			}
		}
		if !over {
			break
		}
		levels *= 2
		if cells*4 > conicMeshLimit {
			return nil, fmt.Errorf(`%w: the requested tolerance needs more facets than this mesher writes for a drafted body with a parabolic edge`, decaderr.ErrUnsupported)
		}
	}

	mesh := new(topo.Mesh)
	byRole := map[string]*topo.Face{}
	for _, f := range topobuild.Faces(body) {
		for _, o := range f.Origins {
			byRole[o.Role] = f
		}
	}
	face := func(role string) (*topo.Face, error) {
		f, ok := byRole[role]
		if !ok {
			return nil, fmt.Errorf(`%w: the body carries no face for role %q`, decaderr.ErrDegenerate, role)
		}
		return f, nil
	}
	pl := prismrecord.Payload{Frame: dp.Frame, Xform: dp.Xform}
	var vertexBound []float64
	addVertex := func(p sectionrecord.Point2, z, moved float64) int {
		v := pl.Point(p.U, p.V, z)
		mesh.Vertices = append(mesh.Vertices, v)
		vertexBound = append(vertexBound, proofbound.AbsSumUpper(moved, pl.PointRound(p.U, p.V, z, v), dp.AxialDelta()))
		return len(mesh.Vertices) - 1
	}

	// rings[j][li] is loop li's vertex ring at level j, walk by walk; the cap
	// points are the first and last level's.
	rings := make([][][]int, levels+1)
	var capPts [2][]sectionrecord.Point2
	var capIdx [2][]int
	var capLoops [2][][]int
	for j := range rings {
		amount := part(d, j, levels)
		// The level's height is linear in the amount.
		denoted := add(ivF(nearZ), mul(sub(ivF(farZ), ivF(nearZ)), ivQ(int64(j), int64(levels))))
		z := floatOf(denoted)
		zMoved := errorOf(denoted)
		rings[j] = make([][]int, len(loops))
		for li := range loops {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			pts, moved, err := ringAt(&loops[li], amount, counts[li])
			if err != nil {
				return nil, err
			}
			var loopIdx []int
			for k, p := range pts {
				rings[j][li] = append(rings[j][li], addVertex(p, z, proofbound.AbsSumUpper(moved[k], zMoved)))
			}
			end := 0
			if j == levels {
				end = 1
			}
			if j == 0 || j == levels {
				for k, p := range pts {
					loopIdx = append(loopIdx, len(capPts[end]))
					capPts[end] = append(capPts[end], p)
					capIdx[end] = append(capIdx[end], rings[j][li][k])
				}
				capLoops[end] = append(capLoops[end], loopIdx)
			}
		}
	}

	chordOf := map[*topo.Face]float64{}
	// Walls, the lower level first.
	for j := range levels {
		lower, upper := rings[j], rings[j+1]
		if dir < 0 {
			lower, upper = upper, lower
		}
		for li := range loops {
			base := 0
			n := len(lower[li])
			for i := range loops[li].walks {
				f, err := face(fmt.Sprintf("side(%d,%d)", li, loops[li].walks[i].Segs[0]))
				if err != nil {
					return nil, err
				}
				for k := range counts[li][i] {
					a, b := base+k, (base+k+1)%n
					topobuild.AddTriangle(mesh, [3]int{lower[li][a], lower[li][b], upper[li][b]}, f)
					topobuild.AddTriangle(mesh, [3]int{lower[li][a], upper[li][b], upper[li][a]}, f)
					if err := budget.Step(); err != nil {
						return nil, err
					}
				}
				base += counts[li][i]
				chordOf[f] = bounds[li][i]
			}
		}
	}

	// Caps.
	for end := range 2 {
		start := (end == 0) == dp.NearStart
		role := provenance.RoleCapEnd
		if start {
			role = provenance.RoleCapStart
		}
		f, err := face(role)
		if err != nil {
			return nil, err
		}
		tris, err := triangulation.Triangulate(ctx, capPts[end], capLoops[end])
		if err != nil {
			return nil, err
		}
		for _, tri := range tris {
			v := [3]int{capIdx[end][tri[0]], capIdx[end][tri[1]], capIdx[end][tri[2]]}
			if start {
				v[1], v[2] = v[2], v[1]
			}
			topobuild.AddTriangle(mesh, v, f)
		}
		sag := 0.0
		for li := range loops {
			for i := range loops[li].walks {
				sag = math.Max(sag, bounds[li][i])
			}
		}
		chordOf[f] = sag
	}
	if pl.Reflected() {
		for i := range mesh.Triangles {
			mesh.Triangles[i][1], mesh.Triangles[i][2] = mesh.Triangles[i][2], mesh.Triangles[i][1]
		}
	}
	if err := tessellation.RequireClosedMesh(mesh.Triangles); err != nil {
		return nil, fmt.Errorf(`%w: this drafted body's cells do not close into a watertight boundary`, decaderr.ErrUnsupported)
	}
	if err := tessellation.RequireVertexLinks(ctx, len(mesh.Vertices), mesh.Triangles); err != nil {
		return nil, err
	}
	// Each face first holds its largest β, then that plus its chord term.
	topobuild.SetVertexBounds(mesh, vertexBound)
	for _, f := range topobuild.Faces(body) {
		bound := proofbound.AbsSumUpper(chordOf[f], mesh.FaceBound[f])
		if !(bound <= chord) {
			return nil, fmt.Errorf(`%w: the requested tolerance is finer than this mesher places a drafted body with a parabolic edge`, decaderr.ErrUnsupported)
		}
		topobuild.SetFaceBound(mesh, f, bound)
	}

	// The area slack is each face's facet area against its proven area.
	facets := map[*topo.Face]float64{}
	for t, tri := range mesh.Triangles {
		a, b, c := mesh.Vertices[tri[0]], mesh.Vertices[tri[1]], mesh.Vertices[tri[2]]
		facets[mesh.Source[t]] += triangleArea(a, b, c)
	}
	for _, f := range topobuild.Faces(body) {
		mesh.AreaSlack = proofbound.AbsSumUpper(mesh.AreaSlack,
			math.Abs(facets[f]-f.Area), f.AreaBound, proofbound.ProductUpper(1e-12, f.Area))
	}
	return mesh, nil
}

func triangleArea(a, b, c r3.Vec) float64 {
	return b.Sub(a).Cross(c.Sub(a)).Len() / 2
}

// part is j/n of the amount d.
func part(d iv, j, n int) iv { return mul(d, ivQ(int64(j), int64(n))) }

func upperAbs(a iv) float64 { return proofbound.RatFloatUp(proofbound.IntervalAbsUpper(a)) }

// wallDeparture bounds how far the facets of wall w's denoted stations stand
// from it.
func wallDeparture(cl *conicLoop, w *conicWalk, d, rise iv, levels, count int) (float64, error) {
	sag := 0.0
	if w.from >= 0 {
		for _, i := range []int{w.from, w.to} {
			c := &cl.corners[i]
			if !c.parabolic {
				continue
			}
			curve, err := root(add(add(sq(c.u[2]), sq(c.v[2])), sq(mul(c.t[2], rise))))
			if err != nil {
				return 0, err
			}
			prev, err := c.param(part(d, 0, levels))
			if err != nil {
				return 0, err
			}
			for j := 1; j <= levels; j++ {
				next, err := c.param(part(d, j, levels))
				if err != nil {
					return 0, err
				}
				h := upperAbs(sub(next, prev))
				sag = math.Max(sag, proofbound.ProductUpper(upperAbs(curve), proofbound.ProductUpper(h, h))/4)
				prev = next
			}
		}
	}
	if !w.IsCircular() {
		return sag, nil
	}
	// swung is how far the wall's end at corner i has turned at amount t.
	swung := func(i int, t iv) (iv, error) {
		if i < 0 {
			return ivQ(0, 1), nil
		}
		return cl.corners[i].swung(t)
	}
	step := upperAbs(part(d, 1, levels)) // d is negative for a widening taper
	worst := 0.0
	for j := 1; j <= levels; j++ {
		t0, t1 := part(d, j-1, levels), part(d, j, levels)
		// A facet's vertices span one station step and the drift of an end
		// between the two levels.
		drift, sweep, radius := 0.0, 0.0, 0.0
		for _, end := range []int{w.from, w.to} {
			a, err := swung(end, t0)
			if err != nil {
				return 0, err
			}
			b, err := swung(end, t1)
			if err != nil {
				return 0, err
			}
			drift = math.Max(drift, upperAbs(sub(b, a)))
		}
		for _, t := range []iv{t0, t1} {
			s, err := cl.sweep(w, t)
			if err != nil {
				return 0, err
			}
			sweep = math.Max(sweep, upperAbs(s))
			radius = math.Max(radius, upperAbs(sub(w.radius, mul(ivQ(w.sigma, 1), t))))
		}
		phi := proofbound.AbsSumUpper(proofbound.UpRound(sweep/float64(count)), drift)
		worst = math.Max(worst, proofbound.AbsSumUpper(
			proofbound.ProductUpper(radius, proofbound.ProductUpper(phi, phi))/8,
			proofbound.ProductUpper(step, phi)/4))
	}
	return proofbound.AbsSumUpper(worst, sag), nil
}

// startAngle is arc walk w's start angle at t = 0; a whole circle starts at 0.
func startAngle(cl *conicLoop, w *conicWalk) (iv, error) {
	if w.from < 0 {
		return ivQ(0, 1), nil
	}
	base, err := cl.corners[w.from].at(ivQ(0, 1))
	if err != nil {
		return iv{}, err
	}
	y, x := sub(base[1], w.c[1]), sub(base[0], w.c[0])
	if below(x) {
		// Turn by a half turn, so that the box stays clear of the branch cut.
		return add(angle(neg(y), neg(x)), mul(proofbound.TwoPiInterval(), ivQ(1, 2))), nil
	}
	return angle(y, x), nil
}

// ringAt is one loop's section at amount t: for each walk its start corner and
// its interior stations, the end corner belonging to the next walk. moved bounds
// each point's distance from its denoted station.
func ringAt(cl *conicLoop, t iv, counts []int) (pts []sectionrecord.Point2, moved []float64, err error) {
	hold := func(p vec) {
		u, v := floatOf(p[0]), floatOf(p[1])
		pts = append(pts, sectionrecord.Point2{U: u, V: v})
		moved = append(moved, proofbound.AbsSumUpper(
			proofbound.IntervalFloatError(p[0], u), proofbound.IntervalFloatError(p[1], v)))
	}
	for i := range cl.walks {
		w := &cl.walks[i]
		if w.from >= 0 {
			p, err := cl.corners[w.from].at(t)
			if err != nil {
				return nil, nil, err
			}
			hold(p)
		}
		if !w.IsCircular() {
			continue
		}
		start, err := startAngle(cl, w)
		if err != nil {
			return nil, nil, err
		}
		if w.from >= 0 {
			swung, err := cl.corners[w.from].swung(t)
			if err != nil {
				return nil, nil, err
			}
			start = add(start, swung)
		}
		sweep, err := cl.sweep(w, t)
		if err != nil {
			return nil, nil, err
		}
		radius := sub(w.radius, mul(ivQ(w.sigma, 1), t))
		first := 1
		if w.from < 0 {
			first = 0
		}
		for k := first; k < counts[i]; k++ {
			sin, cos, ok := proofbound.RadSinCosSpan(add(start, mul(sweep, ivQ(int64(k), int64(counts[i])))))
			if !ok {
				return nil, nil, errConicUnbounded
			}
			hold(vec{add(w.c[0], mul(radius, cos)), add(w.c[1], mul(radius, sin))})
		}
	}
	return pts, moved, nil
}
