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
// offset amount, each wall a strip between consecutive rings. Every vertex lies
// on the surface. A facet of a cone whose vertices span an angle φ and radii Δr
// apart stands within r·φ²/8 + Δr·φ/4 of it, and a chord of a parabola over a
// parameter step h within |C|·h²/4 of it, C its square coefficient. The mesh
// states no occupied-volume proof, so mesh Booleans refuse it.

const conicMeshLimit = 1 << 20 // cells of one wall strip set

type conicMeshPlan struct {
	levels int
	counts [][]int
}

// TessellateConic meshes body, whose payload is cp, to within chord.
func TessellateConic(ctx context.Context, body *topo.Body, cp ConicPayload, chord float64) (*topo.Mesh, error) {
	loops, d, tan, err := cp.analysis(ctx)
	if err != nil {
		return nil, err
	}
	dp := cp.draft
	held, rise := floatOf(d), 1/floatOf(tan)
	nearZ, _, farZ, _ := dp.Levels()
	dir := math.Copysign(1, farZ-nearZ)
	budget := proofbound.NewWorkBudget(ctx)

	// Refine until every wall's departure is within chord.
	plan := conicMeshPlan{levels: 4, counts: make([][]int, len(loops))}
	for li := range loops {
		plan.counts[li] = make([]int, len(loops[li].walks))
		for i := range plan.counts[li] {
			plan.counts[li][i] = 1
			if loops[li].walks[i].IsCircular() {
				plan.counts[li][i] = 8
			}
		}
	}
	var bounds [][]float64 // per loop, per walk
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
				b, err := wallDeparture(cl, w, held, rise, plan.levels, plan.counts[li][i])
				if err != nil {
					return nil, err
				}
				bounds[li][i] = b
				cells += plan.levels * plan.counts[li][i]
				if b <= chord {
					continue
				}
				over = true
				if w.IsCircular() {
					plan.counts[li][i] *= 2
				}
			}
		}
		if !over {
			break
		}
		plan.levels *= 2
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
	addVertex := func(p sectionrecord.Point2, z, plane float64) int {
		v := pl.Point(p.U, p.V, z)
		mesh.Vertices = append(mesh.Vertices, v)
		vertexBound = append(vertexBound, proofbound.AbsSumUpper(plane, pl.PointRound(p.U, p.V, z, v), dp.AxialDelta()))
		return len(mesh.Vertices) - 1
	}

	// rings[j][li] is loop li's vertex ring at level j, walk by walk; the cap
	// points are the first and last level's.
	rings := make([][][]int, plan.levels+1)
	var capPts [2][]sectionrecord.Point2
	var capIdx [2][]int
	var capLoops [2][][]int
	for j := range rings {
		amount := held * float64(j) / float64(plan.levels)
		z := nearZ + dir*amount*rise
		if j == plan.levels {
			amount, z = held, farZ
		}
		rings[j] = make([][]int, len(loops))
		for li := range loops {
			if err := budget.Step(); err != nil {
				return nil, err
			}
			pts, err := ringAt(&loops[li], amount, plan.counts[li])
			if err != nil {
				return nil, err
			}
			scale := 0.0
			for _, p := range pts {
				scale = math.Max(scale, math.Abs(p.U)+math.Abs(p.V))
			}
			plane := proofbound.AbsSumUpper(proofbound.ProductUpper(1e-14, scale+math.Abs(held)), dp.FarDelta)
			var loopIdx []int
			for _, p := range pts {
				rings[j][li] = append(rings[j][li], addVertex(p, z, plane))
			}
			end := 0
			if j == plan.levels {
				end = 1
			}
			if j == 0 || j == plan.levels {
				for k, p := range pts {
					loopIdx = append(loopIdx, len(capPts[end]))
					capPts[end] = append(capPts[end], p)
					capIdx[end] = append(capIdx[end], rings[j][li][k])
				}
				capLoops[end] = append(capLoops[end], loopIdx)
			}
		}
	}

	// Walls, the lower level first.
	for j := range plan.levels {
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
				for k := range plan.counts[li][i] {
					a, b := base+k, (base+k+1)%n
					topobuild.AddTriangle(mesh, [3]int{lower[li][a], lower[li][b], upper[li][b]}, f)
					topobuild.AddTriangle(mesh, [3]int{lower[li][a], upper[li][b], upper[li][a]}, f)
					if err := budget.Step(); err != nil {
						return nil, err
					}
				}
				base += plan.counts[li][i]
				topobuild.SetFaceBound(mesh, f, proofbound.UpRound(bounds[li][i]))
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
		topobuild.SetFaceBound(mesh, f, proofbound.UpRound(sag))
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
	topobuild.SetVertexBounds(mesh, vertexBound)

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

// wallDeparture bounds how far wall w's strips stand from it.
func wallDeparture(cl *conicLoop, w *conicWalk, d, rise float64, levels, count int) (float64, error) {
	sag := 0.0
	step := func(j int) iv { return ivF(d * float64(j) / float64(levels)) }
	if w.from >= 0 {
		for _, i := range []int{w.from, w.to} {
			c := &cl.corners[i]
			if !c.parabolic {
				continue
			}
			curve := math.Hypot(math.Hypot(floatOf(c.u[2]), floatOf(c.v[2])), floatOf(c.t[2])*rise)
			prev, err := c.param(step(0))
			if err != nil {
				return 0, err
			}
			for j := 1; j <= levels; j++ {
				next, err := c.param(step(j))
				if err != nil {
					return 0, err
				}
				h := floatOf(next) - floatOf(prev)
				sag = math.Max(sag, curve*h*h/4*(1+1e-9))
				prev = next
			}
		}
	}
	if !w.IsCircular() {
		return sag, nil
	}
	worst := 0.0
	r := func(j int) float64 {
		return floatOf(w.radius) - float64(w.sigma)*d*float64(j)/float64(levels)
	}
	prevStart, prevSweep, err := arcWindow(cl, w, 0)
	if err != nil {
		return 0, err
	}
	for j := 1; j <= levels; j++ {
		start, sweep, err := arcWindow(cl, w, d*float64(j)/float64(levels))
		if err != nil {
			return 0, err
		}
		// A facet's vertices span one station step and the stations' drift
		// between the two levels, at most the drift of an end.
		drift := math.Max(math.Abs(start-prevStart), math.Abs(start+sweep-prevStart-prevSweep))
		phi := math.Max(math.Abs(sweep), math.Abs(prevSweep))/float64(count) + drift
		radius := math.Max(math.Abs(r(j)), math.Abs(r(j-1)))
		worst = math.Max(worst, (radius*phi*phi/8+math.Abs(d)/float64(levels)*phi/4)*(1+1e-9))
		prevStart, prevSweep = start, sweep
	}
	return worst + sag, nil
}

// arcWindow is arc walk w's start angle and signed sweep at amount t.
func arcWindow(cl *conicLoop, w *conicWalk, t float64) (float64, float64, error) {
	if w.from < 0 {
		return 0, floatOf(w.sweep0), nil
	}
	sweep, err := cl.sweep(w, ivF(t))
	if err != nil {
		return 0, 0, err
	}
	// The start turns continuously from its angle at t = 0.
	base, err := cl.corners[w.from].at(ivQ(0, 1))
	if err != nil {
		return 0, 0, err
	}
	a0 := math.Atan2(floatOf(base[1])-w.CV, floatOf(base[0])-w.CU)
	swung, err := cl.corners[w.from].swung(ivF(t))
	if err != nil {
		return 0, 0, err
	}
	return a0 + floatOf(swung), floatOf(sweep), nil
}

// ringAt is one loop's section at amount t: for each walk its start corner and
// its interior stations, the end corner belonging to the next walk.
func ringAt(cl *conicLoop, t float64, counts []int) ([]sectionrecord.Point2, error) {
	var out []sectionrecord.Point2
	for i := range cl.walks {
		w := &cl.walks[i]
		if w.from >= 0 {
			p, err := cl.corners[w.from].at(ivF(t))
			if err != nil {
				return nil, err
			}
			out = append(out, sectionrecord.Point2{U: floatOf(p[0]), V: floatOf(p[1])})
		}
		if !w.IsCircular() {
			continue
		}
		start, sweep, err := arcWindow(cl, w, t)
		if err != nil {
			return nil, err
		}
		radius := floatOf(w.radius) - float64(w.sigma)*t
		first := 1
		if w.from < 0 {
			first = 0
		}
		for k := first; k < counts[i]; k++ {
			a := start + sweep*float64(k)/float64(counts[i])
			out = append(out, sectionrecord.Point2{U: w.CU + radius*math.Cos(a), V: w.CV + radius*math.Sin(a)})
		}
	}
	return out, nil
}
