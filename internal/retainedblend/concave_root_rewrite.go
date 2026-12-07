package retainedblend

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/facetproof"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

const rootSteps = 32

type rootStrip struct {
	columns [2][rootSteps + 1]int
}

type rootCorner [rootSteps + 1][rootSteps + 1]int

type rootRewrite struct {
	*work
	openRoot
	grid    [rootSteps + 1]rootStation
	strips  [3]rootStrip
	corners [2]rootCorner
	bound   float64
	round   float64
}

func rewriteOpenRoot(ctx context.Context, env topo.Env, fp facetedrecord.Payload,
	plan openRoot, spec blendSpec, faceIndex map[*topo.Face]int) (*topo.Body, error) {
	scale := max(1, spec.r)
	for _, v := range fp.Verts {
		scale = max(scale, math.Abs(v.X), math.Abs(v.Y), math.Abs(v.Z))
	}
	w := newWork(fp, rim{scale: scale}, spec)
	q := rootRewrite{work: w, openRoot: plan, grid: rootStations(spec.r)}
	q.round = proofbound.ProductUpper(64*ulp, scale)
	q.bound = proofbound.AbsSumUpper(proofbound.ProductUpper(spec.r, 1.0/(rootSteps*rootSteps)), q.round)
	// The closest nonpole row to the tip still has distance at least
	// r/(2*n²). An interior azimuth component and the spacing projected
	// along the difference of the wall normals are at least r/(2*n³).
	// Leave room for rounding on both ends of each projected interval.
	if !(q.round < spec.r/(32*rootSteps*rootSteps*rootSteps)) || math.IsInf(q.bound, 0) {
		return nil, rootRefusal("cannot resolve the setback at this scale")
	}
	trims, err := plan.trims(w, proofbound.AbsSumUpper(spec.r, q.round))
	if err != nil {
		return nil, err
	}
	q.rootVertices()
	var ranges [10][2]int
	groups := append([]facetedrecord.Group(nil), fp.Groups...)
	for i, trim := range trims {
		loop := q.trimLoop(i, trim)
		g := &groups[trim.group]
		g.HasCentroid = false
		g.Centroid = measurement.VecMeasurement{}
		g.MeshSlab = nil
		if i == rootCap {
			g.Upstream = nil // the added planar regions have no upstream attribution
		}
		ranges[i][0] = len(w.out)
		if !w.simpleLoop(loop, plan.planes[i].n, true) {
			return nil, rootRefusal("leaves a nonsimple held trim")
		}
		if err := w.retriangulate(plan.planes[i].n, [][]int{loop}, trim.group); err != nil {
			return nil, err
		}
		ranges[i][1] = len(w.out)
		w.removed = append(w.removed, trim.facets...)
	}
	stripFrom := len(w.out)
	for i := range 5 {
		ord := i
		if i < 3 {
			ord = plan.ords[i]
		}
		group := len(groups)
		groups = append(groups, facetedrecord.Group{
			Origins: []provenance.Ref{{Producer: env.Ref, Role: fmt.Sprintf("fillet(%d)", ord)}},
			Source:  facetedrecord.BlendSource(env.Ref, ord),
		})
		ranges[5+i][0] = len(w.out)
		if i < 3 {
			q.emitRootStrip(i, group)
		} else {
			q.emitRootCorner(i-3, group)
		}
		ranges[5+i][1] = len(w.out)
	}
	if err := w.checkStripClear(ctx, stripFrom, [][2]int{ranges[rootCap]}); err != nil {
		return nil, err
	}
	area, vol, err := q.rootBounds(trims, ranges)
	if err != nil {
		return nil, err
	}
	return q.publishRoot(ctx, env, groups, faceIndex, area, vol)
}

func (q *rootRewrite) rootVertices() {
	n := q.planes[rootBase].n
	var tips [4]int
	for i, v := range q.ids {
		tips[i] = q.vertex(q.verts[v].Add(n.Scale(q.spec.r)), q.bound)
	}
	for i := range q.strips {
		for j := range 2 {
			origin := q.verts[q.ids[i+j]]
			col := &q.strips[i].columns[j]
			for k, station := range q.grid[:rootSteps] {
				p := origin.Add(n.Scale(station.heldHeight)).Add(q.planes[i].n.Scale(station.heldDistance))
				col[k] = q.vertex(p, q.bound)
			}
			col[rootSteps] = tips[i+j]
		}
	}
	for i := range q.corners {
		origin := q.verts[q.ids[i+1]]
		a, b := q.planes[i].n, q.planes[i+1].n
		for j, meridian := range q.grid[:rootSteps] {
			row := &q.corners[i][j]
			row[0] = q.strips[i].columns[1][j]
			row[rootSteps] = q.strips[i+1].columns[0][j]
			center := origin.Add(n.Scale(meridian.heldHeight))
			for k := 1; k < rootSteps; k++ {
				azimuth := q.grid[k]
				v := center.Add(a.Scale(meridian.heldDistance * azimuth.heldCos)).
					Add(b.Scale(meridian.heldDistance * azimuth.heldSin))
				row[k] = q.vertex(v, q.bound)
			}
		}
		for j := range q.corners[i][rootSteps] {
			q.corners[i][rootSteps][j] = tips[i+1]
		}
	}
}

func (q *rootRewrite) trimLoop(i int, trim rootTrim) []int {
	loop := trim.loops[0]
	switch i {
	case rootBase:
		run := append(slices.Clone(q.corners[0][0][:]), q.corners[1][0][:]...)
		run = append([]int{q.strips[0].columns[0][0]}, run...)
		run = append(run, q.strips[2].columns[1][0])
		start, count := trim.replace[0], trim.replace[1]
		if loop[start] != q.ids[0] {
			slices.Reverse(run)
		}
		for j := count; j < len(loop); j++ {
			run = append(run, loop[(start+j)%len(loop)])
		}
		return run
	case rootCap:
		var outline []int
		for j, v := range loop {
			var col []int
			var wall int
			switch v {
			case q.ids[0]:
				col = q.strips[0].columns[0][:]
			case q.ids[3]:
				col = q.strips[2].columns[1][:]
				wall = 2
			default:
				outline = append(outline, v)
				continue
			}
			prev := loop[(j+len(loop)-1)%len(loop)]
			if rootAxis(q.verts[prev].Sub(q.verts[v])) != q.planes[wall].n {
				col = slices.Clone(col)
				slices.Reverse(col)
			}
			outline = append(outline, col...)
		}
		return outline
	default:
		loop = slices.Clone(loop)
		for j, v := range q.ids[i : i+2] {
			loop[indexIn(loop, v)] = q.strips[i].columns[j][rootSteps]
		}
		return loop
	}
}

func (q *rootRewrite) emitRootStrip(i, group int) {
	a, b := q.strips[i].columns[0], q.strips[i].columns[1]
	n := q.planes[rootBase].n.Add(q.planes[i].n)
	for j := range rootSteps {
		q.emitRootFacet([3]int{a[j], b[j], b[j+1]}, group, n)
		q.emitRootFacet([3]int{a[j], b[j+1], a[j+1]}, group, n)
	}
}

func (q *rootRewrite) emitRootCorner(i, group int) {
	n := q.planes[rootBase].n.Add(q.planes[i].n).Add(q.planes[i+1].n)
	grid := &q.corners[i]
	for j := range rootSteps {
		for k := range rootSteps {
			a, b, c, d := grid[j][k], grid[j][k+1], grid[j+1][k+1], grid[j+1][k]
			q.emitRootFacet([3]int{a, b, c}, group, n)
			if c != d {
				q.emitRootFacet([3]int{a, c, d}, group, n)
			}
		}
	}
}

func (q *rootRewrite) emitRootFacet(t [3]int, group int, n r3.Vec) {
	a, b, c := q.verts[t[0]], q.verts[t[1]], q.verts[t[2]]
	if b.Sub(a).Cross(c.Sub(a)).Dot(n) < 0 {
		t[1], t[2] = t[2], t[1]
	}
	q.emit(t, group)
}

func (q *rootRewrite) publishRoot(ctx context.Context, env topo.Env, groups []facetedrecord.Group,
	faceIndex map[*topo.Face]int, area, vol float64) (*topo.Body, error) {
	gone := make(map[int]struct{}, len(q.removed))
	for _, j := range q.removed {
		gone[j] = struct{}{}
	}
	facets := make([][3]int, 0, len(q.fp.Tris)-len(gone)+len(q.out))
	src := make([]int, 0, cap(facets))
	for j, t := range q.fp.Tris {
		if _, removed := gone[j]; !removed {
			facets = append(facets, t)
			src = append(src, q.fp.Src[j])
		}
	}
	facets = append(facets, q.out...)
	src = append(src, q.outSrc...)
	verts, beta, facets := compact(q.verts, q.beta, facets)
	bound := facetproof.FacetBoundMax(facets, beta)
	oldGeom, err := groupGeom(ctx, faceIndex, q.fp, true)
	if err != nil {
		return nil, err
	}
	return buildCharged(ctx, env, facetedrecord.Payload{
		Verts: verts, VertexBound: beta, Tris: facets, Src: src, Groups: groups,
		MeshBound:   bound,
		VolSymDiff:  proofbound.AbsSumUpper(q.fp.VolSymDiff, vol),
		AreaSlack:   proofbound.AbsSumUpper(q.fp.AreaSlack, area),
		DPair:       facetedrecord.SourceDiameterUpper(verts, bound),
		Xform:       q.fp.Xform,
		ExactPlaced: q.fp.ExactPlaced,
	}, oldGeom)
}
