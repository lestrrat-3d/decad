package retainedblend

import (
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/provenance"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// edgeRun is where the straight edge sits in one face's boundary loop: the
// loop, the direction along it from end 0 to end 1, the vertices between the
// two ends, and at each end the collinear vertices leaving along the face's
// meeting with the end face.
type edgeRun struct {
	loop  int
	step  int
	i0    int
	inner []int
	chain [2][]int
	dir   [2]r3.Vec // unit direction of each chain, leaving the corner
}

// locate finds the straight edge in face f's loops.
func (w *work) locate(f faceLoops, l line, pl plane, fG [2]faceLoops) (edgeRun, error) {
	slack := l.slack()
	var dirs [2]r3.Vec
	var onChain [2]func(int) bool
	for i := range 2 {
		end := l.ends[i]
		dir, ok := pl.n.Cross(end.g.n).Normalize()
		if !ok {
			return edgeRun{}, fmt.Errorf("%w: a face is parallel to an end face", decaderr.ErrUnsupported)
		}
		dirs[i] = dir
		onChain[i] = func(v int) bool { return distToLine(w.verts[v], end.exact, dir) <= w.beta[v]+slack }
	}
	onE := func(v int) bool { return distToLine(w.verts[v], l.ends[0].exact, l.d) <= w.beta[v]+slack }
	round := func(i int) bool { return l.ends[i].cyl != nil && pl == l.a }
	for i := range 2 {
		if round(i) {
			onChain[i] = l.ends[i].cyl.arc.chainWalker(w, 0, fG[i])
		}
	}
	run, err := w.locateBy(f, l.ends[0].v, l.ends[1].v, onE, onChain)
	if err != nil {
		return edgeRun{}, err
	}
	for i := range 2 {
		if round(i) {
			if run.chain[i], err = l.ends[i].cyl.chainAlong(w, run.chain[i], w.tau+slack); err != nil {
				return edgeRun{}, err
			}
		}
	}
	for i := range 2 {
		last := w.verts[run.chain[i][len(run.chain[i])-1]]
		dir := dirs[i]
		if last.Sub(l.ends[i].exact).Dot(dir) < 0 {
			dir = dir.Scale(-1)
		}
		run.dir[i] = dir
	}
	return run, nil
}

// locateBy finds the edge between the held vertices v0 and v1 in face f's
// loops: the loop, the direction along it, the vertices between the ends that
// satisfy onE, and at each end the vertices leaving the corner that satisfy
// onChain. The chain directions are left for the caller.
func (w *work) locateBy(f faceLoops, v0, v1 int, onE func(int) bool, onChain [2]func(int) bool) (edgeRun, error) {
	li, ok := f.loopWith(v0, v1)
	if !ok {
		return edgeRun{}, fmt.Errorf("%w: the edge's ends lie on no one loop of its face", decaderr.ErrUnsupported)
	}
	loop := f.loops[li]
	n := len(loop)
	i0, i1 := indexIn(loop, v0), indexIn(loop, v1)
	run := edgeRun{loop: li, i0: i0}
	found := 0
	for _, step := range []int{1, -1} {
		var inner []int
		good := true
		for i := ((i0+step)%n + n) % n; i != i1; i = ((i+step)%n + n) % n {
			if !onE(loop[i]) {
				good = false
				break
			}
			inner = append(inner, loop[i])
		}
		if good {
			run.step, run.inner = step, inner
			found++
		}
	}
	if found != 1 {
		return edgeRun{}, fmt.Errorf("%w: the edge is not one run of its face's boundary", decaderr.ErrUnsupported)
	}
	for i := range 2 {
		at, step := i0, -run.step
		if i == 1 {
			at, step = i1, run.step
		}
		run.chain[i] = walk(loop, at, step, onChain[i])
		if len(run.chain[i]) == 0 {
			return edgeRun{}, fmt.Errorf("%w: a face leaves an edge end along no straight run", decaderr.ErrUnsupported)
		}
	}
	return run, nil
}

// tau is the distance of p from corner exact along dir.
func tau(p, exact, dir r3.Vec) float64 { return p.Sub(exact).Dot(dir) }

// behindSetback lists the vertices of a chain, which leaves the corner exact
// along dir, that give way to the setback point at tp along it: each one before
// the point, and one too near the point to order against it. Such a vertex lies on
// the chain's straight line within its bound, as the point and the chain's next
// vertex do. Where only the chain's two faces meet at it, both rebuild without it,
// and nothing but a point of the line is lost. A corner of a third face, or the
// chain's last vertex, is a point the boundary turns at and refuses.
func (w *work) behindSetback(chain []int, tp float64, exact, dir r3.Vec, margin float64) ([]int, error) {
	var rem []int
	for k, c := range chain {
		tc := tau(w.verts[c], exact, dir)
		near := math.Abs(tc-tp) <= 4*margin
		if near && (k == len(chain)-1 || w.facesAt(c) != 2) {
			return nil, fmt.Errorf("%w: a setback point falls on a vertex of its face's boundary", decaderr.ErrUnsupported)
		}
		if near || tc < tp {
			rem = append(rem, c)
		}
	}
	return rem, nil
}

// facesAt is how many held faces meet at vertex v.
func (w *work) facesAt(v int) int {
	faces := map[int]struct{}{}
	for t, tri := range w.fp.Tris {
		if tri[0] == v || tri[1] == v || tri[2] == v {
			faces[w.fp.FaceOf[t]] = struct{}{}
		}
	}
	return len(faces)
}

// setbackPoint is the meeting of the line through base parallel to d with the
// end plane g.
func setbackPoint(base, d r3.Vec, g plane) r3.Vec {
	return base.Add(d.Scale(-g.offset(base) / d.Dot(g.n)))
}

// rowStep is the largest angle between neighbouring rows of a straight edge's
// fillet of radius r whose rows end on planes with |d·n| at least c. A row
// chord's sagitta in the cross-section is r·(1 − cos(Δα/2)); projected along
// the edge onto an end plane it grows by up to 1/|d·n|, so the step keeps the
// cross-section's sagitta within tau·c and the end plane's within tau, which
// every row vertex's bound tau + slack states
// (agent-docs/modify-design.md Part E §6.3).
func rowStep(tau, r, c float64) float64 { return 2 * math.Acos(1-math.Min(tau*c/r, 1)) }

// endSine is the smallest of c and |d·n| over the planes' normals n: the
// sine of the shallowest angle at which an edge along d meets the planes its
// rows end on.
func endSine(c float64, d r3.Vec, planes ...plane) float64 {
	for _, p := range planes {
		c = min(c, math.Abs(d.Dot(p.n)))
	}
	return c
}

// rewriteLineEdge blends one straight edge and builds the body over the
// rewritten mesh.
func rewriteLineEdge(ctx context.Context, env topo.Env, fp facetedrecord.Payload, l line, spec blendSpec,
	role string, ord int, faceIndex map[*topo.Face]int) (*topo.Body, error) {
	w := newWork(fp, rim{scale: l.scale, charge: l.charge}, spec)
	slack := l.slack()
	margin := w.tau + slack
	if l.onCylinder() && !spec.fillet {
		return nil, errEndNotRetained()
	}

	faces := [4]faceLoops{}
	for k, f := range []*topo.Face{l.faceA, l.faceB, l.ends[0].face, l.ends[1].face} {
		var err error
		// The rewrite re-triangulates all four faces from their boundary loops, so a vertex a face holds off
		// its boundary is dropped with the old facets when it lies exactly on the face's own plane: the
		// point a mesh adds to fan a face, as the orthogonal Boolean's results do.
		var end *plane
		switch k {
		case 0:
			end = &l.a
		case 1:
			end = &l.b
		default:
			end = &l.ends[k-2].g
			if l.ends[k-2].cyl != nil {
				var err error
				if faces[k], err = w.cylFaceLoops(faceIndex[f]); err != nil {
					return nil, err
				}
				continue
			}
		}
		if faces[k], err = w.faceLoops(faceIndex[f], end); err != nil {
			return nil, err
		}
	}
	fA, fB, fG := faces[0], faces[1], [2]faceLoops{faces[2], faces[3]}
	runA, err := w.locate(fA, l, l.a, fG)
	if err != nil {
		return nil, err
	}
	runB, err := w.locate(fB, l, l.b, fG)
	if err != nil {
		return nil, err
	}
	// Each chain's direction is a tag line, A ∩ G or B ∩ G, and locate takes
	// its sense from the chain's last vertex. That sense is certain only when
	// the vertex lies farther along the line than its bound; the faces' sides
	// and the end faces' turns below are read from these directions.
	for _, run := range []edgeRun{runA, runB} {
		for i := range 2 {
			last := run.chain[i][len(run.chain[i])-1]
			if tau(w.verts[last], l.ends[i].exact, run.dir[i]) <= w.beta[last]+margin {
				return nil, fmt.Errorf("%w: a face leaves an edge end along too short a run to read its direction",
					decaderr.ErrUnsupported)
			}
		}
	}

	// A face lies to the left of its own boundary, so the way into it from
	// the edge is the face normal crossed with the way the loop runs along the
	// edge. That holds whether the face is convex or reflex at the ends.
	e0 := l.ends[0].exact
	along := func(run edgeRun) r3.Vec {
		if run.step > 0 {
			return l.d
		}
		return l.d.Scale(-1)
	}
	wA, wB := l.a.n.Cross(along(runA)), l.b.n.Cross(along(runB))
	convex := l.b.n.Dot(wA) < 0
	if (l.a.n.Dot(wB) < 0) != convex || l.edgeConvex != convex {
		return nil, fmt.Errorf("%w: the edge's convexity disagrees with its two tags", decaderr.ErrUnsupported)
	}
	// At each end a face either leaves the edge on its own side (convex at the
	// corner: the blend trims it) or turns back past the edge's line (reflex
	// there: the blend's setback edge runs on to the end plane past the corner,
	// and the end face takes the blend's end cap, for a concave fill and a
	// convex cut alike).
	var kind [2][2]sideKind
	for i := range 2 {
		for f, c := range []struct {
			run edgeRun
			w   r3.Vec
		}{{runA, wA}, {runB, wB}} {
			s := c.run.dir[i].Dot(c.w)
			switch {
			case s > minSine:
				kind[i][f] = trims
			case s < -minSine:
				kind[i][f] = extends
			default:
				return nil, fmt.Errorf("%w: a face leaves an edge end along the edge's own line", decaderr.ErrUnsupported)
			}
		}
		if kind[i][0] == extends && kind[i][1] == extends {
			return nil, fmt.Errorf("%w: both faces are reflex at an edge end", decaderr.ErrUnsupported)
		}
	}

	// The setback sizes, and the exact rows of the blend.
	tA, tB := spec.planeSetback(), spec.wallSetback()
	if spec.fillet {
		tA = spec.r * math.Tan(l.phi/2)
		tB = tA
	}
	if !(tA > 0) || !(tB > 0) {
		return nil, fmt.Errorf("%w: a blend needs a positive size", decaderr.ErrDegenerate)
	}
	baseA, baseB := e0.Add(wA.Scale(tA)), e0.Add(wB.Scale(tB))
	var tag blendTag
	var rowsAt []r3.Vec
	var center r3.Vec
	if spec.fillet {
		ball := 1.0
		if convex {
			ball = -1
		}
		center = baseA.Add(l.a.n.Scale(ball * spec.r))
		if center.Sub(baseB.Add(l.b.n.Scale(ball*spec.r))).Len() > 16*slack*math.Max(1, spec.r) {
			return nil, fmt.Errorf("%w: the blend's tangent points do not share one ball", decaderr.ErrUnsupported)
		}
		a0, a1 := l.a.n.Scale(-ball), l.b.n.Scale(-ball)
		// The rows end on the end planes, where each chord stands for an arc
		// of the ellipse the cylinder cuts there.
		step := rowStep(w.tau, spec.r, endSine(1, l.d, l.ends[0].g, l.ends[1].g))
		for _, end := range l.ends {
			if end.cyl == nil {
				continue
			}
			s, err := end.cyl.cylinderStep(w.tau, spec.r)
			if err != nil {
				return nil, err
			}
			step = min(step, s)
		}
		m := max(2, int(math.Ceil(l.phi/step)))
		sin := math.Sin(l.phi)
		for j := 0; j <= m; j++ {
			alpha := l.phi * float64(j) / float64(m)
			rowsAt = append(rowsAt, center.Add(a0.Scale(spec.r*math.Sin(l.phi-alpha)/sin)).
				Add(a1.Scale(spec.r*math.Sin(alpha)/sin)))
		}
		rowsAt[0], rowsAt[m] = baseA, baseB
	} else {
		rowsAt = []r3.Vec{baseA, baseB}
	}
	m := len(rowsAt) - 1
	// A chamfer's feet are the exact meetings of its setback lines with the end planes, where the
	// receiver's corners allow it (agent-docs/exact-chamfer-design.md §4); the rest keep the grid
	// tolerance.
	var feet [2][2]lineFoot
	exactFeet := false
	if !spec.fillet {
		feet, exactFeet = w.exactLineFeet(l, runA, runB, fG, wA, wB, tA, tB)
	}

	// Per end: the setback points, the chains' removed parts and the gates.
	var rowIdx [2][]int
	var remA, remB [2][]int
	for i := range 2 {
		end := l.ends[i]
		rowIdx[i] = make([]int, m+1)
		for j, p := range rowsAt {
			if exactFeet {
				rowIdx[i][j] = w.vertex(feet[i][j].p, feet[i][j].bound)
				continue
			}
			bound := w.tau + slack
			if end.cyl != nil {
				bound = proofbound.AbsSumUpper(bound, end.cyl.rounding(end.cyl.sine(spec.r)))
			}
			rowIdx[i][j] = w.vertex(end.rowsEnd(p, l.d), bound)
		}
		for f, side := range []struct {
			run  edgeRun
			rows int
			rem  *[2][]int
		}{{runA, 0, &remA}, {runB, m, &remB}} {
			p := w.verts[rowIdx[i][side.rows]]
			if end.cyl != nil && f == 0 {
				rem, err := end.cyl.arc.cylSetback(w, 0, p, side.run.chain[i], margin)
				if err != nil {
					return nil, err
				}
				side.rem[i] = rem
				continue
			}
			tp := tau(p, end.exact, side.run.dir[i])
			chain := side.run.chain[i]
			if kind[i][f] == extends {
				// The setback point lies beyond the corner, on the line the
				// chain leaves along, where the face carries on.
				if tp >= -margin {
					return nil, fmt.Errorf("%w: a setback point lies on the wrong side of an edge end", decaderr.ErrUnsupported)
				}
				continue
			}
			last := tau(w.verts[chain[len(chain)-1]], end.exact, side.run.dir[i])
			if tp <= margin {
				return nil, fmt.Errorf("%w: a setback point lies behind an edge end", decaderr.ErrUnsupported)
			}
			if err := clearance(last-tp, w.beta[chain[len(chain)-1]]+margin, "the face beside the edge"); err != nil {
				return nil, err
			}
			rem, err := w.behindSetback(chain, tp, end.exact, side.run.dir[i], margin)
			if err != nil {
				return nil, err
			}
			side.rem[i] = rem
		}
	}
	// Every row of the strip must run forward along the edge from its end on
	// G0 to its end on G1. Where a face runs on past a corner, the rows end on
	// G's plane outside the edge's own span, and a steep enough end plane
	// brings a row's two ends together or past each other: that strip folds,
	// and its end caps cross.
	for j := range rowsAt {
		a, b := rowIdx[0][j], rowIdx[1][j]
		if w.verts[b].Sub(w.verts[a]).Dot(l.d) <= w.beta[a]+w.beta[b]+margin {
			return nil, fmt.Errorf("%w: a row of the blend's strip is no longer than its bounds along the edge",
				decaderr.ErrUnsupported)
		}
	}

	// The end faces: each loses the corner or gains the end cap, keeps clear of
	// it, and agrees with the faces beside the edge about the chains.
	var gLoops [2][][]int
	var gains [2]bool
	for i := range 2 {
		dirs := [2]r3.Vec{runA.dir[i], runB.dir[i]}
		loops, t, err := w.endFace(l.ends[i], fG[i], runA.chain[i], runB.chain[i], kind[i], remA[i], remB[i],
			rowIdx[i], margin, convex, &dirs)
		if err != nil {
			return nil, err
		}
		// Under a convex edge, a face beside it that extends past the corner
		// leaves the blend's end cap beside G's corner, across G's chain on the
		// other face: G takes it, as it takes a concave edge's fill.
		t = t || (convex && (kind[i][0] == extends || kind[i][1] == extends))
		gLoops[i], gains[i] = loops, t
		if l.ends[i].cyl != nil && (!t || kind[i] != [2]sideKind{trims, trims}) {
			return nil, fmt.Errorf("%w: an edge end meets a cylinder that does not take the blend's end cap",
				decaderr.ErrUnsupported)
		}
		if t && l.ends[i].tilt != 0 {
			// A cap an end face takes is new surface beside its held face, where an oblique
			// plane's extent says nothing of the true plane.
			return nil, fmt.Errorf("%w: an oblique end plane that takes the blend's end cap is not built",
				decaderr.ErrUnsupported)
		}
	}

	// The faces beside the edge swap the edge for its setback edge.
	aLoops, err := w.replaceEdge(fA, runA, l, remA, kindsOf(kind, 0), [2]int{rowIdx[0][0], rowIdx[1][0]})
	if err != nil {
		return nil, err
	}
	bLoops, err := w.replaceEdge(fB, runB, l, remB, kindsOf(kind, 1), [2]int{rowIdx[0][m], rowIdx[1][m]})
	if err != nil {
		return nil, err
	}
	// On the exact path no bound is written after these facets, so the slab term may read the corners' own
	// bounds (agent-docs/exact-chamfer-design.md §4.4).
	w.cornerSlab = exactFeet
	// capped is the facets the first cylinder cap replaced, kept to refuse a second cap on one of them: each cap
	// splits the held facets as they were.
	var capped []int
	for k, c := range []struct {
		f     faceLoops
		loops [][]int
		pl    plane
	}{{fA, aLoops, l.a}, {fB, bLoops, l.b}, {fG[0], gLoops[0], l.ends[0].g}, {fG[1], gLoops[1], l.ends[1].g}} {
		if i := k - 2; i >= 0 && l.ends[i].cyl != nil {
			from := len(w.removed)
			if err := l.ends[i].cyl.cap(w, fG[i], runA, runB, i, remA[i], remB[i], rowIdx[i]); err != nil {
				return nil, err
			}
			if slices.ContainsFunc(w.removed[from:], func(f int) bool { return slices.Contains(capped, f) }) {
				return nil, fmt.Errorf("%w: the two end caps split one facet of the cylinder", decaderr.ErrUnsupported)
			}
			capped = w.removed[from:len(w.removed):len(w.removed)]
			continue
		}
		if err := w.retriangulate(c.pl.n, c.loops, c.f.group); err != nil {
			return nil, err
		}
		w.removed = append(w.removed, c.f.facets...)
	}
	w.cornerSlab = false

	tag = w.lineTag(l, convex, center, baseA, baseB)
	// The strip: row after row of two vertices.
	blendGroup := len(fp.Groups)
	stripFrom := len(w.out)
	for j := range m {
		lo0, lo1 := rowIdx[0][j], rowIdx[1][j]
		hi0, hi1 := rowIdx[0][j+1], rowIdx[1][j+1]
		for _, t := range [][3]int{{lo0, lo1, hi1}, {lo0, hi1, hi0}} {
			a, b, c := w.verts[t[0]], w.verts[t[1]], w.verts[t[2]]
			centroid := a.Add(b).Add(c).Scale(1.0 / 3)
			if b.Sub(a).Cross(c.Sub(a)).Dot(tag.outward(centroid)) < 0 {
				t[1], t[2] = t[2], t[1]
			}
			w.emit(t, blendGroup)
		}
	}
	if l.onCylinder() {
		w.removedTrue, tag.trueArea = w.lineAreasCyl(l, spec, convex, center, baseA, baseB, rowIdx, gains)
	} else {
		w.removedTrue, tag.trueArea = w.lineAreas(l, spec, convex, center, baseA, baseB, rowIdx, gains)
	}

	groups := append([]facetedrecord.Group(nil), fp.Groups...)
	groups = append(groups, w.tagGroup(facetedrecord.Group{
		Origins: []provenance.Ref{{Producer: env.Ref, Role: role}},
		Source:  facetedrecord.BlendSource(env.Ref, ord),
		Planar:  !spec.fillet,
	}, tag))
	for _, f := range faces {
		groups[f.group].HasCentroid = false
		groups[f.group].Centroid = measurement.VecMeasurement{}
	}
	return w.build(ctx, env, groups, stripFrom, tag, faceIndex)
}

// endFace builds end face G_i's new loops: the corner and the removed parts of
// the two chains give way to the end curve of the blend. dirs is set by the
// straight-edge route (rewriteLineEdge), and by the plane–cylinder route
// (rewriteCylLine) at an end where its wall extends past the corner: the unit
// directions in which A's and B's chains leave the corner, tag lines or the
// end circle's tangent, with the sense the caller has shown certain. There G's
// turn at the corner is read from those directions, not from held vertices,
// and refuses when they are too near parallel to tell. On the straight-edge
// route a convex edge may end on a face reflex at the corner, which takes the
// blend's end cap, and a concave edge on one that is convex there with both
// faces trimmed, as a pocket's floor, which the fill covers. A concave edge adds
// the cap to every other end face. gains
// reports that G takes the blend's end cap, either way. Under a convex edge
// whose face A or B extends past the corner, G also takes the cap, but gains
// stays false: each caller decides that case itself, as the plane–cylinder
// route does for its extending wall. The other routes pass nil, read
// the turn from the loop's vertices beside the corner, and refuse a reflex end
// face under a convex edge; the plane–cylinder route's dirs come only with an
// extending wall, whose end face must be convex.
func (w *work) endFace(end lineEnd, g faceLoops, chainA, chainB []int, kinds [2]sideKind, remA, remB, rows []int,
	margin float64, convex bool, dirs *[2]r3.Vec) ([][]int, bool, error) {
	return w.endFaceRun(end, g, chainA, chainB, kinds, remA, remB, rows, nil, margin, convex, dirs)
}

// endFaceRun is endFace where B extends past the corner on a curved wall
// (cyl_rewrite.go): the end curve's last row is the wall's setback point in
// G's plane, and the loop runs from it along wallRun, the wall's cut in that
// plane, to the corner. wallRun lists the cut's vertices between the two, in
// order from the setback point; a planar B passes nil.
func (w *work) endFaceRun(end lineEnd, g faceLoops, chainA, chainB []int, kinds [2]sideKind, remA, remB, rows,
	wallRun []int, margin float64, convex bool, dirs *[2]r3.Vec) ([][]int, bool, error) {
	li, ok := g.loopWith(end.v)
	if !ok {
		return nil, false, fmt.Errorf("%w: an end face does not hold the edge's corner", decaderr.ErrUnsupported)
	}
	loop := g.loops[li]
	n := len(loop)
	at := indexIn(loop, end.v)
	prev, next := loop[(at+n-1)%n], loop[(at+1)%n]
	var aFirst bool
	switch {
	case next == chainA[0] && prev == chainB[0]:
		aFirst = false
	case next == chainB[0] && prev == chainA[0]:
		aFirst = true
	default:
		return nil, false, fmt.Errorf("%w: an end face's chains disagree with the faces beside the edge",
			decaderr.ErrUnsupported)
	}
	// A convex edge ends on a face that is convex at the corner (the blend
	// removes the corner from it), a concave edge on one that is reflex there
	// (the blend fills the notch), or, when a face beside the edge is reflex
	// there, on one that is convex (the blend's end cap extends it). On the
	// straight-edge route a convex edge whose two faces both trim at the
	// corner may also end on a face reflex there, as a boss's side edge ends on
	// the plate's top: the blend's end cap lies in the face's plane beside the
	// corner, and the face takes it. Nothing else of the face may come near.
	// There a concave edge whose two faces both trim at the corner may end on a
	// face convex there, as a pocket's upright edge ends on its floor: the fill
	// stands on the face, which loses the corner under it.
	extended := kinds[0] == extends || kinds[1] == extends
	var convexG bool
	if dirs != nil {
		// G's loop enters the corner along the chain whose first vertex is
		// prev and leaves along the other.
		in, out := dirs[1], dirs[0]
		if aFirst {
			in, out = dirs[0], dirs[1]
		}
		turn := cornerTurn(in, out, end.g.n)
		if turn == 0 {
			return nil, false, fmt.Errorf("%w: an end face's turn at the edge's corner is undecided",
				decaderr.ErrUnsupported)
		}
		convexG = turn > 0
	} else {
		in, out := w.verts[end.v].Sub(w.verts[prev]), w.verts[next].Sub(w.verts[end.v])
		turn := in.Cross(out).Dot(end.g.n)
		if math.Abs(turn) <= margin*in.Len() {
			return nil, false, fmt.Errorf("%w: an end face's corner does not match the edge's convexity",
				decaderr.ErrUnsupported)
		}
		convexG = turn > 0
	}
	takes := dirs != nil && convex && !extended && !convexG
	covered := dirs != nil && !convex && !extended && convexG
	if convexG != (convex || extended) && !takes && !covered {
		return nil, false, fmt.Errorf("%w: an end face's corner does not match the edge's convexity",
			decaderr.ErrUnsupported)
	}
	run := map[int]bool{end.v: true}
	for _, v := range remA {
		run[v] = true
	}
	for _, v := range remB {
		run[v] = true
	}
	outside, _, err := splice(loop, run)
	if err != nil {
		return nil, false, err
	}
	// The corner vertex stays beside the end curve when a face beside the edge
	// extends past it.
	seq := append([]int(nil), rows...)
	switch {
	case kinds[0] == extends:
		seq = append([]int{end.v}, seq...)
	case kinds[1] == extends:
		seq = append(append(seq, wallRun...), end.v)
	}
	repl := seq
	if !aFirst {
		repl = make([]int, len(seq))
		for k, v := range seq {
			repl[len(seq)-1-k] = v
		}
	}
	out2 := make([][]int, 0, len(g.loops))
	for k, lp := range g.loops {
		if k == li {
			out2 = append(out2, append(outside, repl...))
			continue
		}
		out2 = append(out2, lp)
	}
	return out2, takes || !convex && !covered, nil
}

// replaceEdge swaps the edge's run in face f's loops for the setback edge,
// dropping the removed parts of the two chains. A corner vertex stays at an
// end where the face extends past it.
func (w *work) replaceEdge(f faceLoops, run edgeRun, l line, rem [2][]int, kinds [2]sideKind, p [2]int) ([][]int, error) {
	return replaceRun(f, run, [2]int{l.ends[0].v, l.ends[1].v}, rem, kinds, []int{p[0], p[1]})
}

// replaceRun swaps the edge's run in face f's loops, from v[0] to v[1], for
// the vertices seq (listed from end 0 to end 1), dropping the removed parts of
// the two chains. A corner vertex stays at an end where the face extends past
// it.
func replaceRun(f faceLoops, run edgeRun, v [2]int, rem [2][]int, kinds [2]sideKind, seq []int) ([][]int, error) {
	set := map[int]bool{v[0]: true, v[1]: true}
	for _, x := range run.inner {
		set[x] = true
	}
	for i := range 2 {
		for _, x := range rem[i] {
			set[x] = true
		}
	}
	outside, inOrder, err := splice(f.loops[run.loop], set)
	if err != nil {
		return nil, err
	}
	repl := make([]int, 0, len(seq)+2)
	if kinds[0] == extends {
		repl = append(repl, v[0])
	}
	repl = append(repl, seq...)
	if kinds[1] == extends {
		repl = append(repl, v[1])
	}
	if indexIn(inOrder, v[0]) > indexIn(inOrder, v[1]) {
		for a, b := 0, len(repl)-1; a < b; a, b = a+1, b-1 {
			repl[a], repl[b] = repl[b], repl[a]
		}
	}
	out := make([][]int, 0, len(f.loops))
	for k, lp := range f.loops {
		if k == run.loop {
			out = append(out, append(outside, repl...))
			continue
		}
		out = append(out, lp)
	}
	return out, nil
}

// sideKind says how a face beside the edge meets an end of the edge.
type sideKind int

const (
	// trims is a face that is convex at the corner: the blend cuts the corner
	// out of it.
	trims sideKind = iota
	// extends is a face that is reflex at the corner: the blend's setback edge
	// runs on past the corner along the line the face's own boundary leaves
	// along.
	extends
)

// kindsOf is face f's kind at the two ends.
func kindsOf(kind [2][2]sideKind, f int) [2]sideKind { return [2]sideKind{kind[0][f], kind[1][f]} }

// segmentDistance is the distance between the segments ab and cd.
func segmentDistance(a, b, c, d r3.Vec) float64 {
	best := math.Min(math.Min(distToSegment(a, c, d), distToSegment(b, c, d)),
		math.Min(distToSegment(c, a, b), distToSegment(d, a, b)))
	u, v, w := b.Sub(a), d.Sub(c), a.Sub(c)
	uu, uv, vv, uw, vw := u.Dot(u), u.Dot(v), v.Dot(v), u.Dot(w), v.Dot(w)
	den := uu*vv - uv*uv
	if den <= 0 {
		return best
	}
	s := (uv*vw - vv*uw) / den
	t := (uu*vw - uv*uw) / den
	if s < 0 || s > 1 || t < 0 || t > 1 {
		return best
	}
	return math.Min(best, a.Add(u.Scale(s)).Sub(c.Add(v.Scale(t))).Len())
}

// lineTag is the exact surface of the blend face.
func (w *work) lineTag(l line, convex bool, center, baseA, baseB r3.Vec) blendTag {
	outwardPlane := l.a.n.Add(l.b.n)
	if w.spec.fillet {
		r := w.spec.r
		tag := blendTag{
			surface:  surfacegeom.Cylinder{Origin: center, Axis: l.d, Radius: units.Millimeters(r)},
			reversed: !convex,
		}
		tag.outward = func(p r3.Vec) r3.Vec {
			q := p.Sub(center)
			q = q.Sub(l.d.Scale(q.Dot(l.d)))
			if !convex {
				q = q.Scale(-1)
			}
			return q
		}
		return tag
	}
	chord, _ := baseB.Sub(baseA).Normalize()
	frame, err := r3.NewFrame(baseA, l.d, chord)
	tag := blendTag{surface: surfacegeom.Plane{Frame: frame}}
	if err == nil {
		tag.reversed = frame.N().Dot(outwardPlane) < 0
	}
	tag.outward = func(r3.Vec) r3.Vec { return outwardPlane }
	return tag
}

// polyArea is the area of the planar polygon through ps.
func polyArea(ps ...r3.Vec) float64 {
	sum := r3.Vec{}
	for i, p := range ps {
		sum = sum.Add(p.Cross(ps[(i+1)%len(ps)]))
	}
	return sum.Len() / 2
}

// lineAreas returns the exact area the blend removes from the four faces and
// the exact area of the blend face (design §5.0). gains marks each end whose
// end face gains the blend's end cap.
func (w *work) lineAreas(l line, spec blendSpec, convex bool, center, baseA, baseB r3.Vec,
	rows [2][]int, gains [2]bool) (removed, blend float64) {
	return w.lineAreasAt(l, spec, convex, center, baseA, baseB, rows, [2]bool{}, gains)
}

// lineAreasExact is lineAreas for an edge one of whose ends is a mitre joint (line_mitre.go): the end plane there is the
// mitre plane, and no notch is taken from it, because the mitre trims no end face.
func (w *work) lineAreasExact(l line, spec blendSpec, convex bool, center, baseA, baseB r3.Vec,
	rows [2][]int, mitred, gains [2]bool) (removed, blend float64) {
	m := len(rows[0]) - 1
	pt := func(i, j int) r3.Vec { return w.verts[rows[i][j]] }
	v0, v1 := l.ends[0].exact, l.ends[1].exact
	removed = polyArea(v0, v1, pt(1, 0), pt(0, 0)) + polyArea(v0, v1, pt(1, m), pt(0, m))
	for i := range 2 {
		g := l.ends[i].g
		// A convex edge takes the corner out of its end face, unless that face
		// is reflex at the corner and gains the corner as the blend's end cap; a
		// concave edge adds the notch's fill to it, unless the fill stands on it.
		corner := polyArea(l.ends[i].exact, pt(i, 0), pt(i, m))
		if spec.fillet {
			corner = spec.r * spec.r * (math.Tan(l.phi/2) - l.phi/2) / math.Abs(l.d.Dot(g.n))
		}
		if gains[i] {
			corner = -corner
		}
		if mitred[i] {
			corner = 0
		}
		removed += corner
	}
	if !spec.fillet {
		chord := baseB.Sub(baseA).Len()
		return removed, chord * (pt(1, 0).Sub(pt(0, 0)).Len() + pt(1, m).Sub(pt(0, m)).Len()) / 2
	}
	g0, g1 := l.ends[0].g, l.ends[1].g
	mu := g0.n.Scale(1 / l.d.Dot(g0.n)).Sub(g1.n.Scale(1 / l.d.Dot(g1.n)))
	length := func(x r3.Vec) float64 {
		return -g1.offset(x)/l.d.Dot(g1.n) + g0.offset(x)/l.d.Dot(g0.n)
	}
	ball := 1.0
	if convex {
		ball = -1
	}
	sum := l.a.n.Add(l.b.n).Scale(-ball)
	r := spec.r
	blend = r*length(center)*l.phi + r*r*math.Tan(l.phi/2)*mu.Dot(sum)
	return removed, blend
}
