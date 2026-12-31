package retainedblend

import (
	"cmp"
	"context"
	"errors"
	"fmt"
	"iter"
	"maps"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

// work is one rim's rewrite in progress: the vertices and facets it adds, and
// the facets of the old mesh it replaces.
type work struct {
	fp    facetedrecord.Payload
	r     rim
	spec  blendSpec
	verts []r3.Vec
	beta  []float64
	// out are the facets this rewrite emits, with their source groups.
	out    [][3]int
	outSrc []int
	// removed are the old facets the rewrite replaces.
	removed []int
	// removedTrue is the exact area of the surface the blend removes from the
	// faces it shrinks.
	removedTrue float64
	// tau is the chord tolerance of the blend's grid.
	tau float64
	// dir is +1 when the rim loop runs counter-clockwise about the plane's
	// outward normal, else -1.
	dir float64
	// cuts are the vertices a wall cut made, by the mesh edge it cut.
	cuts map[[2]int]int
	// raised is the largest bound rewriteWall gave a kept inner vertex of a
	// curved wall.
	raised float64
	// cutDelta holds, for each vertex a wall cut made, the facet bound of the
	// held facet it was cut from (noteCut).
	cutDelta map[int]float64
	// sphereWall is the sphere the wall being cut lies on (an R6 rim's wall, or the wall an R6b rewrite cuts last);
	// nil for a wall the cut plane meets square (cutOffset).
	sphereWall *sphereWall
	// cutSphere holds, for each vertex a wall cut made, the sphere that wall lies on, where a rewrite cuts two sphere
	// walls (R6b); cutOffset reads it in place of sphereWall.
	cutSphere map[int]*sphereWall
	// rowAngles, when set, are the azimuths of the strip's interior rows, which then no longer follow the angles of
	// the first ring: a rim whose two rings are both wall cuts (R6b) has no polygon ring to follow.
	rowAngles []float64
	// share is the part of tau the plane polygon's step spends on a strip
	// triangle's azimuth term, and rowTau the bound the rows between the
	// plane's and the wall's state (§6.3, Strip triangles).
	share, rowTau float64
	// faceIx numbers the held body's faces as fp.FaceOf does, for the routes
	// whose band reads an end plane's provenance (onTagPlane); nil otherwise.
	faceIx map[*topo.Face]int
	// seam holds, for a held edge along an end plane that a band cut made a
	// vertex on, those vertices; build splits every facet that keeps the edge
	// (splitSeams).
	seam map[[2]int][]int
	// seamArea bounds how far those splits change the held area (finishedMesh); every build adds it to the area bound.
	seamArea float64
	// capHeld, capTrue and capEps are the held area, the exact area and the
	// largest corner bound of the end caps an arc end on a cylinder adds to G, and
	// splitVol the volume the split of G's held facets can move (measureChange).
	capHeld, capTrue, capEps, splitVol float64
	// pieces cuts the strip w.out[stripFrom:] into its chain entries, in order; nil on the routes that do not
	// (measureChange).
	pieces []stripPiece
	// arcCharged is set for an arc with C3 ends or a charged closed chain: measureChange then adds arcCharge
	// (arc_charge.go, chain_charge.go) to the area bound instead of rimAreaCharge, and noTorus keeps the blend
	// face faceted (tagGroup).
	arcCharged, noTorus bool
	arcCharge           float64
	// planeVol is the volume the facets of every re-triangulated plane face can add over the true plane
	// (retriangulate, planeFacetVolume), and planePieces the exact pieces a displaced plane of the route moves
	// (planeAreaCharge); measureChange adds both (plane_charge.go).
	planeVol    float64
	planePieces []chargePiece
	// cornerSlab lets the slab term of every re-triangulated plane face read the corners' bounds
	// (planeFacetVolume). A route sets it only while no bound it has yet to write can change them
	// (agent-docs/exact-chamfer-design.md §4.4).
	cornerSlab bool
	// tiltArea is the area an oblique end plane's cap may hold beyond its projection onto the tag
	// (obliqueCapArea); measureChange adds it.
	tiltArea float64
	// quadArea is the error charge of the quadrature that gives the exact areas of an R6a arc
	// (bracketIntegral); measureChange adds it to both the area bound and the exact area.
	quadArea float64
	// unclear is the first clearance the held bounds refuse, and scan the contact scan of the finished mesh
	// (finishedMesh). Verification reads both (heldChecks): neither shapes the rewrite.
	unclear error
	scan    *contactScan
	// cutting is the cylinder-wall cut clipFacets is running, nil for every other cut, and clips what each facet it
	// emitted keeps for the contact scan, in emit order (contact_split.go).
	cutting *rimCut
	clips   []clip
}

type ringPt struct {
	idx int
	ang float64
}

// newWork starts a rewrite. A straight-edge rewrite has no rim and passes a
// rim that holds only the scale.
func newWork(fp facetedrecord.Payload, r rim, spec blendSpec) *work {
	w := &work{fp: fp, r: r, spec: spec, cuts: map[[2]int]int{}}
	w.verts = append([]r3.Vec(nil), fp.Verts...)
	w.beta = append([]float64(nil), fp.VertexBound...)
	size := spec.r
	if !spec.fillet {
		size = max(spec.dA, spec.dB)
	}
	w.tau = max(math.Ldexp(size, -10), 64*ulp*r.scale)
	w.share, w.rowTau = azimuthShare(spec, w.tau), w.tau
	return w
}

func (w *work) vertex(p r3.Vec, bound float64) int {
	w.verts = append(w.verts, p)
	w.beta = append(w.beta, bound)
	return len(w.verts) - 1
}

func (w *work) emit(t [3]int, src int) {
	w.out = append(w.out, t)
	w.outSrc = append(w.outSrc, src)
}

// clipFacets keeps the positive side of each held triangle and cuts crossing edges.
func (w *work) clipFacets(facets []int, g map[int]float64, group int,
	cut func(a, b int, facetBound float64) int) {
	for _, f := range facets {
		t := w.fp.Tris[f]
		facetBound := w.facetBound(t)
		var above []int
		for k, v := range t {
			if g[v] > 0 {
				above = append(above, k)
			}
		}
		switch len(above) {
		case 0:
		case 3:
			w.emit(t, group)
		case 1:
			x := above[0]
			a, b, c := t[x], t[(x+1)%3], t[(x+2)%3]
			c0, c1 := cut(a, b, facetBound), cut(c, a, facetBound)
			w.noteClip(facetBound, c0, c1)
			w.emit([3]int{a, c0, c1}, group)
		case 2:
			z := 0
			for k := range 3 {
				if g[t[k]] <= 0 {
					z = k
				}
			}
			x, y, below := t[(z+1)%3], t[(z+2)%3], t[z]
			cyz, czx := cut(y, below, facetBound), cut(below, x, facetBound)
			w.noteClip(facetBound, cyz, czx)
			w.emit([3]int{x, y, cyz}, group)
			w.noteClip(facetBound, cyz, czx)
			w.emit([3]int{x, cyz, czx}, group)
		}
	}
}

// noteClip records, for the facet emitted next, the held facet's bound and the chord a, b across it.
func (w *work) noteClip(delta float64, a, b int) {
	if w.cutting == nil {
		return
	}
	w.clips = append(w.clips, clip{len(w.out), clippedFacet{rimCut: w.cutting, delta: delta, cut: [2]int{a, b}}})
}

// groupOf returns the one source group the facets belong to.
func (w *work) groupOf(facets []int) (int, error) {
	if len(facets) == 0 {
		return 0, fmt.Errorf("%w: a rim face has no facets", decaderr.ErrUnsupported)
	}
	g := w.fp.Src[facets[0]]
	for _, f := range facets {
		if w.fp.Src[f] != g {
			return 0, fmt.Errorf("%w: a rim face mixes source groups", decaderr.ErrUnsupported)
		}
	}
	return g, nil
}

// ringCount is the number of vertices, at least 8, a circle of radius rho
// needs for its chord sagitta to stay within tol. It refuses a circle that
// needs more than maxStripColumns (columnCount); size is the blend's.
func ringCount(rho, tol, size float64) (int, error) {
	if tol >= rho {
		return 8, nil
	}
	return columnCount(2*math.Pi, 2*math.Acos(1-tol/rho), rho, size, 8)
}

// size is the blend's own size: a fillet's radius or a chamfer's larger
// distance.
func (s blendSpec) size() float64 {
	if s.fillet {
		return s.r
	}
	return max(s.dA, s.dB)
}

// clearance refuses a blend whose setback does not fit: the bounds say the
// blend consumes the face (SR4, ErrDegenerate), or cannot say it does not
// (SR5, ErrUnsupported). gap is the distance by which a held feature clears
// the removed zone, negative when it lies inside it, and margin is what the
// held bounds allow it to move.
func clearance(gap, margin float64, what string) error {
	switch {
	case gap > margin:
		return nil
	case gap < -margin:
		return fmt.Errorf("%w: the blend consumes %s", decaderr.ErrDegenerate, what)
	}
	return fmt.Errorf("%w: the held bounds cannot show that the blend leaves %s", decaderr.ErrUnsupported, what)
}

// fits refuses a blend the bounds say consumes the face, since no rewrite of
// that face exists. A feature the bounds cannot show clear is left to
// verification (agent-docs/command-api-design.md §3.1).
func (w *work) fits(gap, margin float64, what string) error {
	err := clearance(gap, margin, what)
	if err == nil || errors.Is(err, decaderr.ErrDegenerate) {
		return err
	}
	if w.unclear == nil {
		w.unclear = err
	}
	return nil
}

// heldChecks lists the checks the rewritten body rests on: the ones its source
// payload holds, then the rewrite's own.
func (w *work) heldChecks() []*topo.HeldCheck {
	checks := slices.Clone(w.fp.HeldChecks)
	// The check outlives the rewrite, so it captures these two and not w.
	unclear, scan := w.unclear, w.scan
	if unclear == nil && scan == nil {
		return checks
	}
	return append(checks, topo.NewHeldCheck(func(ctx context.Context) error {
		if unclear != nil || scan == nil {
			return unclear
		}
		return scan.run(ctx)
	}))
}

// rewritePlane replaces the plane face's facets: the rim loop gives way to a
// polygon on the plane's setback circle, at distance ta from the rim along the
// plane, and the face is triangulated again over its remaining boundary loops
// (§5 step 2, R2 and R6). A vertex no loop reaches is dropped with the old
// facets when it lies exactly on the plane g. The polygon's step keeps the
// azimuth term of a strip triangle within its share of tau on every row out
// to radius rhoHi, the largest of the blend's rows (§6.3).
func (w *work) rewritePlane(fi int, g plane, ta, rhoHi float64) ([]ringPt, int, error) {
	r := w.r
	facets := facetsOfFace(w.fp.FaceOf, fi)
	group, err := w.groupOf(facets)
	if err != nil {
		return nil, 0, err
	}
	loops, err := boundaryLoops(w.fp.Tris, facets)
	if err != nil {
		return nil, 0, err
	}
	slack := r.slack()
	rimAt := -1
	for li, loop := range loops {
		on := true
		for _, v := range loop {
			on = on && r.onRim(w.verts[v], w.beta[v])
		}
		if !on {
			continue
		}
		if rimAt >= 0 {
			return nil, 0, fmt.Errorf("%w: the plane face has two loops on the rim", decaderr.ErrUnsupported)
		}
		rimAt = li
	}
	if rimAt < 0 {
		return nil, 0, fmt.Errorf("%w: the plane face has no loop on the rim", decaderr.ErrUnsupported)
	}
	inLoop := map[int]bool{}
	for _, loop := range loops {
		for _, v := range loop {
			inLoop[v] = true
		}
	}
	for _, f := range facets {
		for _, v := range w.fp.Tris[f] {
			if !inLoop[v] && !g.holds(w.verts[v]) {
				return nil, 0, fmt.Errorf("%w: the plane face holds a vertex off its boundary", decaderr.ErrUnsupported)
			}
		}
	}

	rhoA := r.radius + r.kappa*ta
	lo, hi := min(r.radius, rhoA), max(r.radius, rhoA)
	for li, loop := range loops {
		if li == rimAt {
			continue
		}
		for k, v := range loop {
			q := loop[(k+1)%len(loop)]
			lowRho, highRho := w.segmentRadialRange(w.verts[v], w.verts[q])
			margin := max(w.beta[v], w.beta[q]) + slack + w.tau
			if highRho <= lo-margin || lowRho >= hi+margin {
				continue
			}
			// The segment's radial range meets the removed annulus. It is
			// inside it when the range reaches into the annulus past the margin.
			depth := min(highRho-lo, hi-lowRho)
			if err := w.fits(-depth, margin, "the plane face"); err != nil {
				return nil, 0, err
			}
		}
	}

	rimLoop := loops[rimAt]
	w.dir = 1
	rimPoints := make([]pt2, len(rimLoop))
	rimIdx := make([]int, len(rimLoop))
	for i, v := range rimLoop {
		rimPoints[i] = w.plane2(w.verts[v])
		rimIdx[i] = i
	}
	if signedArea2(rimPoints, rimIdx) < 0 {
		w.dir = -1
	}

	n, err := ringCount(max(r.radius, rhoA, rhoHi), w.share, w.spec.size())
	if err != nil {
		return nil, 0, err
	}
	ring := make([]ringPt, n)
	ringBound := w.tau + slack
	for k := range n {
		ang := float64(k) * 2 * math.Pi / float64(n)
		ring[k] = ringPt{idx: w.vertex(r.at(rhoA, w.dir*ang, 0), ringBound), ang: ang}
	}

	cpoly := make([]int, n)
	for k := range n {
		cpoly[k] = ring[k].idx
	}
	var kept [][]int
	for li, loop := range loops {
		if li != rimAt {
			kept = append(kept, loop)
		}
	}
	if err := w.retriangulate(r.n, append(kept, cpoly), group); err != nil {
		return nil, 0, err
	}
	w.removed = append(w.removed, facets...)
	w.removedTrue += math.Pi * math.Abs(rhoA*rhoA-r.radius*r.radius)
	return ring, group, nil
}

// plane2 is p in the rim plane's (u, w) coordinates.
func (w *work) plane2(p r3.Vec) pt2 {
	q := p.Sub(w.r.center)
	return pt2{q.Dot(w.r.u), q.Dot(w.r.w)}
}

// retriangulate emits the triangulation of the planar face with outward
// normal n over its boundary loops, which wind outward: the outer loop
// counter-clockwise seen from outside and the holes clockwise. Every loop
// vertex appears in the output. Each vertex is read in world coordinates along
// the plane frame's axes. For a plane normal to a coordinate axis that reading
// is exact, so distinct boundary vertices stay distinct however close they are;
// two neighbouring loop vertices that read one point refuse. The new facets add to the volume term of the
// plane the face's source group states (chargePlaneFace), so no route misses one.
func (w *work) retriangulate(n r3.Vec, loops [][]int, group int) error {
	u, ok := perpendicular(n)
	if !ok {
		return fmt.Errorf("%w: a face has no plane frame", decaderr.ErrUnsupported)
	}
	v := n.Cross(u)
	var global []int
	local := map[int]int{}
	var ps []pt2
	use := func(vi int) int {
		if li, ok := local[vi]; ok {
			return li
		}
		local[vi] = len(global)
		global = append(global, vi)
		q := w.verts[vi]
		ps = append(ps, pt2{q.Dot(u), q.Dot(v)})
		return local[vi]
	}
	var outer []int
	var holes [][]int
	for _, loop := range loops {
		poly := make([]int, len(loop))
		for i, vi := range loop {
			poly[i] = use(vi)
		}
		for i, a := range poly {
			if ps[a] == ps[poly[(i+1)%len(poly)]] {
				return fmt.Errorf("%w: two boundary vertices of a face read one point in its plane", decaderr.ErrUnsupported)
			}
		}
		if signedArea2(ps, poly) > 0 {
			if outer != nil {
				return fmt.Errorf("%w: a face has two outer loops", decaderr.ErrUnsupported)
			}
			outer = poly
			continue
		}
		holes = append(holes, poly)
	}
	if outer == nil {
		return fmt.Errorf("%w: a face has no outer loop", decaderr.ErrUnsupported)
	}
	tris, err := triangulateRegion(ps, outer, holes)
	if err != nil {
		return err
	}
	from := len(w.out)
	for _, t := range tris {
		w.emit([3]int{global[t[0]], global[t[1]], global[t[2]]}, group)
	}
	return w.chargePlaneFace(group, from)
}

// segmentRadialRange returns the smallest and largest distance from the rim
// axis over the segment pq.
func (w *work) segmentRadialRange(p, q r3.Vec) (float64, float64) {
	a, b := w.plane2(p), w.plane2(q)
	du, dw := b.u-a.u, b.w-a.w
	t := 0.0
	if d := du*du + dw*dw; d > 0 {
		t = math.Min(1, math.Max(0, -(a.u*du+a.w*dw)/d))
	}
	low := math.Hypot(a.u+t*du, a.w+t*dw)
	return low, math.Max(math.Hypot(a.u, a.w), math.Hypot(b.u, b.w))
}

// rewriteWall cuts the wall by the plane at depth tb below the rim's plane, on
// the wall's side, and keeps the part beyond it (§5 step 2, R2 and R6). The
// removed band is a zone of a cylinder or a sphere of radius bandRadius, whose
// exact area is 2π·bandRadius·tb either way. A cylinder's held facets have
// their vertices on the wall's boundary, so every vertex but the rim's must
// clear the band: a vertex in it is another face's corner the blend would
// meet; blendDist is nil. A sphere's facets also hold vertices inside the
// face, the tessellation of a doubly curved surface and no feature of it: with
// blendDist set, only the boundary loops' vertices must clear the band, and
// the cut removes an inner vertex with its facets or keeps it, by which side
// of the cut plane its held position lies on. A kept inner vertex within its
// bound of the cut plane may have its true point in the removed zone, which
// is no longer boundary; its bound grows to its distance from the blend face,
// blendDist, plus the rounding (§4.5). It returns the cut ring, sorted by
// angle. across is the index of the face on the other side of the rim.
func (w *work) rewriteWall(fi, across int, tb, bandRadius float64, blendDist func(r3.Vec) float64) ([]ringPt, int, error) {
	return w.rewriteWallSide(fi, across, w.r.side, tb, bandRadius, blendDist)
}

// rewriteWallSide is rewriteWall for a wall that extends to side (+1 along the rim's axis n, -1 against
// it) of the rim's plane, in place of the rim's own side: a sphere-sphere rim has two walls, one on each side of its
// radical plane (R6b).
func (w *work) rewriteWallSide(fi, across int, side, tb, bandRadius float64,
	blendDist func(r3.Vec) float64) ([]ringPt, int, error) {
	curved := blendDist != nil
	r := w.r
	facets := facetsOfFace(w.fp.FaceOf, fi)
	group, err := w.groupOf(facets)
	if err != nil {
		return nil, 0, err
	}
	slack := r.slack()
	var inLoop map[int]struct{}
	if curved {
		loops, err := boundaryLoops(w.fp.Tris, facets)
		if err != nil {
			return nil, 0, err
		}
		inLoop = map[int]struct{}{}
		for _, loop := range loops {
			for _, v := range loop {
				inLoop[v] = struct{}{}
			}
		}
	}
	rimVerts, shared := 0, w.rimVertices(across)
	g := map[int]float64{}
	for _, f := range facets {
		for _, v := range w.fp.Tris[f] {
			if _, seen := g[v]; seen {
				continue
			}
			p := w.verts[v]
			if shared[v] && r.onRim(p, w.beta[v]) {
				g[v] = rimDepth(side*r.height(p), tb, slack)
				rimVerts++
				continue
			}
			gv := side*r.height(p) - tb
			if _, onLoop := inLoop[v]; curved && !onLoop {
				g[v] = gv
				if gv > 0 && gv <= w.beta[v]+slack {
					w.beta[v] = proofbound.AbsSumUpper(max(w.beta[v], blendDist(p)), slack)
					w.raised = max(w.raised, w.beta[v])
				}
				continue
			}
			if err := w.fits(gv, w.beta[v]+slack+w.tau, "the wall"); err != nil {
				return nil, 0, err
			}
			g[v] = gv
		}
	}
	if rimVerts == 0 {
		return nil, 0, fmt.Errorf("%w: the wall has no vertex on the rim", decaderr.ErrUnsupported)
	}

	type key struct{ a, b int }
	cuts := map[key]int{}
	cut := func(a, b int, facetBound float64) int {
		k := key{min(a, b), max(a, b)}
		if c, ok := cuts[k]; ok {
			return c
		}
		t := g[a] / (g[a] - g[b])
		p := w.verts[a].Add(w.verts[b].Sub(w.verts[a]).Scale(t))
		c := w.vertex(p, facetBound+slack+w.tau)
		w.noteCut(c, facetBound)
		cuts[k] = c
		return c
	}
	if !curved {
		w.cutting = &rimCut{down: r.n.Scale(side), reach: w.removedBound(facets, g), from: r.center}
	}
	w.clipFacets(facets, g, group, cut)
	if w.cutting != nil {
		w.cutting.deep = w.removedDepth(g, maps.Values(cuts), func(p r3.Vec) float64 { return side * r.height(p) })
	}
	w.cutting = nil
	w.removed = append(w.removed, facets...)
	w.removedTrue += 2 * math.Pi * bandRadius * tb

	ring := make([]ringPt, 0, len(cuts))
	seen := map[int]bool{}
	for _, c := range cuts {
		if seen[c] {
			continue
		}
		seen[c] = true
		ring = append(ring, ringPt{idx: c, ang: w.angleOf(w.verts[c])})
	}
	w.sortRing(ring)
	if len(ring) < 3 {
		return nil, 0, fmt.Errorf("%w: the wall's cut leaves fewer than three vertices", decaderr.ErrUnsupported)
	}
	for i, p := range ring {
		next := ring[(i+1)%len(ring)].ang
		if i == len(ring)-1 {
			next += 2 * math.Pi
		}
		if next-p.ang >= math.Pi {
			return nil, 0, fmt.Errorf("%w: the wall's cut does not go round the axis", decaderr.ErrUnsupported)
		}
	}
	return ring, group, nil
}

// removedBound is the largest facet bound of the facets a cut by g removes all or part of.
func (w *work) removedBound(facets []int, g map[int]float64) float64 {
	bound := 0.0
	for _, f := range facets {
		t := w.fp.Tris[f]
		if slices.ContainsFunc(t[:], func(v int) bool { return !(g[v] > 0) }) {
			bound = max(bound, w.facetBound(t))
		}
	}
	return bound
}

// removedDepth is the largest held depth of a vertex the cut g removes and of a vertex it made. Every point it removes
// lies in the hull of those vertices, so none lies deeper.
func (w *work) removedDepth(g map[int]float64, cuts iter.Seq[int], depth func(r3.Vec) float64) float64 {
	deep := 0.0
	for v, gv := range g {
		if !(gv > 0) {
			deep = max(deep, depth(w.verts[v]))
		}
	}
	for v := range cuts {
		deep = max(deep, depth(w.verts[v]))
	}
	return deep
}

// sortRing orders a wall's cut ring by angle in the rim's own sense. Two
// vertices whose float angles agree are ordered by their exact turn about the
// rim centre, read along the rim frame's axes, and then by index, so the order
// never depends on how the ring was collected.
func (w *work) sortRing(ring []ringPt) {
	proj := func(p r3.Vec) pt2 { return pt2{p.Dot(w.r.u), p.Dot(w.r.w)} }
	c := proj(w.r.center)
	slices.SortFunc(ring, func(a, b ringPt) int {
		if x := cmp.Compare(a.ang, b.ang); x != 0 {
			return x
		}
		if o := orient(c, proj(w.verts[a.idx]), proj(w.verts[b.idx])); o != 0 {
			if float64(o)*w.dir > 0 {
				return -1
			}
			return 1
		}
		return cmp.Compare(a.idx, b.idx)
	})
}

// angleOf is the angle of p about the axis, measured in the rim loop's own
// sense from r.u, in [0, 2π).
func (w *work) angleOf(p r3.Vec) float64 {
	a := math.Mod(w.dir*w.r.angle(p), 2*math.Pi)
	if a < 0 {
		a += 2 * math.Pi
	}
	return a
}

// blendTag is the exact surface of the blend face and its orientation.
type blendTag struct {
	torusCarrier *topo.FilletCarrier
	surface      surfacegeom.Surface
	reversed     bool
	// outward returns the outward normal of the blend at p.
	outward func(p r3.Vec) r3.Vec
	// rows are the intermediate rows of the grid, from the plane ring toward
	// the wall ring; each maps an azimuth to a point.
	rows []func(phi float64) r3.Vec
	// trueArea is the exact area of the blend face.
	trueArea float64
	// rhoHi is the largest distance of a row from the axis, and lastSag the
	// profile's sagitta over the gap between the last row and the wall's cut
	// (§6.3, the band).
	rhoHi, lastSag float64
}

// tagGroup completes g, the group of a blend face, with the tag's surface. The
// blend is built from planes that may lie off their tags by up to charge
// (planeCharge), so its own surface may lie that far off the tag too. A plane
// states that as its AxialDelta, and a cylinder states a departed tag. Any other
// curved blend surface is not published as a retained tag with a charge: the face
// stays faceted. With no charge the tag is published exactly as built.
func (w *work) tagGroup(g facetedrecord.Group, tag blendTag) facetedrecord.Group {
	return w.tagGroupCharged(g, tag, w.r.charge)
}

// tagGroupCharged is tagGroup for a blend whose own plane and wall state charge.
func (w *work) tagGroupCharged(g facetedrecord.Group, tag blendTag, charge float64) facetedrecord.Group {
	if w.noTorus {
		return g
	}
	if charge == 0 {
		g.Surface, g.Retained, g.Reversed = tag.surface, true, tag.reversed
		g.FilletCarrier = tag.torusCarrier
		return g
	}
	switch tag.surface.(type) {
	case surfacegeom.Plane:
	case surfacegeom.Cylinder:
		// The true round is this one moved and turned by at most the charge, so the tag states a departure, as
		// departedTag's does.
		if term, ok := facetedrecord.HeldNormalTerm(tag.surface, proofbound.ProductUpper(2, charge), 0); ok {
			g.Surface, g.Retained, g.Reversed, g.NormalBound = tag.surface, true, tag.reversed, term
		}
		return g
	default:
		return g
	}
	g.Surface, g.Retained, g.Reversed = tag.surface, true, tag.reversed
	g.AxialDelta, g.HasAxialDelta = charge, true
	return g
}

// departedTag publishes a closed rim's cone or torus that tagGroup left untagged because the rim's
// plane or wall states a displacement. The true surface is the tag moved by at most the rim's charge,
// with radii that differ by at most that, so g states the normal's departure as a placed tag does
// (NormalBound, topo.Face.TagDeparture), and every reader of positions refuses it as such. The term is
// chargedWallTerm's: HeldNormalTerm at twice the charge. A term of 1 or more leaves the face faceted.
func (w *work) departedTag(g facetedrecord.Group, tag blendTag) facetedrecord.Group {
	if g.Retained || w.noTorus || !(w.r.charge > 0) {
		return g
	}
	if w.r.wallFace == nil {
		return g
	}
	if _, cyl := w.r.wallFace.Surface.(surfacegeom.Cylinder); !cyl {
		return g // a sphere's rim charges by its own rule
	}
	rhoLower := math.Nextafter(min(w.r.radius, w.r.radius+w.r.kappa*w.spec.planeSetback())-w.r.slack(), 0)
	term, ok := facetedrecord.HeldNormalTerm(tag.surface, proofbound.ProductUpper(2, w.r.charge), rhoLower)
	if !ok {
		return g
	}
	g.Surface, g.Retained, g.Reversed, g.NormalBound = tag.surface, true, tag.reversed, term
	return g
}

func (w *work) tag() blendTag {
	if w.spec.fillet {
		return w.torusTag()
	}
	return w.coneTag()
}

func (w *work) torusTag() blendTag {
	r, rr := w.r, w.spec.r
	rhoC := r.radius + r.kappa*rr
	zetaC := r.side * rr
	torus := surfacegeom.Torus{Center: r.center.Add(r.n.Scale(zetaC)), Axis: r.n, Major: units.Millimeters(rhoC), Minor: units.Millimeters(rr)}
	tag := blendTag{surface: torus, torusCarrier: roundedRimTorus(r, rr, torus),
		reversed: !r.convex,
		trueArea: math.Pi*math.Pi*rr*rhoC - 2*math.Pi*r.kappa*rr*rr,
	}
	tag.outward = func(p r3.Vec) r3.Vec {
		d := p.Sub(r.at(rhoC, r.angle(p), zetaC))
		if !r.convex {
			d = d.Scale(-1)
		}
		return d
	}
	step := rowStep(profileShare(w.tau), rr, 1)
	m := max(2, int(math.Ceil(math.Pi/2/step)))
	tag.rhoHi = max(r.radius, rhoC)
	tag.lastSag = filletSag(w.spec, math.Pi/2/float64(m))
	for j := 1; j < m; j++ {
		alpha := float64(j) * math.Pi / 2 / float64(m)
		tag.rows = append(tag.rows, func(phi float64) r3.Vec {
			return r.at(rhoC-r.kappa*rr*math.Sin(alpha), phi, r.side*rr*(1-math.Cos(alpha)))
		})
	}
	return tag
}

func (w *work) coneTag() blendTag {
	r := w.r
	rho1 := r.radius + r.kappa*w.spec.dA
	zeta2 := r.side * w.spec.dB
	dRho := rho1 - r.radius
	half := math.Atan(math.Abs(dRho) / w.spec.dB)
	cone := surfacegeom.Cone{HalfAngle: units.Radians(half)}
	if rho1 > r.radius {
		cone.Origin, cone.Axis, cone.Radius = r.center.Add(r.n.Scale(zeta2)), r.n.Scale(-r.side), units.Millimeters(r.radius)
	} else {
		cone.Origin, cone.Axis, cone.Radius = r.center, r.n.Scale(r.side), units.Millimeters(rho1)
	}
	// The blend's outward normal leans toward the bisector of the plane's and
	// the wall's outward normals, in the meridian plane.
	chordRho, chordZeta := r.radius-rho1, zeta2
	normRho, normZeta := -chordZeta, chordRho
	nBRho := 1.0
	if r.matOutside {
		nBRho = -1
	}
	if normRho*nBRho+normZeta < 0 {
		normRho, normZeta = -normRho, -normZeta
	}
	outward := func(p r3.Vec) r3.Vec {
		radial := p.Sub(r.center)
		radial = radial.Sub(r.n.Scale(radial.Dot(r.n)))
		unit, ok := radial.Normalize()
		if !ok {
			unit = r.u
		}
		return unit.Scale(normRho).Add(r.n.Scale(normZeta))
	}
	sample := outward(r.at(r.radius, 0, 0))
	natural := r.u.Scale(math.Cos(half)).Sub(cone.Axis.Scale(math.Sin(half)))
	length := math.Hypot(dRho, w.spec.dB)
	return blendTag{
		surface:  cone,
		reversed: sample.Dot(natural) < 0,
		outward:  outward,
		trueArea: math.Pi * (math.Abs(rho1) + r.radius) * length,
		rhoHi:    max(r.radius, rho1),
	}
}

// strip builds the blend face's grid between the plane ring and the wall ring
// and emits it under group.
func (w *work) strip(tag blendTag, ringA, ringB []ringPt, group int) {
	rowBound := w.rowTau + w.r.slack()
	from := len(w.out)
	rows := [][]ringPt{ringA}
	for _, at := range tag.rows {
		if w.rowAngles != nil {
			row := make([]ringPt, len(w.rowAngles))
			for k, a := range w.rowAngles {
				row[k] = ringPt{idx: w.vertex(at(w.dir*a), rowBound), ang: a}
			}
			rows = append(rows, row)
			continue
		}
		row := make([]ringPt, len(ringA))
		for k, p := range ringA {
			row[k] = ringPt{idx: w.vertex(at(w.dir*p.ang), rowBound), ang: p.ang}
		}
		rows = append(rows, row)
	}
	rows = append(rows, ringB)
	for i := 0; i+1 < len(rows); i++ {
		band := zipper(rows[i], rows[i+1])
		// The zipper winds every triangle of a band the same way, so the band is oriented once, by the net of its
		// facets' alignment with the outward direction. A facet's own sign cannot decide it: a sliver at the ring's
		// seam, whose two ring points differ by rounding, has a sign that is noise and would be wound against its
		// neighbours, leaving the held boundary open.
		flip := w.bandAgainstOutward(tag, band)
		for _, t := range band {
			if flip {
				t[1], t[2] = t[2], t[1]
			}
			w.emit(t, group)
		}
	}
	w.chargeBand(from, bandAxis{o: w.r.center, n: w.r.n, ok: true}, tag.rhoHi, tag.lastSag, w.r.slack())
}

// bandAgainstOutward reports whether the band's facets, summed, wind against tag.outward.
func (w *work) bandAgainstOutward(tag blendTag, band [][3]int) bool {
	net := 0.0
	for _, t := range band {
		a, b, c := w.verts[t[0]], w.verts[t[1]], w.verts[t[2]]
		centroid := a.Add(b).Add(c).Scale(1.0 / 3)
		net += b.Sub(a).Cross(c.Sub(a)).Dot(tag.outward(centroid))
	}
	return net < 0
}

// zipper joins two closed rings, each sorted by angle, into a band of
// triangles by advancing whichever ring's next vertex has the smaller angle.
func zipper(a, b []ringPt) [][3]int {
	na, nb := len(a), len(b)
	angA := func(k int) float64 { return a[k%na].ang + 2*math.Pi*float64(k/na) }
	angB := func(k int) float64 { return b[k%nb].ang + 2*math.Pi*float64(k/nb) }
	j0 := 0
	for j0 < nb && angB(j0) < angA(0) {
		j0++
	}
	var out [][3]int
	i, j := 0, j0
	for i < na || j < j0+nb {
		if i < na && (j >= j0+nb || angA(i+1) <= angB(j+1)) {
			out = append(out, [3]int{a[i%na].idx, a[(i+1)%na].idx, b[j%nb].idx})
			i++
			continue
		}
		out = append(out, [3]int{a[i%na].idx, b[(j+1)%nb].idx, b[j%nb].idx})
		j++
	}
	return out
}
