package meshbool

import (
	"cmp"
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"

	"github.com/lestrrat-3d/decad/internal/proofbound"

	"github.com/lestrrat-3d/r3"
)

// This file subdivides one facet along its exact contact segments
// (agent-docs/evaluator-design.md §9). The segments assemble into chains — the
// intersection curve's trace across the facet — every chain endpoint lies on
// the facet's own boundary (an interior endpoint would mean the curve stops
// mid-surface, impossible between closed solids), and a closed chain (the
// other solid punching through the facet's interior) is first opened by a
// split line chosen to pass through no existing vertex. The facet is then
// split polygon-by-polygon along the chains, each resulting region is exactly
// one side of the other solid, and exact ear clipping triangulates it. All of
// it is rational arithmetic on a 2D projection of the facet's own plane —
// nothing is ever snapped or welded by distance.

// Xseg is one exact contact segment assigned to a facet, with the partner
// facet whose plane it lies in, and whether each endpoint lies on THIS
// facet's own boundary.
type Xseg struct {
	A, B             proof.Xpt
	AOnEdge, BOnEdge bool
	Partner          [3]r3.Vec
	// viaParity marks a contact whose region classification may NOT be read
	// off the partner facet's plane: the segment runs along an EDGE of the
	// other operand, whose boundary there is the DIHEDRAL between two facets,
	// and one plane of a dihedral decides nothing (a reflex hinge reverses the
	// reading). Such a region falls back to exact parity, which is global and
	// cannot be fooled by a local plane.
	ViaParity bool
}

// CutRegion is one classified-to-be region of a subdivided facet: its exact
// triangles, and its classification anchor — the partner facet whose plane
// the region's bounding chain lies in, with a probe strictly inside the
// region triangle adjacent to that chain. A region no chain bounds (a corner
// piece an artificial split line severed) carries no anchor and is
// classified by parity instead.
type CutRegion struct {
	Tris      [][3]proof.Xpt
	Partner   [3]r3.Vec
	HasAnchor bool
	// side is the side of the partner's plane the probe lies on where floats
	// decided it (anchorSide), or 0. It and anchorTri take no room of their own
	// beside HasAnchor: the replay path charges its memory by this size.
	side int8
	// far is set for a piece cut off by a stop line (cutStop): it lies outside
	// the other operand's box, so it is outside the other operand.
	far bool
	// anchorTri is the index in Tris of the triangle whose centroid the probe is
	// when Probe is unset; probe reads either.
	anchorTri int32
	Probe     proof.Xpt
}

// probe is the region's exact probe point.
func (r *CutRegion) probe() proof.Xpt {
	if r.Probe.W == nil {
		t := r.Tris[r.anchorTri]
		return XCentroid(t[0], t[1], t[2])
	}
	return r.Probe
}

// probeSide is the side of the partner facet's plane the exact probe lies on.
func (r *CutRegion) probeSide() int {
	if r.side != 0 {
		return int(r.side)
	}
	return proof.OrientSignMixed(r.Partner[0], r.Partner[1], r.Partner[2], r.probe())
}

// anchorSide is the side of the partner facet's plane the exact centroid of a
// region's anchor triangle lies on, or 0 where floats leave it open. near is
// the triangle's corners rounded to the nearest floats. Two corners of the
// triangle lie on that plane, so the centroid lies a third of the last corner's
// distance from it. That is far for all but slivers, and a float centroid with
// a proven reach then decides the side.
func anchorSide(partner, near [3]r3.Vec) int8 {
	at, reach := centroidNear(near)
	sign, _ := proof.OrientSignNear(partner[0], partner[1], partner[2], at, reach)
	return int8(sign)
}

// centroidNear is a float point and a bound on how far each coordinate of the
// triangle's exact centroid lies from it, given the triangle's corners rounded
// to the nearest floats. With m the largest coordinate of those and u = 2^-53, a corner's rounding moves a coordinate by at
// most u·m, two additions add at most 2u·m and 3u·m (and a little), and the
// division by three leaves under a third of that sum plus its own u·m: less
// than 4u·m in all. 2^-1000 covers every rounding below the normal range.
func centroidNear(t [3]r3.Vec) (r3.Vec, float64) {
	a, b, c := t[0], t[1], t[2]
	m := 0.0
	for _, v := range [3]r3.Vec{a, b, c} {
		m = max(m, math.Abs(v.X), math.Abs(v.Y), math.Abs(v.Z))
	}
	return r3.Vec{X: (a.X + b.X + c.X) / 3, Y: (a.Y + b.Y + c.Y) / 3, Z: (a.Z + b.Z + c.Z) / 3}, m*0x1p-50 + 0x1p-1000
}

// CutVert is one subdivision vertex: its exact 2D projection, its exact 3D
// point, and whether it lies on a region boundary (the facet's own edges or
// a split line) — the points chains break at.
type CutVert struct {
	P2       Xp2
	P3       proof.Xpt
	Boundary bool
}

// CutEdge is one chain edge between two subdivision vertices.
type CutEdge struct {
	A, B    int
	Partner [3]r3.Vec
	// viaParity carries Xseg.viaParity: this chain edge anchors no region.
	ViaParity bool
}

// ChainAnchor is what a chain edge offers a region for classification: the
// partner facet whose plane side is the answer — unless viaParity, in which
// case the edge anchors nothing and the region falls back to exact parity.
type ChainAnchor struct {
	Partner   [3]r3.Vec
	ViaParity bool
}

// TriCutter is the working state of one facet's subdivision. The zero value
// has no vertices; Work must be set before any method that steps it.
type TriCutter struct {
	Verts       []CutVert
	Edges       []CutEdge
	Swap        bool // projection coordinate swap that keeps the facet CCW
	U, V        int  // projection axes
	Work        *proofbound.WorkBudget
	projections *cutProjectionScratch
	// stop holds the facet's stop lines, or nil.
	stop *cutStop
	// fourth is the last corner of a strip cut as one polygon (cutStrip), or
	// nil for a triangle.
	fourth       *proof.Xpt
	index        cutVertIndex
	raw          cutRawIndex
	seen         map[[2]int]struct{}
	anchors      map[[2]int]ChainAnchor
	regionPoints []Xp2
	nears        []vertNear // per vertex, filled by vertNear
}

// vertNear is a vertex's exact point rounded to the nearest floats, once set.
type vertNear struct {
	at  r3.Vec
	set bool
}

func (tc *TriCutter) Proj(p proof.Xpt) Xp2 {
	u, v := tc.U, tc.V
	if tc.Swap {
		u, v = v, u
	}
	return tc.project(p, u, v)
}

func (tc *TriCutter) project(p proof.Xpt, u, v int) Xp2 {
	if tc.projections == nil {
		return NewXP2FromXpt(p, u, v)
	}
	if p.W.Sign() > 0 {
		return newDeferredXP2(XIntCoordOf(p, u), XIntCoordOf(p, v), p.W, tc.projections.rat(), tc.projections.rat())
	}
	return newXP2FromXptInto(p, u, v, tc.projections.rat(), tc.projections.rat())
}

// AddVert interns a vertex by its exact 2D identity (cutVertIndex); boundary
// is sticky.
func (tc *TriCutter) AddVert(p2 Xp2, p3 proof.Xpt, boundary bool) int {
	h := cutProjectionHash(p2, tc.index.floatKeys)
	if i, ok := tc.index.lookup(tc.Verts, h, p2); ok {
		if boundary {
			tc.Verts[i].Boundary = true
		}
		return i
	}
	tc.index.addForPoint(h, len(tc.Verts), p2)
	tc.Verts = append(tc.Verts, CutVert{P2: p2, P3: p3, Boundary: boundary})
	return len(tc.Verts) - 1
}

// CutTriangle subdivides the facet along its contact segments and returns
// the classified regions.
func CutTriangle(ctx context.Context, xtri [3]proof.Xpt, normal proof.Xpt, segs []Xseg) ([]CutRegion, error) {
	return cutTriangle(ctx, xtri, normal, segs, nil)
}

func cutTriangle(ctx context.Context, xtri [3]proof.Xpt, normal proof.Xpt, segs []Xseg, projections *cutProjectionScratch) ([]CutRegion, error) {
	return cutTriangleStops(ctx, xtri, normal, segs, projections, nil)
}

// cutTriangleStops is cutTriangle that first splits the facet at its stop
// lines; stop may be nil.
func cutTriangleStops(ctx context.Context, xtri [3]proof.Xpt, normal proof.Xpt, segs []Xseg, projections *cutProjectionScratch, stop *cutStop) ([]CutRegion, error) {
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	tc := newTriCutter(ctx, projections)
	tc.stop = stop
	return tc.cut(ctx, xtri, normal, segs)
}

// cut is cutTriangle's work on a fresh cutter, every step charged to tc.Work.
func (tc *TriCutter) cut(ctx context.Context, xtri [3]proof.Xpt, normal proof.Xpt, segs []Xseg) ([]CutRegion, error) {
	tc.U, tc.V = ProjAxes(normal)
	cornerIdx, err := tc.internFacet(xtri, segs)
	if err != nil {
		return nil, err
	}
	facet := cornerIdx[:]
	if tc.fourth != nil {
		if len(tc.Edges) == 0 {
			return nil, nil
		}
		facet = append(facet, tc.AddVert(tc.Proj(*tc.fourth), *tc.fourth, true))
	}
	if len(tc.Edges) == 0 {
		// Every contact collapsed to a point: the facet is whole, classified
		// by parity.
		probe := XCentroid(xtri[0], xtri[1], xtri[2])
		return []CutRegion{{Tris: [][3]proof.Xpt{xtri}, Probe: probe}}, nil
	}

	if err := tc.refuseCrossingEdges(); err != nil {
		return nil, err
	}

	// Open every closed chain with split lines, then split the facet into
	// convex pieces along those same lines.
	lines, chains, err := tc.OpenLoops()
	if err != nil {
		return nil, err
	}
	pieces, far, err := tc.splitAtStops(facet)
	if err != nil {
		return nil, err
	}
	for _, c := range lines {
		if err := tc.Work.Step(); err != nil {
			return nil, err
		}
		var next [][]int
		var nextFar []bool
		for pi, piece := range pieces {
			left, right, err := tc.SplitConvexByU(piece, c)
			if err != nil {
				return nil, err
			}
			if left != nil {
				next, nextFar = append(next, left), append(nextFar, far[pi])
			}
			if right != nil {
				next, nextFar = append(next, right), append(nextFar, far[pi])
			}
		}
		pieces, far = next, nextFar
	}

	// Assign each chain to the piece containing it, then split the pieces
	// along their chains into the final region polygons. The vertex table is
	// final from here on (nothing below adds a vertex or changes a boundary
	// flag), so each chain carries the probe found here into SplitByChains.
	byPiece := make([][]ChainPath, len(pieces))
	var piecePoints [16]Xp2
	for _, ch := range chains {
		if err := tc.Work.Step(); err != nil {
			return nil, err
		}
		probe, steps, err := tc.chainProbe(ch)
		if err != nil {
			return nil, err
		}
		ch.probe, ch.probeSteps, ch.hasProbe = probe, steps, true
		placed := false
		for pi, piece := range pieces {
			pts, err := tc.polyPointsInto(piece, piecePoints[:])
			if err != nil {
				return nil, err
			}
			inside, onBoundary, err := PointInPoly2(tc.Work, pts, probe)
			if err != nil {
				return nil, err
			}
			if onBoundary {
				return nil, fmt.Errorf(`%w: a contact chain lies on a subdivision boundary`, decaderr.ErrBooleanFailed)
			}
			if inside {
				byPiece[pi] = append(byPiece[pi], ch)
				placed = true
				break
			}
		}
		if !placed {
			return nil, fmt.Errorf(`%w: a contact chain escaped every subdivision piece`, decaderr.ErrBooleanFailed)
		}
	}

	chainEdges := tc.anchors
	for _, e := range tc.Edges {
		if err := tc.Work.Step(); err != nil {
			return nil, err
		}
		chainEdges[[2]int{min(e.A, e.B), max(e.A, e.B)}] = ChainAnchor{Partner: e.Partner, ViaParity: e.ViaParity}
	}

	var regions []CutRegion
	for pi, piece := range pieces {
		if err := tc.Work.Step(); err != nil {
			return nil, err
		}
		polys, err := tc.SplitByChains(piece, byPiece[pi])
		if err != nil {
			return nil, err
		}
		for _, poly := range polys {
			if err := tc.Work.Step(); err != nil {
				return nil, err
			}
			reg, err := tc.RegionOf(poly, chainEdges)
			if err != nil {
				return nil, err
			}
			reg.far = far[pi] && len(byPiece[pi]) == 0
			regions = append(regions, reg)
		}
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	return regions, nil
}

// internFacet interns the facet's corners and its contact segments, the
// latter as chain edges, and returns the corners' vertex indices. It sets
// Swap, so the projected facet is counter-clockwise and polygon areas and ear
// clipping read the facet's own orientation. tc.U and tc.V must be set.
//
// Each corner is projected once. Projecting on the swapped axes builds the
// same rationals, floats and homogeneous integers with the U and V fields
// exchanged, which is what xp2Swapped does to the orientation projection.
// Segment endpoints intern through addPoint.
func (tc *TriCutter) internFacet(xtri [3]proof.Xpt, segs []Xseg) ([3]int, error) {
	var corners [3]Xp2
	for i, p := range xtri {
		corners[i] = tc.project(p, tc.U, tc.V)
	}
	if Cross2xSign(corners[0], corners[1], corners[2]) < 0 {
		tc.Swap = true
		for i := range corners {
			corners[i] = xp2Swapped(corners[i])
		}
	}
	var cornerIdx [3]int
	for i, p := range xtri {
		if err := tc.Work.Step(); err != nil {
			return cornerIdx, err
		}
		c := corners[i]
		cornerIdx[i] = tc.AddVert(c, p, true)
		tc.raw.add(rawHash(c.Hu, c.Hv, c.Hw), c.Hu, c.Hv, c.Hw, cornerIdx[i])
	}

	seen := tc.seen
	if seen == nil {
		seen = map[[2]int]struct{}{}
		tc.seen = seen
	}
	for _, s := range segs {
		if err := tc.Work.Step(); err != nil {
			return cornerIdx, err
		}
		ia := tc.addPoint(s.A, s.AOnEdge)
		ib := tc.addPoint(s.B, s.BOnEdge)
		if ia == ib {
			continue
		}
		k := [2]int{min(ia, ib), max(ia, ib)}
		if _, ok := seen[k]; ok {
			continue
		}
		seen[k] = struct{}{}
		tc.Edges = append(tc.Edges, CutEdge{A: ia, B: ib, Partner: s.Partner, ViaParity: s.ViaParity})
	}
	return cornerIdx, nil
}

// xp2Swapped exchanges a projection's U and V fields.
func xp2Swapped(p Xp2) Xp2 {
	p.U, p.V = p.V, p.U
	p.Fu, p.Fv = p.Fv, p.Fu
	p.Hu, p.Hv = p.Hv, p.Hu
	return p
}

// ChainPath is one open chain: an ordered vertex walk whose endpoints lie on
// region boundaries.
type ChainPath struct {
	Verts []int
	// probe is ChainProbe's answer for this chain and probeSteps the number
	// of budget steps it took, recorded by cutTriangle once the vertex table
	// is final, when hasProbe is set. ChainProbe reads only that table, so
	// the recorded answer is the one a new call would return.
	probe      Xp2
	probeSteps int
	hasProbe   bool
}

// ChainProbe is an exact point strictly inside the chain's carrier piece:
// an interior chain vertex when one exists, else the midpoint of the first
// edge.
func (tc *TriCutter) ChainProbe(ch ChainPath) (Xp2, error) {
	p, _, err := tc.chainProbe(ch)
	return p, err
}

// chainProbe is ChainProbe, also returning the number of budget steps it
// took.
func (tc *TriCutter) chainProbe(ch ChainPath) (Xp2, int, error) {
	steps := 0
	for _, vi := range ch.Verts[1 : len(ch.Verts)-1] {
		if err := tc.Work.Step(); err != nil {
			return Xp2{}, steps, err
		}
		steps++
		if !tc.Verts[vi].Boundary {
			return tc.Verts[vi].P2, steps, nil
		}
	}
	a, b := tc.Verts[ch.Verts[0]].P2, tc.Verts[ch.Verts[1]].P2
	if a.deferredRats && b.deferredRats {
		return deferredMidpointXP2(a, b), steps, nil
	}
	materializeXP2(a)
	materializeXP2(b)
	half := big.NewRat(1, 2)
	return NewXP2(
		proof.MulRat(new(big.Rat), half, proof.AddRat(new(big.Rat), a.U, b.U)),
		proof.MulRat(new(big.Rat), half, proof.AddRat(new(big.Rat), a.V, b.V)),
	), steps, nil
}

// recordedChainProbe is ChainProbe for a chain cutTriangle has recorded a
// probe for: it takes the same budget steps and returns the recorded point.
// The point is shared between calls; its readers never mutate it (Xp2). A
// chain without a record takes ChainProbe.
func (tc *TriCutter) recordedChainProbe(ch ChainPath) (Xp2, error) {
	if !ch.hasProbe {
		return tc.ChainProbe(ch)
	}
	for range ch.probeSteps {
		if err := tc.Work.Step(); err != nil {
			return Xp2{}, err
		}
	}
	return ch.probe, nil
}

func (tc *TriCutter) PolyPoints(poly []int) ([]Xp2, error) {
	return tc.polyPointsInto(poly, nil)
}

// polyPointsInto borrows out only until its caller finishes reading the projections.
func (tc *TriCutter) polyPointsInto(poly []int, out []Xp2) ([]Xp2, error) {
	if out == nil || cap(out) < len(poly) {
		out = make([]Xp2, len(poly))
	} else {
		out = out[:len(poly):len(poly)]
	}
	for i, vi := range poly {
		if err := tc.Work.Step(); err != nil {
			return nil, err
		}
		out[i] = tc.Verts[vi].P2
	}
	return out, nil
}

// OpenLoops builds the chain decomposition, and while any chain is a closed
// loop, adds a vertical split line through the loop — through no existing
// vertex, so every crossing is transversal — splitting the chain edges it
// crosses. It returns the split lines and the final all-open chains.
func (tc *TriCutter) OpenLoops() ([]*big.Rat, []ChainPath, error) {
	var lines []*big.Rat
	guard := len(tc.Edges) + 8
	for iter := 0; ; iter++ {
		if err := tc.Work.Step(); err != nil {
			return nil, nil, err
		}
		if iter > guard {
			return nil, nil, fmt.Errorf(`%w: loop opening did not converge`, decaderr.ErrBooleanFailed)
		}
		chains, loops, err := tc.BuildChains()
		if err != nil {
			return nil, nil, err
		}
		if len(loops) == 0 {
			return lines, chains, nil
		}
		c, err := tc.ChooseSplitU(loops[0])
		if err != nil {
			return nil, nil, err
		}
		if err := tc.SplitEdgesAtU(c); err != nil {
			return nil, nil, err
		}
		lines = append(lines, c)
	}
}

// BuildChains walks the contact edges into maximal chains, breaking at
// boundary vertices; a walk that returns to its start through interior
// vertices only is a closed loop. A branching interior vertex means the
// intersection curves cross on this facet — a contact the predicates refuse —
// except at a rim junction (rimJunctions), where the partner's coplanar rim
// becomes one through chain and the crossing chain a spur ending on it
// (agent-docs/coplanar-contact-design.md §3.6).
func (tc *TriCutter) BuildChains() ([]ChainPath, []ChainPath, error) {
	junction, err := tc.rimJunctions()
	if err != nil {
		return nil, nil, err
	}
	chains, loops, err := tc.buildChainsRaw(junction)
	if err != nil || len(junction) == 0 {
		return chains, loops, err
	}
	return tc.joinAtJunctions(junction, chains, loops)
}

// rimJunctions returns the interior vertices with exactly three chain edges: two coplanar (ViaParity) edges of one
// partner facet, its rim turning at the vertex, and one crossing edge. Each maps to the index of its crossing edge.
func (tc *TriCutter) rimJunctions() (map[int]int, error) {
	at := map[int][]int{}
	for ei, e := range tc.Edges {
		if err := tc.Work.Step(); err != nil {
			return nil, err
		}
		if !tc.Verts[e.A].Boundary {
			at[e.A] = append(at[e.A], ei)
		}
		if !tc.Verts[e.B].Boundary {
			at[e.B] = append(at[e.B], ei)
		}
	}
	var out map[int]int
	for v, list := range at {
		if len(list) != 3 {
			continue
		}
		var rim []int
		cross := -1
		for _, ei := range list {
			if tc.Edges[ei].ViaParity {
				rim = append(rim, ei)
			} else {
				cross = ei
			}
		}
		if len(rim) != 2 || cross < 0 || tc.Edges[rim[0]].Partner != tc.Edges[rim[1]].Partner {
			continue
		}
		if out == nil {
			out = map[int]int{}
		}
		out[v] = cross
	}
	return out, nil
}

// joinAtJunctions joins the two rim chains at each junction into one through chain and keeps the crossing chain as a
// spur, ordered after every other chain so SplitByChains meets it once its junction end lies on a region boundary.
// A loop through a junction, a chain with both ends at junctions, or a junction that does not end exactly its three
// chains refuses as the branch it is.
func (tc *TriCutter) joinAtJunctions(junction map[int]int, chains, loops []ChainPath) ([]ChainPath, []ChainPath, error) {
	branch := ErrUnclassifiableContact(`intersection curves branch on a facet`)
	for _, l := range loops {
		for _, v := range l.Verts {
			if _, ok := junction[v]; ok {
				return nil, nil, branch
			}
		}
	}
	// ends lists, per junction, the chains ending there, each turned to end at it.
	ends := map[int][]ChainPath{}
	keep := make([]ChainPath, 0, len(chains))
	for _, ch := range chains {
		if err := tc.Work.Step(); err != nil {
			return nil, nil, err
		}
		head, tail := ch.Verts[0], ch.Verts[len(ch.Verts)-1]
		_, atHead := junction[head]
		_, atTail := junction[tail]
		switch {
		case atHead && atTail:
			return nil, nil, branch
		case atHead:
			v := slices.Clone(ch.Verts)
			slices.Reverse(v)
			ends[head] = append(ends[head], ChainPath{Verts: v})
		case atTail:
			ends[tail] = append(ends[tail], ch)
		default:
			keep = append(keep, ch)
		}
	}
	order := make([]int, 0, len(junction))
	for v := range junction {
		order = append(order, v)
	}
	slices.Sort(order)
	spurs := make([]ChainPath, 0, len(order))
	for _, j := range order {
		list := ends[j]
		if len(list) != 3 {
			return nil, nil, branch
		}
		cross := tc.Edges[junction[j]]
		var rim []ChainPath
		var spur *ChainPath
		for k := range list {
			// A chain's last edge ends at j; it is the crossing edge exactly when its other end is the edge's.
			prev := list[k].Verts[len(list[k].Verts)-2]
			if (cross.A == j && cross.B == prev) || (cross.B == j && cross.A == prev) {
				spur = &list[k]
				continue
			}
			rim = append(rim, list[k])
		}
		if spur == nil || len(rim) != 2 {
			return nil, nil, branch
		}
		back := slices.Clone(rim[1].Verts)
		slices.Reverse(back)
		keep = append(keep, ChainPath{Verts: append(slices.Clone(rim[0].Verts), back[1:]...)})
		v := slices.Clone(spur.Verts)
		slices.Reverse(v)
		spurs = append(spurs, ChainPath{Verts: v})
	}
	return append(keep, spurs...), loops, nil
}

// buildChainsRaw walks the chains, ending a walk at a boundary vertex or a junction.
func (tc *TriCutter) buildChainsRaw(junction map[int]int) ([]ChainPath, []ChainPath, error) {
	adj := map[int][]int{} // vertex -> edge indices
	for ei, e := range tc.Edges {
		if err := tc.Work.Step(); err != nil {
			return nil, nil, err
		}
		adj[e.A] = append(adj[e.A], ei)
		adj[e.B] = append(adj[e.B], ei)
	}
	// The two refusals below carry different errors, so the vertices are read in the order of their numbers. Every
	// edge end is a vertex number.
	for vi := range len(tc.Verts) {
		list, ok := adj[vi]
		if !ok {
			continue
		}
		if err := tc.Work.Step(); err != nil {
			return nil, nil, err
		}
		if _, ok := junction[vi]; !tc.Verts[vi].Boundary && len(list) > 2 && !ok {
			return nil, nil, ErrUnclassifiableContact(`intersection curves branch on a facet`)
		}
		if !tc.Verts[vi].Boundary && len(list) == 1 {
			return nil, nil, fmt.Errorf(`%w: a contact chain dangles mid-facet`, decaderr.ErrBooleanFailed)
		}
	}
	otherEnd := func(ei, vi int) int {
		if tc.Edges[ei].A == vi {
			return tc.Edges[ei].B
		}
		return tc.Edges[ei].A
	}
	used := make([]bool, len(tc.Edges))
	var chains, loops []ChainPath
	// A chain interior vertex continues the walk exactly when it is
	// interior with degree two. A junction has degree three.
	continues := func(vi int) bool { return !tc.Verts[vi].Boundary && len(adj[vi]) == 2 }
	nextEdge := func(vi, from int) (int, error) {
		for _, ei := range adj[vi] {
			if err := tc.Work.Step(); err != nil {
				return -1, err
			}
			if ei != from && !used[ei] {
				return ei, nil
			}
		}
		return -1, nil
	}
	for start := range tc.Edges {
		if err := tc.Work.Step(); err != nil {
			return nil, nil, err
		}
		if used[start] {
			continue
		}
		used[start] = true
		path := []int{tc.Edges[start].A, tc.Edges[start].B}
		isLoop := false
		// Extend forward from the tail, then backward from the head.
		for continues(path[len(path)-1]) {
			if err := tc.Work.Step(); err != nil {
				return nil, nil, err
			}
			ei, err := nextEdge(path[len(path)-1], -1)
			if err != nil {
				return nil, nil, err
			}
			if ei < 0 {
				isLoop = true
				break
			}
			used[ei] = true
			path = append(path, otherEnd(ei, path[len(path)-1]))
		}
		if !isLoop {
			for continues(path[0]) {
				if err := tc.Work.Step(); err != nil {
					return nil, nil, err
				}
				ei, err := nextEdge(path[0], -1)
				if err != nil {
					return nil, nil, err
				}
				if ei < 0 {
					break
				}
				used[ei] = true
				next := otherEnd(ei, path[0])
				path = append(path, 0)
				for i := len(path) - 1; i > 0; i-- {
					if err := tc.Work.Step(); err != nil {
						return nil, nil, err
					}
					path[i] = path[i-1]
				}
				path[0] = next
			}
		}
		if isLoop || path[0] == path[len(path)-1] {
			loops = append(loops, ChainPath{Verts: path})
			continue
		}
		chains = append(chains, ChainPath{Verts: path})
	}
	return chains, loops, nil
}

// ChooseSplitU picks a vertical line u = c strictly inside the loop's span
// that passes through no existing vertex, bisecting toward the span's low
// end until it clears — finitely many vertex ordinates, so it terminates.
func (tc *TriCutter) ChooseSplitU(loop ChainPath) (*big.Rat, error) {
	materializeXP2(tc.Verts[loop.Verts[0]].P2)
	lo, hi := tc.Verts[loop.Verts[0]].P2.U, tc.Verts[loop.Verts[0]].P2.U
	for _, vi := range loop.Verts {
		if err := tc.Work.Step(); err != nil {
			return nil, err
		}
		materializeXP2(tc.Verts[vi].P2)
		u := tc.Verts[vi].P2.U
		if u.Cmp(lo) < 0 {
			lo = u
		}
		if u.Cmp(hi) > 0 {
			hi = u
		}
	}
	if lo.Cmp(hi) == 0 {
		return nil, fmt.Errorf(`%w: a closed contact chain has no width`, decaderr.ErrBooleanFailed)
	}
	half := big.NewRat(1, 2)
	c := new(big.Rat).Mul(half, new(big.Rat).Add(lo, hi))
	for range 64 {
		if err := tc.Work.Step(); err != nil {
			return nil, err
		}
		hit := false
		for _, v := range tc.Verts {
			if err := tc.Work.Step(); err != nil {
				return nil, err
			}
			materializeXP2(v.P2)
			if v.P2.U.Cmp(c) == 0 {
				hit = true
				break
			}
		}
		if !hit {
			return c, nil
		}
		c = new(big.Rat).Mul(half, new(big.Rat).Add(lo, c))
	}
	return nil, fmt.Errorf(`%w: no vertex-free split line found`, decaderr.ErrBooleanFailed)
}

// SplitEdgesAtU splits every chain edge strictly straddling u = c at the
// exact crossing, which becomes a boundary vertex — a chain break.
func (tc *TriCutter) SplitEdgesAtU(c *big.Rat) error {
	var out []CutEdge
	for _, e := range tc.Edges {
		if err := tc.Work.Step(); err != nil {
			return err
		}
		materializeXP2(tc.Verts[e.A].P2)
		materializeXP2(tc.Verts[e.B].P2)
		ua := tc.Verts[e.A].P2.U
		ub := tc.Verts[e.B].P2.U
		sa := ua.Cmp(c)
		sb := ub.Cmp(c)
		if sa*sb >= 0 {
			out = append(out, e)
			continue
		}
		t := new(big.Rat).Quo(new(big.Rat).Sub(c, ua), new(big.Rat).Sub(ub, ua))
		p2 := NewXP2(
			new(big.Rat).Set(c),
			new(big.Rat).Add(tc.Verts[e.A].P2.V, new(big.Rat).Mul(t, new(big.Rat).Sub(tc.Verts[e.B].P2.V, tc.Verts[e.A].P2.V))),
		)
		p3 := proof.Xlerp(tc.Verts[e.A].P3, tc.Verts[e.B].P3, new(big.Int).Set(t.Num()), new(big.Int).Set(t.Denom()))
		mid := tc.AddVert(p2, p3, true)
		out = append(out,
			CutEdge{A: e.A, B: mid, Partner: e.Partner, ViaParity: e.ViaParity},
			CutEdge{A: mid, B: e.B, Partner: e.Partner, ViaParity: e.ViaParity})
	}
	tc.Edges = out
	return nil
}

// refuseCrossingEdges refuses a facet whose contact edges cross at a point
// interior to both. Two facets of a non-self-intersecting operand meet this
// facet's plane in curves that touch only at that operand's edges and
// vertices, where the chains share a vertex; a crossing means the other
// operand's held surface folds through itself here, as two near-coincident
// facets can, and no region split along both curves is consistent. Like a
// branching curve it is a contact the predicates cannot classify. Candidates
// come from a sweep over float boxes: rounding is monotone, so exact boxes
// that meet have float boxes that meet; the crossing itself is decided
// exactly.
func (tc *TriCutter) refuseCrossingEdges() error {
	type box struct {
		lo, hi [2]float64
		edge   int
	}
	boxes := make([]box, len(tc.Edges))
	for i, e := range tc.Edges {
		if err := tc.Work.Step(); err != nil {
			return err
		}
		a, b := tc.Verts[e.A].P2, tc.Verts[e.B].P2
		bx := box{lo: [2]float64{math.Inf(-1), math.Inf(-1)}, hi: [2]float64{math.Inf(1), math.Inf(1)}, edge: i}
		if a.floatFromExact && b.floatFromExact {
			bx.lo = [2]float64{min(a.Fu, b.Fu), min(a.Fv, b.Fv)}
			bx.hi = [2]float64{max(a.Fu, b.Fu), max(a.Fv, b.Fv)}
		}
		boxes[i] = bx
	}
	slices.SortFunc(boxes, func(x, y box) int { return cmp.Compare(x.lo[0], y.lo[0]) })
	for i, x := range boxes {
		for _, y := range boxes[i+1:] {
			if y.lo[0] > x.hi[0] {
				break
			}
			if y.lo[1] > x.hi[1] || x.lo[1] > y.hi[1] {
				continue
			}
			if err := tc.Work.Step(); err != nil {
				return err
			}
			e, f := tc.Edges[x.edge], tc.Edges[y.edge]
			if e.A == f.A || e.A == f.B || e.B == f.A || e.B == f.B {
				continue
			}
			a, b := tc.Verts[e.A].P2, tc.Verts[e.B].P2
			c, d := tc.Verts[f.A].P2, tc.Verts[f.B].P2
			if Cross2xSign(a, b, c)*Cross2xSign(a, b, d) < 0 && Cross2xSign(c, d, a)*Cross2xSign(c, d, b) < 0 {
				return ErrUnclassifiableContact(`intersection curves cross on a facet`)
			}
		}
	}
	return nil
}

// SplitConvexByU splits a convex polygon along u = c. A side that would be
// empty returns nil, leaving the piece whole on the other side.
func (tc *TriCutter) SplitConvexByU(piece []int, c *big.Rat) ([]int, []int, error) {
	n := len(piece)
	var left, right []int
	for i := range n {
		if err := tc.Work.Step(); err != nil {
			return nil, nil, err
		}
		vi, vj := piece[i], piece[(i+1)%n]
		materializeXP2(tc.Verts[vi].P2)
		materializeXP2(tc.Verts[vj].P2)
		si := tc.Verts[vi].P2.U.Cmp(c)
		sj := tc.Verts[vj].P2.U.Cmp(c)
		if si <= 0 {
			left = append(left, vi)
		}
		if si >= 0 {
			right = append(right, vi)
		}
		if si*sj >= 0 {
			continue
		}
		ua := tc.Verts[vi].P2.U
		ub := tc.Verts[vj].P2.U
		t := new(big.Rat).Quo(new(big.Rat).Sub(c, ua), new(big.Rat).Sub(ub, ua))
		p2 := NewXP2(
			new(big.Rat).Set(c),
			new(big.Rat).Add(tc.Verts[vi].P2.V, new(big.Rat).Mul(t, new(big.Rat).Sub(tc.Verts[vj].P2.V, tc.Verts[vi].P2.V))),
		)
		p3 := proof.Xlerp(tc.Verts[vi].P3, tc.Verts[vj].P3, new(big.Int).Set(t.Num()), new(big.Int).Set(t.Denom()))
		mid := tc.AddVert(p2, p3, true)
		left = append(left, mid)
		right = append(right, mid)
	}
	var halfPoints [16]Xp2
	leftPts, err := tc.polyPointsInto(left, halfPoints[:])
	if err != nil {
		return nil, nil, err
	}
	leftArea, err := PolyArea2Sign(tc.Work, leftPts)
	if err != nil {
		return nil, nil, err
	}
	if len(left) < 3 || leftArea <= 0 {
		left = nil
	}
	rightPts, err := tc.polyPointsInto(right, halfPoints[:])
	if err != nil {
		return nil, nil, err
	}
	rightArea, err := PolyArea2Sign(tc.Work, rightPts)
	if err != nil {
		return nil, nil, err
	}
	if len(right) < 3 || rightArea <= 0 {
		right = nil
	}
	return left, right, nil
}

// cutStop holds the stop lines of one long thin facet: the planes axis = Lo
// and axis = Hi, either of which may be nil. Every contact of the facet lies
// strictly between them, because both lie outside the other operand's box.
//
// Without them every region of the facet is triangulated against the facet's
// far corners, so one cut leaves needles as long as the facet, and each later
// cut anywhere along the facet crosses all of them. The stop lines cut the
// facet into the part the contacts lie in and one clean piece beyond each
// line. Their new corners are exact points of the facet's edges, so the
// surface is the same set of points.
type cutStop struct {
	Axis   int
	Lo, Hi *big.Rat
}

// splitAtStops splits the facet at its stop lines and reports which pieces
// lie beyond one. With no stop it returns the facet alone.
func (tc *TriCutter) splitAtStops(facet []int) ([][]int, []bool, error) {
	pieces, far := [][]int{facet}, []bool{false}
	if tc.stop == nil {
		return pieces, far, nil
	}
	// A contact at or beyond a stop line would disprove the box the lines
	// were read from: then the facet gets none.
	for vi := range tc.Verts {
		if err := tc.Work.Step(); err != nil {
			return nil, nil, err
		}
		if slices.Contains(facet, vi) {
			continue
		}
		p := tc.Verts[vi].P3
		x := new(big.Rat).SetFrac([3]*big.Int{p.X, p.Y, p.Z}[tc.stop.Axis], p.W)
		if (tc.stop.Lo != nil && x.Cmp(tc.stop.Lo) <= 0) || (tc.stop.Hi != nil && x.Cmp(tc.stop.Hi) >= 0) {
			return pieces, far, nil
		}
	}
	if c := tc.stop.Lo; c != nil {
		below, above, err := tc.splitConvexByAxis(facet, tc.stop.Axis, c)
		if err != nil {
			return nil, nil, err
		}
		if below != nil && above != nil {
			pieces, far = [][]int{below, above}, []bool{true, false}
		}
	}
	if c := tc.stop.Hi; c != nil {
		last := len(pieces) - 1
		below, above, err := tc.splitConvexByAxis(pieces[last], tc.stop.Axis, c)
		if err != nil {
			return nil, nil, err
		}
		if below != nil && above != nil {
			pieces[last] = below
			pieces, far = append(pieces, above), append(far, true)
		}
	}
	return pieces, far, nil
}

// splitConvexByAxis splits a convex polygon along the plane where coordinate
// axis of the 3D points equals c, into the part at or below c and the part at
// or above it. A side that would be empty returns nil.
func (tc *TriCutter) splitConvexByAxis(piece []int, axis int, c *big.Rat) ([]int, []int, error) {
	coord := func(vi int) *big.Rat {
		p := tc.Verts[vi].P3
		return new(big.Rat).SetFrac([3]*big.Int{p.X, p.Y, p.Z}[axis], p.W)
	}
	n := len(piece)
	var below, above []int
	for i := range n {
		if err := tc.Work.Step(); err != nil {
			return nil, nil, err
		}
		vi, vj := piece[i], piece[(i+1)%n]
		ci, cj := coord(vi), coord(vj)
		si, sj := ci.Cmp(c), cj.Cmp(c)
		if si <= 0 {
			below = append(below, vi)
		}
		if si >= 0 {
			above = append(above, vi)
		}
		if si*sj >= 0 {
			continue
		}
		materializeXP2(tc.Verts[vi].P2)
		materializeXP2(tc.Verts[vj].P2)
		a, b := tc.Verts[vi].P2, tc.Verts[vj].P2
		t := new(big.Rat).Quo(new(big.Rat).Sub(c, ci), new(big.Rat).Sub(cj, ci))
		lerp := func(x, y *big.Rat) *big.Rat {
			return new(big.Rat).Add(x, new(big.Rat).Mul(t, new(big.Rat).Sub(y, x)))
		}
		p3 := proof.Xlerp(tc.Verts[vi].P3, tc.Verts[vj].P3, new(big.Int).Set(t.Num()), new(big.Int).Set(t.Denom()))
		mid := tc.AddVert(NewXP2(lerp(a.U, b.U), lerp(a.V, b.V)), p3, true)
		below = append(below, mid)
		above = append(above, mid)
	}
	var halfPoints [16]Xp2
	for _, half := range []*[]int{&below, &above} {
		pts, err := tc.polyPointsInto(*half, halfPoints[:])
		if err != nil {
			return nil, nil, err
		}
		area, err := PolyArea2Sign(tc.Work, pts)
		if err != nil {
			return nil, nil, err
		}
		if len(*half) < 3 || area <= 0 {
			*half = nil
		}
	}
	return below, above, nil
}

// SplitByChains splits one piece polygon along its assigned chains,
// returning the final region polygons.
func (tc *TriCutter) SplitByChains(piece []int, chains []ChainPath) ([][]int, error) {
	type work struct {
		poly   []int
		chains []ChainPath
	}
	stack := []work{{poly: piece, chains: chains}}
	var childPoints [2][16]Xp2
	var out [][]int
	for len(stack) > 0 {
		if err := tc.Work.Step(); err != nil {
			return nil, err
		}
		w := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		if len(w.chains) == 0 {
			out = append(out, w.poly)
			continue
		}
		ch := w.chains[0]
		rest := w.chains[1:]
		poly, err := tc.InsertOnBoundary(w.poly, ch.Verts[0])
		if err != nil {
			return nil, err
		}
		poly, err = tc.InsertOnBoundary(poly, ch.Verts[len(ch.Verts)-1])
		if err != nil {
			return nil, err
		}
		i, err := tc.IndexOf(poly, ch.Verts[0])
		if err != nil {
			return nil, err
		}
		j, err := tc.IndexOf(poly, ch.Verts[len(ch.Verts)-1])
		if err != nil {
			return nil, err
		}
		if i < 0 || j < 0 || i == j {
			return nil, fmt.Errorf(`%w: a chain endpoint is missing from its region boundary`, decaderr.ErrBooleanFailed)
		}
		// Walk the boundary i→j one way and j→i the other, closing each side
		// with the chain path so both stay counter-clockwise.
		interior := ch.Verts[1 : len(ch.Verts)-1]
		var polyA []int
		for k := i; ; k = (k + 1) % len(poly) {
			if err := tc.Work.Step(); err != nil {
				return nil, err
			}
			polyA = append(polyA, poly[k])
			if k == j {
				break
			}
		}
		for _, vi := range slices.Backward(interior) {
			if err := tc.Work.Step(); err != nil {
				return nil, err
			}
			polyA = append(polyA, vi)
		}
		var polyB []int
		for k := j; ; k = (k + 1) % len(poly) {
			if err := tc.Work.Step(); err != nil {
				return nil, err
			}
			polyB = append(polyB, poly[k])
			if k == i {
				break
			}
		}
		for _, vi := range interior {
			if err := tc.Work.Step(); err != nil {
				return nil, err
			}
			polyB = append(polyB, vi)
		}
		ptsA, err := tc.polyPointsInto(polyA, childPoints[0][:])
		if err != nil {
			return nil, err
		}
		areaA, err := PolyArea2Sign(tc.Work, ptsA)
		if err != nil {
			return nil, err
		}
		ptsB, err := tc.polyPointsInto(polyB, childPoints[1][:])
		if err != nil {
			return nil, err
		}
		areaB, err := PolyArea2Sign(tc.Work, ptsB)
		if err != nil {
			return nil, err
		}
		if areaA <= 0 || areaB <= 0 {
			return nil, fmt.Errorf(`%w: a chain split produced a non-positive region`, decaderr.ErrBooleanFailed)
		}
		chainParts := make([]ChainPath, len(rest))
		aEnd := 0
		bStart := len(chainParts)
		for _, rc := range rest {
			if err := tc.Work.Step(); err != nil {
				return nil, err
			}
			probe, err := tc.recordedChainProbe(rc)
			if err != nil {
				return nil, err
			}
			inside, onBoundary, err := PointInPoly2(tc.Work, ptsA, probe)
			if err != nil {
				return nil, err
			}
			if onBoundary {
				return nil, fmt.Errorf(`%w: a chain lies on a freshly split boundary`, decaderr.ErrBooleanFailed)
			}
			if inside {
				chainParts[aEnd] = rc
				aEnd++
				continue
			}
			inside, onBoundary, err = PointInPoly2(tc.Work, ptsB, probe)
			if err != nil {
				return nil, err
			}
			if onBoundary || !inside {
				return nil, fmt.Errorf(`%w: a chain escaped both split regions`, decaderr.ErrBooleanFailed)
			}
			bStart--
			chainParts[bStart] = rc
		}
		aChains := chainParts[:aEnd:aEnd]
		bChains := chainParts[bStart:len(chainParts):len(chainParts)]
		slices.Reverse(bChains)
		wa := work{poly: polyA, chains: aChains}
		wb := work{poly: polyB, chains: bChains}
		stack = append(stack, wa, wb)
	}
	return out, nil
}

// InsertOnBoundary ensures the vertex appears on the polygon boundary,
// splicing it into the edge whose interior it lies on. Identity is the
// vertex id — subdivision vertices are interned by exact coordinates.
func (tc *TriCutter) InsertOnBoundary(poly []int, vi int) ([]int, error) {
	found, err := tc.IndexOf(poly, vi)
	if err != nil {
		return nil, err
	}
	if found >= 0 {
		return poly, nil
	}
	p := tc.Verts[vi].P2
	n := len(poly)
	for i := range n {
		if err := tc.Work.Step(); err != nil {
			return nil, err
		}
		a := tc.Verts[poly[i]].P2
		b := tc.Verts[poly[(i+1)%n]].P2
		_, interior := OnSegment2(a, b, p)
		if !interior {
			continue
		}
		out := make([]int, 0, n+1)
		out = append(out, poly[:i+1]...)
		out = append(out, vi)
		out = append(out, poly[i+1:]...)
		return out, nil
	}
	return nil, fmt.Errorf(`%w: a chain endpoint lies on no region boundary`, decaderr.ErrBooleanFailed)
}

func (tc *TriCutter) IndexOf(poly []int, vi int) (int, error) {
	for i, v := range poly {
		if err := tc.Work.Step(); err != nil {
			return -1, err
		}
		if v == vi {
			return i, nil
		}
	}
	return -1, nil
}

// near is vertex i's exact point rounded to the nearest floats, P3.Vec(). The
// projection already holds two of the coordinates so rounded.
func (tc *TriCutter) near(i int) r3.Vec {
	if len(tc.nears) < len(tc.Verts) {
		tc.nears = append(tc.nears, make([]vertNear, len(tc.Verts)-len(tc.nears))...)
	}
	n, v := &tc.nears[i], &tc.Verts[i]
	if n.set {
		return n.at
	}
	n.set = true
	if !v.P2.floatFromExact {
		n.at = v.P3.Vec()
		return n.at
	}
	u, w := tc.U, tc.V
	if tc.Swap {
		u, w = w, u
	}
	rest := 3 - u - w
	var c [3]float64
	c[u], c[w] = v.P2.Fu, v.P2.Fv
	c[rest] = proof.FracFloat64(XIntCoordOf(v.P3, rest), v.P3.W)
	n.at = r3.Vec{X: c[0], Y: c[1], Z: c[2]}
	return n.at
}

// RegionOf triangulates one final region polygon and finds its
// classification anchor: the region triangle adjacent to a chain edge, whose
// centroid probes the partner facet's plane side.
func (tc *TriCutter) RegionOf(poly []int, chainEdges map[[2]int]ChainAnchor) (CutRegion, error) {
	points, err := tc.collectP2Into(tc.regionPoints)
	if err != nil {
		return CutRegion{}, err
	}
	// EarClipX only reads the projections; the result carries copied 3D points.
	tc.regionPoints = points
	tris2, err := EarClipX(tc.Work, points, poly)
	if err != nil {
		return CutRegion{}, err
	}
	if len(tris2) == 0 {
		return CutRegion{}, fmt.Errorf(`%w: a region triangulated to nothing`, decaderr.ErrBooleanFailed)
	}
	reg := CutRegion{Tris: make([][3]proof.Xpt, 0, len(tris2))}
	for _, t := range tris2 {
		if err := tc.Work.Step(); err != nil {
			return CutRegion{}, err
		}
		corners := [3]proof.Xpt{tc.Verts[t[0]].P3, tc.Verts[t[1]].P3, tc.Verts[t[2]].P3}
		reg.Tris = append(reg.Tris, corners)
		if reg.HasAnchor {
			continue
		}
		for k := range 3 {
			if err := tc.Work.Step(); err != nil {
				return CutRegion{}, err
			}
			key := [2]int{min(t[k], t[(k+1)%3]), max(t[k], t[(k+1)%3])}
			anchor, ok := chainEdges[key]
			if !ok || anchor.ViaParity {
				continue
			}
			reg.HasAnchor = true
			reg.Partner = anchor.Partner
			reg.anchorTri = int32(len(reg.Tris) - 1)
			reg.side = anchorSide(reg.Partner, [3]r3.Vec{tc.near(t[0]), tc.near(t[1]), tc.near(t[2])})
			break
		}
	}
	if !reg.HasAnchor {
		first := reg.Tris[0]
		reg.Probe = XCentroid(first[0], first[1], first[2])
	}
	return reg, nil
}

// CollectP2 is the projected-point view of the vertex table, as EarClipX
// wants it.
func (tc *TriCutter) CollectP2() ([]Xp2, error) {
	return tc.collectP2Into(make([]Xp2, len(tc.Verts)))
}

func (tc *TriCutter) collectP2Into(out []Xp2) ([]Xp2, error) {
	if cap(out) < len(tc.Verts) {
		out = make([]Xp2, len(tc.Verts))
	} else {
		out = out[:len(tc.Verts)]
	}
	for i, v := range tc.Verts {
		if err := tc.Work.Step(); err != nil {
			return nil, err
		}
		out[i] = v.P2
	}
	return out, nil
}
