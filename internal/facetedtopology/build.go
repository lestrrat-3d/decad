// Package facetedtopology groups audited mesh boundaries into face loops and edge chains.
package facetedtopology

import (
	"context"
	"fmt"
	"slices"
	"unsafe"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/edgetable"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

type Edge struct {
	Vertices        []int
	Faces           [2]int
	Convex          bool
	Bound           float64
	Length          float64
	LengthBound     float64
	LengthUnbounded bool
}

type Coedge struct {
	Edge    *Edge
	Forward bool
}

type Loop struct {
	Coedges      []Coedge
	Outer        bool
	replayMoment r3.Vec
}

type Result struct {
	Edges           []*Edge
	FaceLoops       map[int][]*Loop
	ReplayFaceLoops [][]*Loop
}

func hasAuditedTwins(twins [][]int, facets int) bool {
	if facets == 0 || len(twins) != facets {
		return false
	}
	for _, row := range twins {
		if len(row) != 3 || uint(row[0]) >= uint(facets) || uint(row[1]) >= uint(facets) ||
			uint(row[2]) >= uint(facets) {
			return false
		}
	}
	return true
}

// Build traces the boundary chains and loops of an audited faceted mesh.
func Build(
	ctx context.Context,
	verts []r3.Vec,
	tris [][3]int,
	facetFace []int,
	facePlanar map[int]bool,
	vertexBound []float64,
) (Result, error) {
	var result Result
	err := build(ctx, proofbound.NewWorkBudget(ctx), verts, tris, facetFace, facePlanar, vertexBound, &result)
	return result, err
}

// BuildWithAuditedTwins may use the ordered neighbors from the same mesh's
// fresh closure audit. Its rows are indexed by the original facet and local edge.
//
// The twins MUST come from the closure audit of the same tris
// (facetproof.AuditFacetedMesh): it accepts only a list in which every pair of
// vertices has two sides in opposite directions, which the builder relies on
// and does not check again.
func BuildWithAuditedTwins(
	ctx context.Context, verts []r3.Vec, tris [][3]int, facetFace []int,
	facePlanar map[int]bool, vertexBound []float64, twins [][]int,
) (Result, error) {
	var result Result
	err := buildWithPlanar(ctx, proofbound.NewWorkBudget(ctx), verts, tris, facetFace,
		facePlanar, nil, vertexBound, &result, twins)
	return result, err
}

// BuildWithBudget charges the caller's shared proof counter. The caller
// precharges bounded container storage before this function allocates it.
func BuildWithBudget(ctx context.Context, budget *proofbound.WorkBudget,
	verts []r3.Vec, tris [][3]int, facetFace []int, facePlanar map[int]bool,
	vertexBound []float64) (Result, error) {
	var result Result
	if budget != nil && budget.Replay {
		return result, fmt.Errorf("%w: replay topology requires ordered face flags", decaderr.ErrUnsupported)
	}
	err := build(ctx, budget, verts, tris, facetFace, facePlanar, vertexBound, &result)
	return result, err
}

// BuildWithReplay uses ordered face flags with the shared replay counter.
func BuildWithReplay(ctx context.Context, budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int, facetFace []int, facePlanar []bool, vertexBound []float64) (Result, error) {
	var result Result
	err := buildWithPlanar(ctx, budget, verts, tris, facetFace, nil, facePlanar, vertexBound, &result, nil)
	return result, err
}

func build(ctx context.Context, budget *proofbound.WorkBudget, verts []r3.Vec, tris [][3]int, facetFace []int, facePlanar map[int]bool, vertexBound []float64, result *Result) error {
	return buildWithPlanar(ctx, budget, verts, tris, facetFace, facePlanar, nil, vertexBound, result, nil)
}

//nolint:dupl // Kept beside keptBuildWithPlanar for differential verification.
func buildWithPlanar(
	ctx context.Context,
	budget *proofbound.WorkBudget,
	verts []r3.Vec,
	tris [][3]int,
	facetFace []int,
	facePlanar map[int]bool,
	replayPlanar []bool,
	vertexBound []float64,
	result *Result,
	auditedTwins [][]int,
) error {
	if err := ctx.Err(); err != nil {
		return err
	}
	if err := budget.Err(); err != nil {
		return err
	}
	if len(vertexBound) != len(verts) {
		return fmt.Errorf(`%w: a faceted body carries %d vertex bounds for %d vertices`, decaderr.ErrBooleanFailed, len(vertexBound), len(verts))
	}

	// Face ids index a slice when they are all in [0, len(facetFace)), and a map
	// otherwise.
	faceBound, dense := 0, false
	var densePlanar []bool
	if !budget.Replay {
		if faceBound, dense = denseFaceBound(facetFace); dense {
			densePlanar = make([]bool, faceBound)
			for id := range densePlanar {
				densePlanar[id] = facePlanar[id]
			}
		}
	}
	isPlanar := func(face int) bool {
		if budget.Replay {
			return face >= 0 && face < len(replayPlanar) && replayPlanar[face]
		}
		if uint(face) < uint(len(densePlanar)) {
			return densePlanar[face]
		}
		return facePlanar[face]
	}

	// Directed halfedge → facet, and the boundary predicate: the twin facet
	// belongs to a different face. Each halfedge is named by its ordinal
	// 3i+k. halfOwner holds the map's answers for the directed edge each
	// ordinal carries and for its reverse; every lookup below asks about a
	// halfedge whose ordinal it knows, or the reverse of one, so reading the
	// table returns what the map lookup returned.
	var halfOwner halfedgeOwners
	if budget.Replay {
		var err error
		halfOwner, err = replayHalfedgeOwners(budget, tris)
		if err != nil {
			return err
		}
	} else if _, ordinary := budget.CountedSteps(); ordinary && budget.SpendWorkFn == nil && budget.ReserveFn == nil &&
		budget.ReserveBytesFn == nil && hasAuditedTwins(auditedTwins, len(tris)) {
		halfedges := 3 * len(tris)
		if _, err := budget.StepN(uint64(halfedges)); err != nil {
			return err
		}
		halfOwner.distinct = halfedges
		halfOwner.twin = make([]int, 0, halfedges)
		for _, row := range auditedTwins {
			halfOwner.twin = append(halfOwner.twin, row...)
		}
	} else {
		directed := newDirectedFacets(len(verts), 3*len(tris))
		for i := range tris {
			for range 3 {
				if err := budget.Step(); err != nil {
					return err
				}
			}
			if i%256 == 0 {
				directed.setFacets(tris[i:min(i+256, len(tris))], i)
			}
		}
		halfOwner = newHalfedgeOwners(directed, tris)
	}
	isBoundary := func(o int) bool {
		twin := halfOwner.twin[o]
		if twin < 0 {
			return false
		}
		return facetFace[halfOwner.owner(o)] != facetFace[twin]
	}

	// Where the sides have numbers, the lookups below use them (side_numbers.go).
	numbered := numberedSides(budget.Replay, halfOwner.distinct, len(tris))
	// Each side's edge number plus one, made with the first boundary edge.
	var sideNumber []int32

	// Undirected boundary edges with their face pair and exact hinge sign.
	type hingeInfo struct {
		fa, fb int
		sign   int
	}
	var hingeTab *edgetable.Table
	var hingeVals []hingeInfo
	var fixedHinges *replayEdgeTable[hingeInfo]
	if budget.Replay {
		var err error
		fixedHinges, err = newReplayEdgeTable[hingeInfo](budget, 3*len(tris))
		if err != nil {
			return err
		}
	} else if !numbered {
		hingeTab = edgetable.New(0)
	}
	getHinge := func(key [2]int, n int32) (hingeInfo, error) {
		if numbered {
			if n == 0 {
				return hingeInfo{}, nil
			}
			return hingeVals[n-1], nil
		}
		if !budget.Replay {
			// A missing key reads the zero value, as a map does.
			if i, ok := hingeTab.Get(key[0], key[1]); ok {
				return hingeVals[i], nil
			}
			return hingeInfo{}, nil
		}
		v, ok, err := fixedHinges.get(key)
		if err != nil {
			return hingeInfo{}, err
		}
		if !ok {
			return hingeInfo{}, fmt.Errorf("%w: missing replay hinge", decaderr.ErrBooleanFailed)
		}
		return v, nil
	}
	var boundaryEdges [][2]int
	for i, t := range tris {
		for k := range 3 {
			if err := budget.Step(); err != nil {
				return err
			}
			u, v := t[k], t[(k+1)%3]
			if u > v || !isBoundary(3*i+k) {
				continue
			}
			mine := i
			twin := halfOwner.twin[3*i+k]
			// The hinge: the twin's opposite vertex against this facet's
			// plane — below (negative) is material bending away: convex.
			tw := tris[twin]
			opp := tw[0] + tw[1] + tw[2] - u - v
			var s int
			if budget.Replay {
				var err error
				s, err = replayOrientation(ctx, budget, verts[t[0]], verts[t[1]], verts[t[2]], verts[opp])
				if err != nil {
					return err
				}
			} else {
				s = proof.OrientSign(verts[t[0]], verts[t[1]], verts[t[2]], verts[opp])
			}
			key := [2]int{u, v}
			info := hingeInfo{fa: facetFace[mine], fb: facetFace[twin], sign: s}
			switch {
			case budget.Replay:
				if err := fixedHinges.set(key, info); err != nil {
					return err
				}
			case numbered:
				// The opposite side is looked for only after the sign test has
				// read this facet's corners and the opposite one.
				if sideNumber == nil {
					sideNumber = make([]int32, 3*len(tris))
				}
				id := int32(len(boundaryEdges) + 1)
				sideNumber[3*i+k] = id
				if j := sideFrom(tw, v, u); j >= 0 {
					sideNumber[3*twin+j] = id
				}
				hingeVals = append(hingeVals, info)
			default:
				// The table maps the key to its latest info, so a repeated
				// key keeps the last write, as a map does.
				hingeTab.Set(key[0], key[1], len(hingeVals))
				hingeVals = append(hingeVals, info)
			}
			var err error
			boundaryEdges, err = replayAppend(budget, boundaryEdges, [2]int{u, v})
			if err != nil {
				return err
			}
		}
	}
	if len(boundaryEdges) == 0 {
		// A closed patch, such as a whole sphere, has no B-rep edges or
		// loops. Check closure and edge connectivity before naming that
		// topology; disconnected shells must not collapse to one face.
		if len(tris) == 0 || len(facetFace) != len(tris) || halfOwner.distinct != 3*len(tris) {
			return fmt.Errorf(`%w: a faceted body carries no face boundaries`, decaderr.ErrBooleanFailed)
		}
		face := facetFace[0]
		var seenFixed []bool
		var queue []int
		if budget.Replay {
			if err := budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof(false))); err != nil {
				return err
			}
			if err := budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof(int(0)))); err != nil {
				return err
			}
			queue = make([]int, 0, len(tris))
			queue = append(queue, 0)
		} else {
			queue = []int{0}
		}
		// Every facet the walk visits is a halfedge owner, so it is below len(tris).
		seenFixed = make([]bool, len(tris))
		seenFixed[0] = true
		var faces map[int][]*Loop
		if !budget.Replay {
			faces = map[int][]*Loop{face: nil}
		}
		for seed := range tris {
			if seed > 0 {
				if seenFixed[seed] {
					continue
				}
				// Another shell is a closed patch too, a face of its own. A replay holds one.
				face = facetFace[seed]
				if _, taken := faces[face]; taken || budget.Replay {
					return fmt.Errorf("%w: a faceted body carries no face boundaries", decaderr.ErrBooleanFailed)
				}
				faces[face], seenFixed[seed], queue = nil, true, append(queue, seed)
			}
			if isPlanar(face) { // no plane carries a closed patch
				return fmt.Errorf("%w: a faceted body carries no face boundaries", decaderr.ErrBooleanFailed)
			}
			for len(queue) > 0 {
				if err := budget.Step(); err != nil {
					return err
				}
				i := queue[len(queue)-1]
				queue = queue[:len(queue)-1]
				if facetFace[i] != face {
					return fmt.Errorf("%w: a faceted body carries no face boundaries", decaderr.ErrBooleanFailed)
				}
				for k := range 3 {
					twin := halfOwner.twin[3*i+k]
					if twin < 0 || facetFace[twin] != face {
						return fmt.Errorf("%w: a faceted body carries no face boundaries", decaderr.ErrBooleanFailed)
					}
					if !seenFixed[twin] {
						seenFixed[twin] = true
						queue = append(queue, twin)
					}
				}
			}
		}
		if budget.Replay {
			if err := budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof([]*Loop{}))); err != nil {
				return err
			}
			result.ReplayFaceLoops = make([][]*Loop, len(tris))
		} else {
			result.FaceLoops = faces
		}
		return nil
	}

	// Chain the boundary edges: a vertex continues a chain when exactly two
	// boundary edges meet there with the same face pair and hinge sign.
	var incidentFixed [][][2]int
	// The edge of number n is boundaryEdges[n-1], so on the numbered way a
	// vertex's list holds numbers only: vertex v's are
	// incidentNumber[incidentStart[v]:incidentStart[v+1]].
	var incidentStart, incidentNumber []int32
	if budget.Replay {
		count := len(verts)
		edges := len(boundaryEdges)
		if err := budget.Reserve(uint64(2*count + 2*edges)); err != nil {
			return err
		}
		if err := budget.ReserveBytesMul(uint64(count), uint64(unsafe.Sizeof([][2]int{}))); err != nil {
			return err
		}
		if err := budget.ReserveBytesMul(uint64(count), uint64(unsafe.Sizeof(int(0)))); err != nil {
			return err
		}
		if err := budget.ReserveBytesMul(uint64(2*edges), uint64(unsafe.Sizeof([2]int{}))); err != nil {
			return err
		}
		counts := make([]int, count)
		for _, e := range boundaryEdges {
			if err := budget.Step(); err != nil {
				return err
			}
			counts[e[0]]++
			counts[e[1]]++
		}
		incidentFixed = make([][][2]int, count)
		flat := make([][2]int, 2*edges)
		at := 0
		for v, n := range counts {
			if err := budget.Step(); err != nil {
				return err
			}
			incidentFixed[v] = flat[at : at : at+n]
			at += n
		}
		for _, e := range boundaryEdges {
			if err := budget.Step(); err != nil {
				return err
			}
			incidentFixed[e[0]] = append(incidentFixed[e[0]], e)
			incidentFixed[e[1]] = append(incidentFixed[e[1]], e)
		}
	} else if numbered {
		// counts is cut to the vertices, so that a corner outside them fails
		// in this loop. Summed, start[v] is where v's numbers end. Filling
		// from the last edge back leaves it where they begin, with each
		// vertex's numbers in boundaryEdges order. Each edge takes two of the
		// sides, so no sum passes 3*len(tris).
		start := make([]int32, len(verts)+1)
		counts := start[:len(verts)]
		for _, e := range boundaryEdges {
			if err := budget.Step(); err != nil {
				return err
			}
			counts[e[0]]++
			counts[e[1]]++
		}
		for v := 1; v < len(start); v++ {
			start[v] += start[v-1]
		}
		flat := make([]int32, 2*len(boundaryEdges))
		for n, e := range slices.Backward(boundaryEdges) {
			for _, v := range e {
				start[v]--
				flat[start[v]] = int32(n + 1)
			}
		}
		incidentStart, incidentNumber = start, flat
	} else {
		// Every boundary edge's endpoints index verts: the hinge pass above
		// read verts at all three corners of the facet owning each one, so a
		// corner outside verts has already panicked there. Each list keeps the
		// edges in boundaryEdges order, as appending to a map entry did. The
		// step count is one per edge, as before.
		counts := make([]int, len(verts))
		for _, e := range boundaryEdges {
			if err := budget.Step(); err != nil {
				return err
			}
			counts[e[0]]++
			counts[e[1]]++
		}
		incidentFixed = make([][][2]int, len(verts))
		flat := make([][2]int, 2*len(boundaryEdges))
		at := 0
		for v, n := range counts {
			incidentFixed[v] = flat[at : at : at+n]
			at += n
		}
		for _, e := range boundaryEdges {
			incidentFixed[e[0]] = append(incidentFixed[e[0]], e)
			incidentFixed[e[1]] = append(incidentFixed[e[1]], e)
		}
	}
	incidentCount := func(v int) int {
		if numbered {
			return int(incidentStart[v+1] - incidentStart[v])
		}
		return len(incidentFixed[v])
	}
	// incidentAt returns v's i-th edge and, on the numbered way, its number.
	incidentAt := func(v, i int) ([2]int, int32) {
		if numbered {
			n := incidentNumber[int(incidentStart[v])+i]
			return boundaryEdges[n-1], n
		}
		return incidentFixed[v][i], 0
	}
	samePair := func(a, b hingeInfo) bool {
		return a.sign == b.sign &&
			(a.fa == b.fa && a.fb == b.fb || a.fa == b.fb && a.fb == b.fa)
	}
	// A chain breaks at any vertex that does not join exactly two boundary
	// edges of the same face pair and hinge sign.
	breakAt := func(v int) (bool, error) {
		if incidentCount(v) != 2 {
			return true, nil
		}
		ea, na := incidentAt(v, 0)
		eb, nb := incidentAt(v, 1)
		ka := [2]int{min(ea[0], ea[1]), max(ea[0], ea[1])}
		kb := [2]int{min(eb[0], eb[1]), max(eb[0], eb[1])}
		a, err := getHinge(ka, na)
		if err != nil {
			return false, err
		}
		b, err := getHinge(kb, nb)
		if err != nil {
			return false, err
		}
		return !samePair(a, b), nil
	}
	ukey := func(e [2]int) [2]int { return [2]int{min(e[0], e[1]), max(e[0], e[1])} }

	type chainRec struct {
		verts []int
		edge  *Edge
	}
	type edgeState struct {
		chain, pos     int
		hasChain, used bool
	}
	var edgeTab *edgetable.Table
	var edgeVals []edgeState
	var fixedEdges *replayEdgeTable[edgeState]
	if budget.Replay {
		var err error
		fixedEdges, err = newReplayEdgeTable[edgeState](budget, len(boundaryEdges))
		if err != nil {
			return err
		}
	} else if numbered {
		edgeVals = make([]edgeState, len(boundaryEdges))
	} else {
		edgeTab = edgetable.New(len(boundaryEdges))
		edgeVals = make([]edgeState, 0, len(boundaryEdges))
	}
	getEdge := func(key [2]int, n int32) (edgeState, error) {
		if numbered {
			if n == 0 {
				return edgeState{}, nil
			}
			return edgeVals[n-1], nil
		}
		if budget.Replay {
			v, _, err := fixedEdges.get(key)
			return v, err
		}
		// A missing key reads the zero value, as a map does.
		if i, ok := edgeTab.Get(key[0], key[1]); ok {
			return edgeVals[i], nil
		}
		return edgeState{}, nil
	}
	// setEdge is only given the edges of walked chains, which all have numbers.
	setEdge := func(key [2]int, n int32, v edgeState) error {
		if numbered {
			edgeVals[n-1] = v
			return nil
		}
		if budget.Replay {
			return fixedEdges.set(key, v)
		}
		if i, ok := edgeTab.Get(key[0], key[1]); ok {
			edgeVals[i] = v
			return nil
		}
		edgeTab.Set(key[0], key[1], len(edgeVals))
		edgeVals = append(edgeVals, v)
		return nil
	}
	var chains []chainRec
	otherAt := func(v int, notKey [2]int) ([2]int, int32) {
		for i := range incidentCount(v) {
			if e, n := incidentAt(v, i); ukey(e) != notKey {
				return e, n
			}
		}
		return notKey, 0
	}
	// numbers[k] is the number of the edge from path[k] to path[k+1].
	commitChain := func(path []int, numbers []int32) error {
		info, err := getHinge(ukey([2]int{path[0], path[1]}), numberAt(numbers, 0))
		if err != nil {
			return err
		}
		length := 0.0
		nSegs := 0
		bound := vertexBound[path[0]]
		for k := 0; k+1 < len(path); k++ {
			if err := budget.Step(); err != nil {
				return err
			}
			key := ukey([2]int{path[k], path[k+1]})
			state, err := getEdge(key, numberAt(numbers, k))
			if err != nil {
				return err
			}
			state.chain, state.pos, state.hasChain = len(chains), k, true
			if err := setEdge(key, numberAt(numbers, k), state); err != nil {
				return err
			}
			length += verts[path[k+1]].Sub(verts[path[k]]).Len()
			bound = max(bound, vertexBound[path[k+1]])
			nSegs++
		}
		// The chain holds nSegs chords, and BOTH endpoints of each move: the
		// error accumulates over N, it is not δ (internal/proofbound/bounds.go, proofbound.ChainLengthBound).
		// It is never zero either — the held length is a float sum of square
		// roots, and the last ulp is not free — so an all-planar rim reports
		// Approximate rather than an Exact it cannot back.
		lengthBound := proofbound.ChainLengthBound(nSegs, bound, length)
		if budget.Replay {
			if err := budget.ReserveBytesMul(1, uint64(unsafe.Sizeof(Edge{}))); err != nil {
				return err
			}
		}
		e := &Edge{
			Vertices:    path,
			Bound:       bound,
			Faces:       [2]int{info.fa, info.fb},
			Convex:      info.sign < 0,
			Length:      length,
			LengthBound: lengthBound,
			// A rim between two PLANAR sources is a straight line, so its
			// chord length is honest; any curved source leaves the true
			// curve's length excess over the chords unboundable without
			// curvature knowledge, and Length must refuse rather than
			// understate (never a silent pass).
			LengthUnbounded: !isPlanar(info.fa) || !isPlanar(info.fb),
		}
		chains, err = replayAppend(budget, chains, chainRec{verts: path, edge: e})
		return err
	}
	// numberBuf holds the edge numbers of one walk or one loop at a time. None
	// of them is kept in the result.
	var numberBuf []int32
	// walkFrom returns the chain's vertices and, on the numbered way, the
	// numbers of its edges. The numbers are in numberBuf: they are valid only
	// until the next walk.
	walkFrom := func(v int, e [2]int, n int32) ([]int, []int32, error) {
		var path []int
		numbers := numberBuf[:0]
		path, err := replayAppend(budget, path, v)
		if err != nil {
			return nil, nil, err
		}
		cur, curEdge, curNumber := v, e, n
		for {
			if err := budget.Step(); err != nil {
				return nil, nil, err
			}
			key := ukey(curEdge)
			state, err := getEdge(key, curNumber)
			if err != nil {
				return nil, nil, err
			}
			state.used = true
			if err := setEdge(key, curNumber, state); err != nil {
				return nil, nil, err
			}
			nxt := curEdge[0] + curEdge[1] - cur
			path, err = replayAppend(budget, path, nxt)
			if err != nil {
				return nil, nil, err
			}
			if numbered {
				numbers = append(numbers, curNumber)
			}
			if nxt == path[0] {
				numberBuf = numbers
				return path, numbers, nil
			}
			br, err := breakAt(nxt)
			if err != nil {
				return nil, nil, err
			}
			if br {
				numberBuf = numbers
				return path, numbers, nil
			}
			nextEdge, nextNumber := otherAt(nxt, ukey(curEdge))
			if ukey(nextEdge) == ukey(curEdge) {
				numberBuf = numbers
				return path, numbers, nil
			}
			state, err = getEdge(ukey(nextEdge), nextNumber)
			if err != nil {
				return nil, nil, err
			}
			if state.used {
				numberBuf = numbers
				return path, numbers, nil
			}
			cur, curEdge, curNumber = nxt, nextEdge, nextNumber
		}
	}
	// boundaryNumber is the number of boundaryEdges[n].
	boundaryNumber := func(n int) int32 {
		if !numbered {
			return 0
		}
		return int32(n + 1)
	}
	// Open chains first: start at every break vertex, in edge order.
	for n, e := range boundaryEdges {
		for _, v := range []int{e[0], e[1]} {
			if err := budget.Step(); err != nil {
				return err
			}
			br, err := breakAt(v)
			if err != nil {
				return err
			}
			if !br {
				continue
			}
			state, err := getEdge(ukey(e), boundaryNumber(n))
			if err != nil {
				return err
			}
			if state.used {
				break
			}
			path, numbers, err := walkFrom(v, e, boundaryNumber(n))
			if err != nil {
				return err
			}
			if err := commitChain(path, numbers); err != nil {
				return err
			}
			break
		}
	}
	// The rest are closed uniform cycles: anchor each at its smallest
	// vertex, deterministically.
	for n, e := range boundaryEdges {
		if err := budget.Step(); err != nil {
			return err
		}
		state, err := getEdge(ukey(e), boundaryNumber(n))
		if err != nil {
			return err
		}
		if state.used {
			continue
		}
		cycle, numbers, err := walkFrom(e[0], e, boundaryNumber(n))
		if err != nil {
			return err
		}
		if cycle[0] != cycle[len(cycle)-1] {
			return fmt.Errorf(`%w: a face boundary chain did not close`, decaderr.ErrBooleanFailed)
		}
		ring := cycle[:len(cycle)-1]
		anchor := 0
		for i, v := range ring {
			if v < ring[anchor] {
				anchor = i
			}
		}
		if budget.Replay {
			if err := budget.Reserve(uint64(len(cycle))); err != nil {
				return err
			}
			if err := budget.ReserveBytesMul(uint64(len(cycle)), uint64(unsafe.Sizeof(int(0)))); err != nil {
				return err
			}
		}
		rotated := make([]int, 0, len(cycle))
		for i := range ring {
			if err := budget.Step(); err != nil {
				return err
			}
			rotated = append(rotated, ring[(anchor+i)%len(ring)])
		}
		rotated = append(rotated, ring[anchor])
		// The edges' numbers turn with the vertices.
		if numbered {
			slices.Reverse(numbers[:anchor])
			slices.Reverse(numbers[anchor:])
			slices.Reverse(numbers)
		}
		// Re-commit with the rotated ordering (walkFrom already marked the
		// edges used).
		if err := commitChain(rotated, numbers); err != nil {
			return err
		}
	}

	// The area-weighted normal of each face's own facets. A face is ONE patch,
	// and a patch of a PLANAR source is coplanar, so this is that plane's
	// outward normal (scaled by twice the patch's area).
	//
	// A missing face id reads the zero vector, in a slice or in a map.
	var faceNormal map[int]r3.Vec
	var normalFixed []r3.Vec
	if budget.Replay {
		if err := budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof(r3.Vec{}))); err != nil {
			return err
		}
		normalFixed = make([]r3.Vec, len(tris))
	} else if dense {
		normalFixed = make([]r3.Vec, faceBound)
	} else {
		faceNormal = map[int]r3.Vec{}
	}
	for i, t := range tris {
		if err := budget.Step(); err != nil {
			return err
		}
		a, b, c := verts[t[0]], verts[t[1]], verts[t[2]]
		f := facetFace[i]
		if budget.Replay {
			if f < 0 || f >= len(normalFixed) {
				return fmt.Errorf("%w: replay face index", decaderr.ErrBooleanFailed)
			}
			normalFixed[f] = normalFixed[f].Add(b.Sub(a).Cross(c.Sub(a)))
		} else if dense {
			normalFixed[f] = normalFixed[f].Add(b.Sub(a).Cross(c.Sub(a)))
		} else {
			faceNormal[f] = faceNormal[f].Add(b.Sub(a).Cross(c.Sub(a)))
		}
	}

	// Face loops: walk each face's directed boundary cycles through the
	// facet fans, then group consecutive halfedges by chain into coedges.
	// loopMoment is each loop's closed-polygon area vector Σ vᵢ × vᵢ₊₁ (twice
	// the signed area), which is what decides outer from hole on a planar face.
	var loopMoment map[*Loop]r3.Vec
	var faceLoops map[int][]*Loop
	// With dense ids each face's loops and their moments are slices, and faceLoops is made from them at the end.
	var denseLoops [][]*Loop
	var denseMoments [][]r3.Vec
	var loopsFixed [][]*Loop
	if budget.Replay {
		if err := budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof([]*Loop{}))); err != nil {
			return err
		}
		loopsFixed = make([][]*Loop, len(tris))
	} else if dense {
		denseLoops = make([][]*Loop, faceBound)
		denseMoments = make([][]r3.Vec, faceBound)
	} else {
		loopMoment = map[*Loop]r3.Vec{}
		faceLoops = map[int][]*Loop{}
	}
	loopsOf := func(id int) []*Loop {
		if budget.Replay {
			return loopsFixed[id]
		}
		if dense {
			return denseLoops[id]
		}
		return faceLoops[id]
	}
	var visited *edgetable.Table
	// One flag for each side: two faces walk an edge in opposite directions.
	var sideVisited []bool
	var fixedVisited *replayEdgeTable[bool]
	if budget.Replay {
		var err error
		fixedVisited, err = newReplayEdgeTable[bool](budget, 2*len(boundaryEdges))
		if err != nil {
			return err
		}
	} else if numbered {
		sideVisited = make([]bool, 3*len(tris))
	} else {
		visited = edgetable.New(2 * len(boundaryEdges))
	}
	wasVisited := func(k [2]int, side int) (bool, error) {
		if numbered {
			return sideVisited[side], nil
		}
		if budget.Replay {
			v, ok, err := fixedVisited.get(k)
			return ok && v, err
		}
		_, ok := visited.Get(k[0], k[1])
		return ok, nil
	}
	markVisited := func(k [2]int, side int) error {
		if numbered {
			sideVisited[side] = true
			return nil
		}
		if budget.Replay {
			return fixedVisited.set(k, true)
		}
		visited.Set(k[0], k[1], 0)
		return nil
	}
	// nextBoundary walks on from boundary halfedge h, whose ordinal is ho,
	// and returns the next boundary halfedge with its ordinal. f is always the
	// facet the map named for cur's directed edge: h's owner, and for the
	// reverse of a followed halfedge its twin, or the map's zero facet 0 where
	// it has none.
	nextBoundary := func(h [2]int, ho int) ([2]int, int, error) {
		cur, f := h, halfOwner.owner(ho)
		for range len(tris)*3 + 3 {
			if err := budget.Step(); err != nil {
				return [2]int{}, 0, err
			}
			t := tris[f]
			var follow [2]int
			var fo int
			switch {
			case t[0] == cur[0] && t[1] == cur[1]:
				follow, fo = [2]int{t[1], t[2]}, 3*f+1
			case t[1] == cur[0] && t[2] == cur[1]:
				follow, fo = [2]int{t[2], t[0]}, 3*f+2
			case t[2] == cur[0] && t[0] == cur[1]:
				follow, fo = [2]int{t[0], t[1]}, 3*f
			default:
				return [2]int{}, 0, fmt.Errorf(`%w: a halfedge lost its facet`, decaderr.ErrBooleanFailed)
			}
			if isBoundary(fo) {
				return follow, fo, nil
			}
			cur, f = [2]int{follow[1], follow[0]}, max(halfOwner.twin[fo], 0)
		}
		return [2]int{}, 0, fmt.Errorf(`%w: a face boundary walk did not close`, decaderr.ErrBooleanFailed)
	}
	for i, t := range tris {
		for k := range 3 {
			if err := budget.Step(); err != nil {
				return err
			}
			h := [2]int{t[k], t[(k+1)%3]}
			if !isBoundary(3*i + k) {
				continue
			}
			seen, err := wasVisited(h, 3*i+k)
			if err != nil {
				return err
			}
			if seen {
				continue
			}
			face := facetFace[i]
			var cycle [][2]int
			cycleNumber := numberBuf[:0] // the numbers of cycle's edges, on the numbered way
			cur, co := h, 3*i+k
			// A boundary walk must consume each boundary halfedge at most once.
			// Keep the walk bounded even if malformed adjacency causes nextBoundary
			// to cycle without returning to its start.
			for steps := 0; ; steps++ {
				if err := budget.Step(); err != nil {
					return err
				}
				if steps >= len(tris)*3+1 {
					return fmt.Errorf(`%w: a face boundary walk exceeded its halfedges`, decaderr.ErrBooleanFailed)
				}
				if err := markVisited(cur, co); err != nil {
					return err
				}
				cycle, err = replayAppend(budget, cycle, cur)
				if err != nil {
					return err
				}
				if numbered {
					cycleNumber = append(cycleNumber, sideNumber[co])
				}
				nxt, no, err := nextBoundary(cur, co)
				if err != nil {
					return err
				}
				if nxt == h {
					break
				}
				cur, co = nxt, no
			}
			numberBuf = cycleNumber
			if budget.Replay {
				if err := budget.ReserveBytesMul(1, uint64(unsafe.Sizeof(Loop{}))); err != nil {
					return err
				}
			}
			loop := &Loop{}
			firstChain, lastChain := -1, -1
			for c, he := range cycle {
				if err := budget.Step(); err != nil {
					return err
				}
				key := [2]int{min(he[0], he[1]), max(he[0], he[1])}
				state, err := getEdge(key, numberAt(cycleNumber, c))
				if err != nil {
					return err
				}
				ci := state.chain
				if !state.hasChain {
					return fmt.Errorf(`%w: a boundary halfedge belongs to no chain`, decaderr.ErrBooleanFailed)
				}
				if ci == lastChain {
					continue
				}
				lastChain = ci
				if firstChain == -1 {
					firstChain = ci
				}
				forward := chains[ci].verts[state.pos] == he[0]
				loop.Coedges, err = replayAppend(budget, loop.Coedges, Coedge{Edge: chains[ci].edge, Forward: forward})
				if err != nil {
					return err
				}
			}
			// The walk starts at whichever halfedge the facet scan reached
			// first, which can sit in the MIDDLE of a chain — and then that one
			// chain is met twice, once at each end of the cycle, and would be
			// listed as two coedges of one edge. The cycle is closed, so the
			// tail is the head's own chain resumed: drop it. (A chain that is
			// the loop's ONLY one already collapsed to a single coedge above.)
			if n := len(loop.Coedges); n > 1 && lastChain == firstChain {
				loop.Coedges = loop.Coedges[:n-1]
			}
			mom := r3.Vec{}
			for _, he := range cycle {
				if err := budget.Step(); err != nil {
					return err
				}
				mom = mom.Add(verts[he[0]].Cross(verts[he[1]]))
			}
			if budget.Replay {
				loop.replayMoment = mom
				list := loopsFixed[face]
				if len(list) == cap(list) {
					capacity := max(1, 2*cap(list))
					if err := budget.Reserve(uint64(capacity)); err != nil {
						return err
					}
					if err := budget.ReserveBytesMul(uint64(capacity), uint64(unsafe.Sizeof((*Loop)(nil)))); err != nil {
						return err
					}
					next := make([]*Loop, len(list), capacity)
					copy(next, list)
					list = next
				}
				loopsFixed[face] = append(list, loop)
			} else if dense {
				denseMoments[face] = append(denseMoments[face], mom)
				denseLoops[face] = append(denseLoops[face], loop)
			} else {
				loopMoment[loop] = mom
				faceLoops[face] = append(faceLoops[face], loop)
			}
		}
	}

	// Pick each face's outer loop. A face is ONE connected patch, so exactly one
	// of its loops bounds it from outside and the rest are holes in it.
	//
	// On a PLANAR patch that is decided, not guessed: the boundary is walked
	// with the material on its left, so about the patch's own outward normal
	// the outer loop turns positive and every hole turns negative — and the
	// outer loop's area vector is the patch's area PLUS its holes', so it is
	// the largest. A longest-perimeter pick would not do: a long serpentine
	// slot can out-measure the boundary it is cut into, and crowning it outer
	// would report the face's true outer boundary as a hole in its own slot.
	//
	// A CURVED patch has no such plane, and no loop of it is a hole in another
	// (a hole wall's two rims bound a tube). There the longest boundary stands
	// as the deterministic bookkeeping choice: validity never reads it, and
	// Faceted faces expose their polygons through Tessellate, not through loop
	// nesting.
	var faceList []int
	if budget.Replay {
		if err := budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof(int(0)))); err != nil {
			return err
		}
		if err := budget.ReserveBytesMul(uint64(len(tris)), uint64(unsafe.Sizeof(false))); err != nil {
			return err
		}
		seen := make([]bool, len(tris))
		for _, f := range facetFace {
			if f < 0 || f >= len(seen) {
				return fmt.Errorf("%w: replay face index", decaderr.ErrBooleanFailed)
			}
			seen[f] = true
		}
		faceList = make([]int, 0, len(tris))
		for f, present := range seen {
			if present {
				faceList = append(faceList, f)
			}
		}
	} else {
		faceList = collectFaces(facetFace)
	}
	for _, f := range faceList {
		if err := budget.Step(); err != nil {
			return err
		}
		if len(loopsOf(f)) == 0 {
			if !isPlanar(f) {
				// Each of the patch's edges lies between two of its own facets: a whole ball or
				// another closed surface, which bounds a piece of the solid with no edge.
				continue
			}
			return fmt.Errorf(`%w: a faceted face has no boundary loop`, decaderr.ErrBooleanFailed)
		}
		li := -1
		if isPlanar(f) {
			var n r3.Vec
			if budget.Replay || dense {
				n = normalFixed[f]
			} else {
				n = faceNormal[f]
			}
			best := 0.0
			for idx, l := range loopsOf(f) {
				if err := budget.Step(); err != nil {
					return err
				}
				moment := l.replayMoment
				switch {
				case budget.Replay:
				case dense:
					moment = denseMoments[f][idx]
				default:
					moment = loopMoment[l]
				}
				if s := moment.Dot(n); s > best {
					best, li = s, idx
				}
			}
		}
		if li == -1 {
			longest := -1.0
			li = 0
			for idx, l := range loopsOf(f) {
				if err := budget.Step(); err != nil {
					return err
				}
				total := 0.0
				for _, ce := range l.Coedges {
					if err := budget.Step(); err != nil {
						return err
					}
					total += ce.Edge.Length
				}
				if total > longest {
					longest, li = total, idx
				}
			}
		}
		ls := loopsOf(f)
		ls[0], ls[li] = ls[li], ls[0]
		ls[0].Outer = true
	}
	switch {
	case budget.Replay:
		result.ReplayFaceLoops = loopsFixed
	case dense:
		faceLoops = make(map[int][]*Loop, len(faceList))
		for _, f := range faceList {
			if loops := denseLoops[f]; loops != nil {
				faceLoops[f] = loops
			}
		}
		result.FaceLoops = faceLoops
	default:
		result.FaceLoops = faceLoops
	}
	for _, chain := range chains {
		var err error
		result.Edges, err = replayAppend(budget, result.Edges, chain.edge)
		if err != nil {
			return err
		}
	}
	return budget.Err()
}

// collectFaces lists the distinct face ids in ascending order, so the walk over
// them spends the same budget steps before any refusal on every run.
func collectFaces(facetFace []int) []int {
	if bound, ok := denseFaceBound(facetFace); ok {
		present := make([]bool, bound)
		for _, f := range facetFace {
			present[f] = true
		}
		out := make([]int, 0, len(facetFace))
		for f, ok := range present {
			if ok {
				out = append(out, f)
			}
		}
		return out
	}
	seen := make(map[int]struct{}, len(facetFace))
	out := make([]int, 0, len(facetFace))
	for _, f := range facetFace {
		if _, ok := seen[f]; ok {
			continue
		}
		seen[f] = struct{}{}
		out = append(out, f)
	}
	slices.Sort(out)
	return out
}

// denseFaceBound reports whether every face id is in [0, len(ids)), and if so
// returns one more than the largest, so a slice of that length holds one slot
// per id. An empty list reports 0.
func denseFaceBound(ids []int) (int, bool) {
	bound := 0
	for _, f := range ids {
		if f < 0 || f >= len(ids) {
			return 0, false
		}
		bound = max(bound, f+1)
	}
	return bound, true
}
