package facetgroup

import (
	"cmp"
	"context"
	"fmt"
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshparse"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Edge is one edge of a faceted body: a chain of boundary segments that share one key.
type Edge struct {
	Vertices []int // mesh vertex chain, start → end; first == last for a closed chain
	Groups   []int // distinct groups of the triangles on the segments, ascending; len 1 for a free boundary
	Free     bool  // the segments each have exactly one triangle (sheet boundary)
}

// Groups is the faces and edges of a faceted body.
type Groups struct {
	Triangles [][]int // per group, ascending triangle indices
	Edges     []Edge
}

// side is one triangle's use of a mesh edge: the edge's end vertices, lower first, and the triangle's group.
type side struct {
	a, b, group int
}

// segment is a boundary segment: a mesh edge with one triangle, or whose triangles carry two or more groups.
type segment struct {
	a, b   int   // a < b
	groups []int // distinct, ascending
	free   bool  // exactly one triangle
	used   bool  // already in a chain
}

// sameKey reports whether two segments separate the same groups in the same way, so one chain may join them.
func sameKey(s, t *segment) bool {
	return s.free == t.free && slices.Equal(s.groups, t.groups)
}

// Derive groups the triangles by group and finds the edges (agent-docs/body-wire-design.md "Received topology and
// readings").
//
// A mesh edge with exactly one triangle is a free boundary segment keyed by its group. One whose triangles carry two
// or more distinct groups is a segment keyed by those groups. One whose triangles, two or more, all carry one group is
// interior. A chain joins segments of one key and breaks at a vertex where the number of incident segments is not 2
// or its two segments have different keys. An open chain starts at its lower-index end. A closed chain with no break
// starts at its lowest vertex; a closed chain starts at its break vertex when it has one. Either way it steps first
// to the lower-index of its start's two neighbours. Edges are ordered by groups (lexicographically), then not free
// before free, then by vertex chain (start vertex first).
//
// group must hold one entry per triangle, numbered 0, 1, … by first appearance, else meshparse.ErrMalformed, as is a
// triangle that names a vertex outside verts. A triangle that names a vertex twice adds no segment along that
// repeated side. A canceled context returns its error.
func Derive(ctx context.Context, verts []r3.Vec, tris [][3]int, group []int) (Groups, error) {
	if err := checkGroups(tris, group); err != nil {
		return Groups{}, err
	}
	budget := proofbound.NewWorkBudget(ctx)
	out := Groups{}
	sides := make([]side, 0, 3*len(tris))
	for ti, tri := range tris {
		if err := budget.Step(); err != nil {
			return Groups{}, err
		}
		for _, v := range tri {
			if v < 0 || v >= len(verts) {
				return Groups{}, fmt.Errorf("%w: triangle %d names vertex %d of %d", meshparse.ErrMalformed, ti, v, len(verts))
			}
		}
		g := group[ti]
		if g == len(out.Triangles) {
			out.Triangles = append(out.Triangles, nil)
		}
		out.Triangles[g] = append(out.Triangles[g], ti)
		for k := range 3 {
			a, b := tri[k], tri[(k+1)%3]
			if a == b {
				continue
			}
			sides = append(sides, side{a: min(a, b), b: max(a, b), group: g})
		}
	}
	slices.SortFunc(sides, func(x, y side) int {
		if c := cmp.Compare(x.a, y.a); c != 0 {
			return c
		}
		if c := cmp.Compare(x.b, y.b); c != 0 {
			return c
		}
		return cmp.Compare(x.group, y.group)
	})
	incident := map[int][]*segment{}
	segments := 0
	for i := 0; i < len(sides); {
		if err := budget.Step(); err != nil {
			return Groups{}, err
		}
		j := i + 1
		groups := []int{sides[i].group}
		for ; j < len(sides) && sides[j].a == sides[i].a && sides[j].b == sides[i].b; j++ {
			if sides[j].group != groups[len(groups)-1] {
				groups = append(groups, sides[j].group)
			}
		}
		count := j - i
		if count >= 2 && len(groups) == 1 {
			i = j
			continue
		}
		s := &segment{a: sides[i].a, b: sides[i].b, groups: groups, free: count == 1}
		incident[s.a] = append(incident[s.a], s)
		incident[s.b] = append(incident[s.b], s)
		segments++
		i = j
	}
	// breaks reports a vertex where chains end: any number of segments but two, or two of different keys. A chain
	// passes through only a vertex with exactly two segments of one key, which is what keeps walk finite.
	breaks := func(v int) bool {
		at := incident[v]
		return len(at) != 2 || !sameKey(at[0], at[1])
	}
	other := func(s *segment, v int) int {
		if s.a == v {
			return s.b
		}
		return s.a
	}
	// walk follows segments from v along s until it reaches a break vertex or returns to its start. A chain uses each
	// segment at most once, so a walk longer than the segment count, or one that meets a used segment, is a broken
	// invariant: it fails (meshparse.ErrMalformed, as stepbrep reports its own invariant failures) rather than grow
	// the chain.
	walk := func(v int, s *segment) ([]int, error) {
		chain := []int{v}
		start := v
		for {
			if s.used || len(chain) > segments {
				return nil, fmt.Errorf("%w: facet group chain from vertex %d does not end", meshparse.ErrMalformed, start)
			}
			s.used = true
			v = other(s, v)
			chain = append(chain, v)
			if v == start || breaks(v) {
				return chain, nil
			}
			next := incident[v][0]
			if next == s {
				next = incident[v][1]
			}
			s = next
		}
	}
	// orient puts an open chain's lower-index end first, and turns a closed chain toward the lower-index of its
	// start's two neighbours.
	orient := func(chain []int) []int {
		first, last := chain[0], chain[len(chain)-1]
		if last < first || (first == last && chain[len(chain)-2] < chain[1]) {
			slices.Reverse(chain)
		}
		return chain
	}
	// emit walks one chain from v along s and appends it as an edge.
	emit := func(v int, s *segment) error {
		chain, err := walk(v, s)
		if err != nil {
			return err
		}
		out.Edges = append(out.Edges, Edge{Vertices: orient(chain), Groups: s.groups, Free: s.free})
		return nil
	}
	vertices := make([]int, 0, len(incident))
	for v := range incident {
		vertices = append(vertices, v)
	}
	slices.Sort(vertices)
	for _, v := range vertices {
		if err := budget.Step(); err != nil {
			return Groups{}, err
		}
		if !breaks(v) {
			continue
		}
		for _, s := range incident[v] {
			if s.used {
				continue
			}
			if err := emit(v, s); err != nil {
				return Groups{}, err
			}
		}
	}
	// What is left are closed chains of vertices that each join two segments of one key. Ascending order reaches
	// each chain first at its lowest vertex.
	for _, v := range vertices {
		if err := budget.Step(); err != nil {
			return Groups{}, err
		}
		at := incident[v]
		if len(at) != 2 || at[0].used {
			continue
		}
		if err := emit(v, at[0]); err != nil {
			return Groups{}, err
		}
	}
	if err := budget.Err(); err != nil {
		return Groups{}, err
	}
	slices.SortFunc(out.Edges, func(x, y Edge) int {
		if c := slices.Compare(x.Groups, y.Groups); c != 0 {
			return c
		}
		if x.Free != y.Free {
			if x.Free {
				return 1
			}
			return -1
		}
		return slices.Compare(x.Vertices, y.Vertices)
	})
	return out, nil
}

// checkGroups refuses a group list of the wrong length, a negative group or one out of first-appearance order.
func checkGroups(tris [][3]int, group []int) error {
	if len(group) != len(tris) {
		return fmt.Errorf("%w: %d groups for %d triangles", meshparse.ErrMalformed, len(group), len(tris))
	}
	next := 0
	for i, g := range group {
		if g < 0 || g > next {
			return fmt.Errorf("%w: triangle %d has group %d, and groups count from 0 by first appearance",
				meshparse.ErrMalformed, i, g)
		}
		if g == next {
			next++
		}
	}
	return nil
}

// Area encloses the total area of the listed triangles: each is half its exact normal's length, enclosed by
// proofarith.DvNormBounds and summed exactly, as meshbody.Analyze encloses a mesh's area. An index outside tris or a
// vertex outside verts is meshparse.ErrMalformed. A vertex that is not finite, and a triangle whose area bound passes
// the largest float, are decaderr.ErrNotFinite. A canceled context returns its error.
func Area(ctx context.Context, verts []r3.Vec, tris [][3]int, triangles []int) (proofbound.RatInterval, error) {
	budget := proofbound.NewWorkBudget(ctx)
	var low, high proofarith.DyAcc
	for _, ti := range triangles {
		if err := budget.Step(); err != nil {
			return proofbound.RatInterval{}, err
		}
		if ti < 0 || ti >= len(tris) {
			return proofbound.RatInterval{}, fmt.Errorf("%w: no triangle %d", meshparse.ErrMalformed, ti)
		}
		tri := tris[ti]
		for _, v := range tri {
			if v < 0 || v >= len(verts) {
				return proofbound.RatInterval{}, fmt.Errorf("%w: triangle %d names vertex %d of %d",
					meshparse.ErrMalformed, ti, v, len(verts))
			}
			if !proofbound.FiniteVec(verts[v]) {
				return proofbound.RatInterval{}, fmt.Errorf("%w: vertex %d", decaderr.ErrNotFinite, v)
			}
		}
		a, b, c := proofarith.DyVec(verts[tri[0]]), proofarith.DyVec(verts[tri[1]]), proofarith.DyVec(verts[tri[2]])
		lo, hi := proofarith.DvNormBounds(proofarith.DvCross(proofarith.DvSub(b, a), proofarith.DvSub(c, a)))
		if math.IsNaN(lo) || math.IsInf(lo, 0) || math.IsNaN(hi) || math.IsInf(hi, 0) {
			return proofbound.RatInterval{}, fmt.Errorf("%w: triangle %d is too large to bound its area",
				decaderr.ErrNotFinite, ti)
		}
		low.Add(proofarith.DyOfFinite(lo))
		high.Add(proofarith.DyOfFinite(hi))
	}
	if err := budget.Err(); err != nil {
		return proofbound.RatInterval{}, err
	}
	half := big.NewRat(1, 2)
	lo, hi := low.Rat(), high.Rat()
	return proofbound.Interval(lo.Mul(lo, half), hi.Mul(hi, half)), nil
}

// Length encloses the length of a vertex chain: the sum of each segment's exact squared length's square root, each
// root rounded outward. A vertex index outside verts is meshparse.ErrMalformed. A vertex that is not finite, and a
// segment whose length passes the largest float, are decaderr.ErrNotFinite. A canceled context returns its error.
func Length(ctx context.Context, verts []r3.Vec, chain []int) (proofbound.RatInterval, error) {
	budget := proofbound.NewWorkBudget(ctx)
	sum := proofbound.PointInterval(new(big.Rat))
	for i := 0; i+1 < len(chain); i++ {
		if err := budget.Step(); err != nil {
			return proofbound.RatInterval{}, err
		}
		a, b := chain[i], chain[i+1]
		if a < 0 || a >= len(verts) || b < 0 || b >= len(verts) {
			return proofbound.RatInterval{}, fmt.Errorf("%w: chain position %d names a vertex outside the mesh",
				meshparse.ErrMalformed, i)
		}
		if !proofbound.FiniteVec(verts[a]) || !proofbound.FiniteVec(verts[b]) {
			return proofbound.RatInterval{}, fmt.Errorf("%w: chain position %d names a vertex that is not finite",
				decaderr.ErrNotFinite, i)
		}
		d := proofarith.DvSub(proofarith.DyVec(verts[b]), proofarith.DyVec(verts[a]))
		root, ok := proofbound.IntervalSqrt(proofbound.PointInterval(proofarith.DvDot(d, d).Rat()))
		if !ok {
			return proofbound.RatInterval{}, fmt.Errorf("%w: segment %d is too long to bound its length",
				decaderr.ErrNotFinite, i)
		}
		sum = proofbound.IntervalAdd(sum, root)
	}
	if err := budget.Err(); err != nil {
		return proofbound.RatInterval{}, err
	}
	return sum, nil
}
