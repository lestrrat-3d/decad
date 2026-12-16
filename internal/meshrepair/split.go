package meshrepair

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/meshbody"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// The split beside flat triangles (agent-docs/mesh-import-design.md §7.1).

const (
	// pollEvery is how many units of work the split does between two context
	// checks.
	pollEvery = 4096
	// splitRounds is the most rounds that skip a patch: if the last of them
	// still skips one, every patch is skipped.
	splitRounds = 16
)

// poller checks a context once in every pollEvery units of work.
type poller struct {
	ctx  context.Context //nolint:containedctx // held for one call's loops
	work int
}

// step counts one unit of work.
func (p *poller) step() error {
	p.work++
	if p.work%pollEvery != 0 {
		return nil
	}
	return p.ctx.Err()
}

// flatPatch is the line flats joined by shared edges.
type flatPatch struct {
	// points are the patch's vertices, in order along its line.
	points []int
	// place is each point's position in points.
	place map[int]int
	// beside marks a patch with a real triangle on one of its edges; only such
	// a patch is counted. skipped patches split nothing; cut marks one that cut
	// a triangle in the latest round.
	beside, skipped, cut bool
}

// splitSide is one side of a triangle that a patch splits: its edge, and where
// the edge's two ends stand in the patch.
type splitSide struct {
	e             edge
	patch, lo, hi int
}

// spoke is an edge a cut drew, with the patches that cut its triangle.
type spoke struct {
	e      edge
	owners [3]int
	n      int
}

type splitter struct {
	poller
	// real are the triangles with area, repeats dropped.
	real    [][3]int
	patches []flatPatch
	// patchOf is the patch of every edge of a line flat.
	patchOf map[edge]int
	// repeats counts the triangles with area that classify left out of real.
	repeats int
}

// splitFlat drops the triangles that carry no surface, as dropUseless does but
// by the exact zero-area test, and first splits the triangles beside each patch
// of line flats at the patch's points where the patch fits. It returns the
// triangles with area, cut, and fills in the drop and split counts of st.
func splitFlat(ctx context.Context, verts []r3.Vec, tris [][3]int, st *Stats) ([][3]int, error) {
	s := &splitter{ctx: ctx, patchOf: map[edge]int{}}
	exact, line, err := s.prepare(verts, tris, st)
	if err != nil {
		return nil, err
	}
	return s.split(exact, line, st)
}

// prepare converts the vertices and classifies the triangles.
func (s *splitter) prepare(verts []r3.Vec, tris [][3]int, st *Stats) ([]proofarith.DyV3, [][3]int, error) {
	exact := make([]proofarith.DyV3, len(verts))
	for i, v := range verts {
		if err := s.step(); err != nil {
			return nil, nil, err
		}
		exact[i] = proofarith.DyVec(v)
	}
	line, err := s.classify(exact, tris, st)
	if err != nil {
		return nil, nil, err
	}
	return exact, line, nil
}

// split cuts the triangles beside the patches of the line flats and returns the
// triangles with area.
func (s *splitter) split(exact []proofarith.DyV3, line [][3]int, st *Stats) ([][3]int, error) {
	if len(line) == 0 {
		return s.real, nil
	}
	if err := s.group(exact, line); err != nil {
		return nil, err
	}
	if err := s.screen(); err != nil {
		return nil, err
	}
	out, err := s.rounds()
	if err != nil {
		return nil, err
	}
	for i := range s.patches {
		if err := s.step(); err != nil {
			return nil, err
		}
		switch {
		case !s.patches[i].beside:
		case s.patches[i].skipped:
			st.SkippedPatches++
		case s.patches[i].cut:
			st.SplitPatches++
		}
	}
	st.SplitTriangles = len(out) - len(s.real)
	return out, nil
}

// classify keeps the triangles with area, without repeats, and returns the line
// flats: the flat triangles of three distinct positions.
func (s *splitter) classify(exact []proofarith.DyV3, tris [][3]int, st *Stats) ([][3]int, error) {
	var line [][3]int
	seen := map[[3]int]bool{}
	for _, t := range tris {
		if err := s.step(); err != nil {
			return nil, err
		}
		a, b, c := exact[t[0]], exact[t[1]], exact[t[2]]
		if meshbody.IsDegenerate(t, proofarith.DvCross(proofarith.DvSub(b, a), proofarith.DvSub(c, a))) {
			st.DroppedTriangles++
			if t[0] != t[1] && t[1] != t[2] && t[2] != t[0] &&
				!proofarith.DvEqual(a, b) && !proofarith.DvEqual(b, c) && !proofarith.DvEqual(c, a) {
				line = append(line, t)
			}
			continue
		}
		key := sorted3(t)
		if seen[key] {
			st.DroppedTriangles++
			s.repeats++
			continue
		}
		seen[key] = true
		s.real = append(s.real, t)
	}
	return line, nil
}

// group makes the patches of the line flats and orders each one's points along
// its line. A patch with two points at one position is skipped.
func (s *splitter) group(exact []proofarith.DyV3, line [][3]int) error {
	parent := make([]int, len(line))
	for i := range parent {
		if err := s.step(); err != nil {
			return err
		}
		parent[i] = i
	}
	find := func(x int) (int, error) {
		for parent[x] != x {
			if err := s.step(); err != nil {
				return 0, err
			}
			parent[x] = parent[parent[x]]
			x = parent[x]
		}
		return x, nil
	}
	first := map[edge]int{}
	for i, t := range line {
		if err := s.step(); err != nil {
			return err
		}
		for k := range t {
			e := undirected(t[k], t[(k+1)%3])
			if j, ok := first[e]; ok {
				a, err := find(i)
				if err != nil {
					return err
				}
				b, err := find(j)
				if err != nil {
					return err
				}
				parent[a] = b
			} else {
				first[e] = i
			}
		}
	}
	id := map[int]int{}
	for i, t := range line {
		if err := s.step(); err != nil {
			return err
		}
		root, err := find(i)
		if err != nil {
			return err
		}
		p, ok := id[root]
		if !ok {
			p = len(s.patches)
			id[root] = p
			s.patches = append(s.patches, flatPatch{})
		}
		s.patches[p].points = append(s.patches[p].points, t[:]...)
		for k := range t {
			s.patchOf[undirected(t[k], t[(k+1)%3])] = p
		}
	}
	for p := range s.patches {
		patch := &s.patches[p]
		// One unit for each corner listed, counted ahead: the sort and the
		// removal of repeats after it are not interrupted.
		for range patch.points {
			if err := s.step(); err != nil {
				return err
			}
		}
		slices.Sort(patch.points)
		patch.points = slices.Compact(patch.points)
		origin := exact[patch.points[0]]
		along := proofarith.DvSub(exact[patch.points[1]], origin)
		at := make(map[int]proofarith.Dyadic, len(patch.points))
		for _, v := range patch.points {
			if err := s.step(); err != nil {
				return err
			}
			at[v] = proofarith.DvDot(proofarith.DvSub(exact[v], origin), along)
		}
		slices.SortFunc(patch.points, func(x, y int) int { return proofarith.DyCmp(at[x], at[y]) })
		patch.place = make(map[int]int, len(patch.points))
		for i, v := range patch.points {
			if err := s.step(); err != nil {
				return err
			}
			patch.place[v] = i
			if i > 0 && proofarith.DyCmp(at[patch.points[i-1]], at[v]) == 0 {
				patch.skipped = true
			}
		}
	}
	return nil
}

// screen skips, before any cut, each patch whose own uses run twice one way
// over a piece of its line, and keeps for the rest the pieces those uses cover.
// After it no piece of an accepted patch has more than two uses of the patch's
// boundary edges, which bounds every round.
func (s *splitter) screen() error {
	fwd, bwd := make([][]int, len(s.patches)), make([][]int, len(s.patches))
	for p := range s.patches {
		if err := s.step(); err != nil {
			return err
		}
		fwd[p] = make([]int, len(s.patches[p].points))
		bwd[p] = make([]int, len(s.patches[p].points))
	}
	for _, t := range s.real {
		if err := s.step(); err != nil {
			return err
		}
		for k := range t {
			u, v := t[k], t[(k+1)%3]
			p, ok := s.patchOf[undirected(u, v)]
			if !ok {
				continue
			}
			s.patches[p].beside = true
			if s.patches[p].skipped {
				continue
			}
			lo, hi, way := s.patches[p].place[u], s.patches[p].place[v], fwd[p]
			if lo > hi {
				lo, hi, way = hi, lo, bwd[p]
			}
			way[lo]++
			way[hi]--
		}
	}
	for p := range s.patches {
		if err := s.step(); err != nil {
			return err
		}
		patch := &s.patches[p]
		if patch.skipped {
			continue
		}
		f, b := 0, 0
		for i := range len(patch.points) - 1 {
			if err := s.step(); err != nil {
				return err
			}
			f, b = f+fwd[p][i], b+bwd[p][i]
			if f > 1 || b > 1 {
				patch.skipped = true
				break
			}
		}
	}
	return nil
}

// covered returns, for each accepted patch, the pieces of its line that a real
// triangle's edge runs over.
func (s *splitter) covered() ([][]edge, error) {
	cover := make([][]int, len(s.patches))
	for p := range s.patches {
		if err := s.step(); err != nil {
			return nil, err
		}
		cover[p] = make([]int, len(s.patches[p].points))
	}
	for _, t := range s.real {
		if err := s.step(); err != nil {
			return nil, err
		}
		for k := range t {
			u, v := t[k], t[(k+1)%3]
			p, ok := s.patchOf[undirected(u, v)]
			if !ok || s.patches[p].skipped {
				continue
			}
			lo, hi := s.patches[p].place[u], s.patches[p].place[v]
			cover[p][min(lo, hi)]++
			cover[p][max(lo, hi)]--
		}
	}
	pieces := make([][]edge, len(s.patches))
	for p := range s.patches {
		if err := s.step(); err != nil {
			return nil, err
		}
		patch := &s.patches[p]
		if patch.skipped {
			continue
		}
		running := 0
		for i := range len(patch.points) - 1 {
			if err := s.step(); err != nil {
				return nil, err
			}
			running += cover[p][i]
			if running > 0 {
				pieces[p] = append(pieces[p], undirected(patch.points[i], patch.points[i+1]))
			}
		}
	}
	return pieces, nil
}

// rounds cuts the real triangles beside the accepted patches, skips every patch
// with a part in an edge that is not used once each way, and does so again on
// the real triangles until no patch is skipped.
func (s *splitter) rounds() ([][3]int, error) {
	pieces, err := s.covered()
	if err != nil {
		return nil, err
	}
	for round := 1; ; round++ {
		out, spokes, err := s.cut()
		if err != nil {
			return nil, err
		}
		uses := map[edge][2]int{}
		for _, t := range out {
			if err := s.step(); err != nil {
				return nil, err
			}
			for k := range t {
				a, b := t[k], t[(k+1)%3]
				e := undirected(a, b)
				n := uses[e]
				if a == e[0] {
					n[0]++
				} else {
					n[1]++
				}
				uses[e] = n
			}
		}
		once := [2]int{1, 1}
		skip := make([]bool, len(s.patches))
		skips := false
		// A skipped patch keeps its pieces in the list, and is passed over.
		for p := range s.patches {
			if err := s.step(); err != nil {
				return nil, err
			}
			if s.patches[p].skipped {
				continue
			}
			for _, e := range pieces[p] {
				if err := s.step(); err != nil {
					return nil, err
				}
				if uses[e] != once {
					skip[p], skips = true, true
					break
				}
			}
		}
		for _, sp := range spokes {
			if err := s.step(); err != nil {
				return nil, err
			}
			if uses[sp.e] != once {
				for _, p := range sp.owners[:sp.n] {
					skip[p], skips = true, true
				}
			}
		}
		if !skips {
			return out, nil
		}
		for p := range s.patches {
			if err := s.step(); err != nil {
				return nil, err
			}
			if skip[p] || round == splitRounds {
				s.patches[p].skipped = true
			}
		}
		if round == splitRounds {
			return s.real, nil
		}
	}
}

// cut cuts each real triangle at the points that accepted patches hold on its
// edges, and returns the triangles and the edges the cuts drew.
func (s *splitter) cut() ([][3]int, []spoke, error) {
	for p := range s.patches {
		if err := s.step(); err != nil {
			return nil, nil, err
		}
		s.patches[p].cut = false
	}
	out := make([][3]int, 0, len(s.real))
	var spokes []spoke
	for _, t := range s.real {
		if err := s.step(); err != nil {
			return nil, nil, err
		}
		var sides [3]splitSide
		var owners [3]int
		n := 0
		for k := range t {
			e := undirected(t[k], t[(k+1)%3])
			p, ok := s.patchOf[e]
			if !ok || s.patches[p].skipped {
				continue
			}
			lo, hi := s.patches[p].place[e[0]], s.patches[p].place[e[1]]
			if hi-lo == 1 || lo-hi == 1 {
				continue
			}
			sides[n] = splitSide{e: e, patch: p, lo: lo, hi: hi}
			owners[n] = p
			n++
		}
		start := len(out)
		out = append(out, t)
		if n == 0 {
			continue
		}
		slices.SortFunc(sides[:n], func(a, b splitSide) int { return slices.Compare(a.e[:], b.e[:]) })
		for _, side := range sides[:n] {
			s.patches[side.patch].cut = true
			// The piece that holds the side is found once among this triangle's
			// pieces, then followed.
			at, err := s.owner(out, start, side.e)
			if err != nil {
				return nil, nil, err
			}
			from, to := side.e[0], side.e[1]
			way := 1
			if side.hi < side.lo {
				way = -1
			}
			for i := side.lo + way; i != side.hi; i += way {
				if err := s.step(); err != nil {
					return nil, nil, err
				}
				x := s.patches[side.patch].points[i]
				piece, rest := out[at], undirected(from, to)
				k := 0
				for undirected(piece[k], piece[(k+1)%3]) != rest {
					k++
				}
				u, v, w := piece[k], piece[(k+1)%3], piece[(k+2)%3]
				out[at] = [3]int{u, x, w}
				out = append(out, [3]int{x, v, w})
				spokes = append(spokes, spoke{e: undirected(x, w), owners: owners, n: n})
				// The rest of the side, x to to, is in the appended piece when
				// the triangle runs the side as the walk does, and in the kept
				// one when it runs it the other way.
				if u == from {
					at = len(out) - 1
				}
				from = x
			}
		}
	}
	return out, spokes, nil
}

// owner returns the first piece from out[at] on that holds e, counting each
// piece it looks at. A side cut many times before e leaves many pieces to pass.
func (s *splitter) owner(out [][3]int, at int, e edge) (int, error) {
	for ; ; at++ {
		if err := s.step(); err != nil {
			return 0, err
		}
		if holds(out[at], e) {
			return at, nil
		}
	}
}

// holds reports whether e is an edge of t.
func holds(t [3]int, e edge) bool {
	return undirected(t[0], t[1]) == e || undirected(t[1], t[2]) == e || undirected(t[2], t[0]) == e
}
