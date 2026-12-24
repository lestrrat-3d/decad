package retainedblend

import (
	"cmp"
	"context"
	"fmt"
	"math"
	"slices"
	"sync"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/orderedwork"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// contactScan is the contact test of a rewritten mesh that every route leaves
// to Document.Verify (agent-docs/modify-design.md Part M §5.6). The build's
// held audit proves that the mesh closes and that its shells nest; it tests no
// facet for intersection. The rewrite itself does not test whether another part
// of the body lies near the blend. The scan answers both on the finished mesh
// and only refuses:
//
//   - No facet that uses a vertex of an emitted facet meets any facet of the
//     mesh away from the vertices and edges the two share. The facets left out
//     are the source mesh's own, which its own checks answer for.
//   - No rebuilt facet has another part of the mesh within the two facets' held
//     bounds (clearance). A rebuilt facet is one the rewrite emitted, on a blend
//     face or not, or one with a corner the rewrite added or raised the bound of.
//
// Nothing writes the slices after the scan is recorded.
type contactScan struct {
	verts []r3.Vec
	beta  []float64
	tris  [][3]int
	src   []int
	// kept counts the facets at the start of tris that the source mesh holds,
	// whole or split at a seam. The rewrite emitted the rest.
	kept int
	// groups counts the source mesh's groups. A facet of a later group lies on
	// a blend face.
	groups int
	// fresh marks the vertices the rewrite added and the source vertices whose
	// bound it changed.
	fresh []bool
	// slack covers the rounding of a float length between two points of the mesh.
	slack float64
}

// scanSlack is contactScan.slack for a mesh over verts.
func scanSlack(verts []r3.Vec) float64 {
	scale := 1.0
	for _, v := range verts {
		scale = max(scale, math.Abs(v.X), math.Abs(v.Y), math.Abs(v.Z))
	}
	return proofbound.ProductUpper(64*ulp, scale)
}

func (s *contactScan) blend(i int) bool { return s.src[i] >= s.groups }

// rebuilt reports whether the source mesh's own checks do not answer for the
// clearance of facet i.
func (s *contactScan) rebuilt(i int) bool {
	return i >= s.kept || slices.ContainsFunc(s.tris[i][:], func(v int) bool { return s.fresh[v] })
}

// subject names the face of facet i in a refusal.
func (s *contactScan) subject(i int) string {
	if s.blend(i) {
		return "the blend"
	}
	return "a face the blend rebuilds"
}

func (s *contactScan) run(ctx context.Context) error {
	touched := make([]bool, len(s.verts))
	for _, t := range s.tris[s.kept:] {
		for _, v := range t {
			touched[v] = true
		}
	}
	h := meshbool.HeldRounding{
		Verts: s.verts, Tris: s.tris, Moved: touched, Movable: make([]bool, len(s.verts)),
	}
	// No vertex is movable, so the repair only reports.
	_, failing, err := meshbool.RepairHeldEmbedding(ctx, h)
	if err != nil {
		return err
	}
	if len(failing) > 0 {
		return s.contact(ctx, failing)
	}
	return s.clearance(ctx)
}

// contact is the refusal for the failing facets of the scan. It names a
// contact of a blend facet where there is one.
func (s *contactScan) contact(ctx context.Context, failing []int) error {
	at := failing[0]
	if i := slices.IndexFunc(failing, s.blend); i >= 0 {
		at = failing[i]
	}
	only := make([]bool, len(s.verts))
	for _, v := range s.tris[at] {
		only[v] = true
	}
	folds, err := meshbool.HeldFolds(ctx, meshbool.HeldRounding{
		Verts: s.verts, Tris: s.tris, Moved: only, Movable: make([]bool, len(s.verts)),
	})
	if err != nil {
		return err
	}
	what, where := s.subject(at), s.verts[s.tris[at][0]]
	for _, p := range folds {
		if p[0] != at {
			continue
		}
		if p[1] == at {
			return fmt.Errorf("%w: %s holds a flat facet at %v", decaderr.ErrUnsupported, what, where)
		}
		where = s.contactAt(p[0], p[1])
		break
	}
	return fmt.Errorf("%w: %s meets another facet of the body at %v", decaderr.ErrUnsupported, what, where)
}

// contactAt is a point of the contact between facets i and j away from the
// vertices they share, or a corner of j where the classification states none.
func (s *contactScan) contactAt(i, j int) r3.Vec {
	fi, xi, ni := s.lift(i)
	fj, xj, nj := s.lift(j)
	shared := sharedVerts(s.tris[i], s.tris[j])
	c, err := meshbool.TriTriClassify(fi, fj, xi, xj, ni, nj)
	if err == nil && (c.Kind == meshbool.ContactPoint || c.Kind == meshbool.ContactSegment) {
		atShared := func(p proof.Xpt) bool {
			k := p.Key()
			return slices.ContainsFunc(shared, func(v int) bool { return proof.XptOf(s.verts[v]).Key() == k })
		}
		if c.Kind == meshbool.ContactSegment && atShared(c.P0) {
			return c.P1.Vec()
		}
		return c.P0.Vec()
	}
	for _, v := range s.tris[j] {
		if !slices.Contains(shared, v) {
			return s.verts[v]
		}
	}
	return fj[0]
}

func (s *contactScan) lift(i int) ([3]r3.Vec, [3]proof.Xpt, proof.Xpt) {
	var f [3]r3.Vec
	var x [3]proof.Xpt
	for k, v := range s.tris[i] {
		f[k], x[k] = s.verts[v], proof.XptOf(s.verts[v])
	}
	return f, x, proof.XtriangleNormal(x[0], x[1], x[2])
}

// clearance refuses when the held bounds cannot show that a rebuilt facet i
// clears the rest of the body: some facet j is not proven to lie farther from i
// than pad, their two bounds together, and neither the mesh within pad of i nor
// the mesh within pad of j joins the two (meshRuns.join). Facets around a shared
// vertex or edge are joined, so only a separate part of the boundary refuses. It
// runs on a mesh with no contact.
//
// The walk from i comes before the distance tests: a facet joined to i within
// the smallest pad of i's pairs is joined within its own, so only the facets the
// walk misses need a distance proof. A pair is refused only when neither side
// joins it, so two rebuilt facets of equal pads are read once, from the earlier
// one. pad sums the two bounds in argument order, so the two orders can round
// apart; such a pair is read from both.
func (s *contactScan) clearance(ctx context.Context) error {
	held := make([]facetBox, len(s.tris))
	boxes := make([][2]r3.Vec, len(s.tris))
	bound := make([]float64, len(s.tris))
	var own []int
	for i, t := range s.tris {
		held[i] = boxOf(s.verts, t)
		bound[i] = max(s.beta[t[0]], s.beta[t[1]], s.beta[t[2]])
		grown := held[i].grown(proofbound.AbsSumUpper(bound[i], s.slack))
		boxes[i] = [2]r3.Vec{grown.lo, grown.hi}
		if s.rebuilt(i) {
			own = append(own, i)
		}
	}
	if len(own) == 0 {
		return nil
	}
	// The blend's own facets come first, so a refusal names the blend where it can.
	slices.SortStableFunc(own, func(a, b int) int {
		switch {
		case s.blend(a) == s.blend(b):
			return 0
		case s.blend(a):
			return -1
		}
		return 1
	})
	// rank[j] is one past the place of rebuilt facet j in own, zero for others.
	rank := make([]int, len(s.tris))
	for k, i := range own {
		rank[i] = k + 1
	}
	c := clearanceScan{
		s: s, tree: meshbool.NewBoxTree(boxes), boxes: boxes, bound: bound, own: own, rank: rank,
		runs: newMeshRuns(s, held),
	}
	// Each block of own is read alone, and the earliest block that refuses decides, so the refusal is the one a
	// single pass over own gives. A worker keeps its walk marks from block to block.
	var idle sync.Pool
	blocks := (len(own) + clearanceBlock - 1) / clearanceBlock
	_, err := orderedwork.Each(blocks, clearanceWorkers(ctx, len(own)), 1, ctx.Err, func(b int) error {
		w, ok := idle.Get().(*clearanceWorker)
		if !ok {
			w = &clearanceWorker{clearanceScan: c, budget: proofbound.NewWorkBudget(ctx)}
			w.runs = c.runs.fork()
		}
		defer idle.Put(w)
		return w.scan(b*clearanceBlock, min((b+1)*clearanceBlock, len(own)))
	})
	return err
}

// clearanceBlock is how many rebuilt facets a worker of clearance reads in turn.
const clearanceBlock = 256

// clearanceWorkers is how many workers read n rebuilt facets: no more than ctx
// allows a contact scan, since a caller that runs checks side by side sets one.
func clearanceWorkers(ctx context.Context, n int) int {
	return min(orderedwork.EachWorkers(n, 2*clearanceBlock), meshbool.ContactWorkers(ctx))
}

// clearanceScan is what the workers of clearance share. Nothing writes it once
// they run, and each worker walks on its own fork of runs.
type clearanceScan struct {
	s     *contactScan
	tree  meshbool.BoxTree
	boxes [][2]r3.Vec
	bound []float64
	own   []int
	rank  []int
	runs  *meshRuns
}

// clearanceWorker is the state of one worker of clearance.
type clearanceWorker struct {
	clearanceScan
	budget            *proofbound.WorkBudget
	hits, left, stack []int
	far               meshbool.DistanceRun
}

// scan reads the facets own[lo:hi] and returns the refusal of the first that
// has one.
func (w *clearanceWorker) scan(lo, hi int) error {
	s, bound, rank, boxes, runs, budget := w.s, w.bound, w.rank, w.boxes, w.runs, w.budget
	hits, left, stack := w.hits, w.left, w.stack
	defer func() { w.hits, w.left, w.stack = hits, left, stack }()
	for k := lo; k < hi; k++ {
		i := w.own[k]
		hits, stack = w.tree.AppendOverlaps(hits[:0], stack, boxes[i])
		keep := hits[:0]
		for _, j := range hits {
			// A rebuilt j with an earlier place read the pair already. i itself has the next one, and shares its vertices.
			read := rank[j] != 0 && rank[j] <= k && (bound[i] == bound[j] || s.pad(bound, i, j) == s.pad(bound, j, i))
			if !read && !s.shares(i, j) {
				keep = append(keep, j)
			}
		}
		hits = keep
		if len(hits) == 0 {
			continue
		}
		// joined is the pad of the walk from i that left has been read against.
		joined := s.pad(bound, i, slices.MinFunc(hits, func(a, b int) int { return cmp.Compare(bound[a], bound[b]) }))
		if err := runs.join(budget, i, joined); err != nil {
			return err
		}
		left = left[:0]
		for _, j := range hits {
			if runs.joined(j) {
				continue
			}
			if err := budget.Step(); err != nil {
				return err
			}
			if !w.far.Exceeds(s.corners(i), s.corners(j), s.pad(bound, i, j)) {
				left = append(left, j)
			}
		}
		// A facet joined to i within one pad is joined within every larger one.
		slices.Sort(left)
		slices.SortStableFunc(left, func(a, b int) int { return cmp.Compare(bound[a], bound[b]) })
		for next := left; len(next) > 0; {
			j := next[0]
			pad := s.pad(bound, i, j)
			if pad > joined {
				joined = pad
				if err := runs.join(budget, i, pad); err != nil {
					return err
				}
				next = slices.DeleteFunc(next, runs.joined)
				continue
			}
			// The two may join on j's side only: where a narrow facet between them
			// meets i at a sharp corner, i's end lies within pad of j and j's does
			// not lie within pad of i.
			if err := runs.join(budget, j, pad); err != nil {
				return err
			}
			if !runs.joined(i) {
				return fmt.Errorf("%w: the held bounds cannot show that %s clears another facet of the body at %v",
					decaderr.ErrUnsupported, s.subject(i), s.verts[s.tris[j][0]])
			}
			next = next[1:]
		}
	}
	return nil
}

// pad is how far apart facets i and j may lie and still touch within their
// bounds.
func (s *contactScan) pad(bound []float64, i, j int) float64 {
	return proofbound.AbsSumUpper(bound[i], bound[j], s.slack)
}

func (s *contactScan) shares(i, j int) bool {
	b := s.tris[j]
	return slices.ContainsFunc(s.tris[i][:], func(v int) bool { return v == b[0] || v == b[1] || v == b[2] })
}

// meshRuns walks the scanned mesh from one facet at a time. Each mark holds the
// round of the walk that set it, so a walk reads only its own marks and the next
// one clears nothing.
type meshRuns struct {
	s    *contactScan
	held []facetBox
	// at lists the facets on each vertex: at[start[v]:start[v+1]].
	start, at []int
	facet     []int
	// read and within hold the answer for each vertex the walk has tested.
	read   []int
	within []bool
	front  []int
	round  int
}

// newMeshRuns returns the runs of the scanned mesh without marks. Each walker
// takes its own from fork.
func newMeshRuns(s *contactScan, held []facetBox) *meshRuns {
	m := &meshRuns{
		s: s, held: held, start: make([]int, len(s.verts)+1), at: make([]int, 3*len(s.tris)),
	}
	for _, t := range s.tris {
		for _, v := range t {
			m.start[v+1]++
		}
	}
	for v := range s.verts {
		m.start[v+1] += m.start[v]
	}
	end := slices.Clone(m.start)
	for i, t := range s.tris {
		for _, v := range t {
			m.at[end[v]] = i
			end[v]++
		}
	}
	return m
}

// fork is m with new marks.
func (m *meshRuns) fork() *meshRuns {
	return &meshRuns{
		s: m.s, held: m.held, start: m.start, at: m.at,
		facet: make([]int, len(m.s.tris)), read: make([]int, len(m.s.verts)), within: make([]bool, len(m.s.verts)),
	}
}

func (m *meshRuns) around(v int) []int { return m.at[m.start[v]:m.start[v+1]] }

// joined reports whether the last walk reached facet j.
func (m *meshRuns) joined(j int) bool { return m.facet[j] == m.round }

func (m *meshRuns) add(j int) {
	if !m.joined(j) {
		m.facet[j] = m.round
		m.front = append(m.front, j)
	}
}

// join marks the facets that a run of facets joins to facet i within pad of i.
// Two facets of a run share a vertex, or an edge, that comes within pad of i:
// the part of a facet that lies within pad of i is convex, so the run then stays
// within pad throughout. A vertex or an edge farther off joins nothing, however
// the mesh runs on from there.
func (m *meshRuns) join(budget *proofbound.WorkBudget, i int, pad float64) error {
	s := m.s
	m.round++
	m.front = m.front[:0]
	f := s.corners(i)
	// The readings are lengths between points of the mesh, so they fall short of
	// the distance by rounding alone. A box that misses reach lies farther than
	// pad from i, which spares the reading.
	near := func(d float64) bool { return proofbound.AbsSumUpper(d, s.slack) <= pad }
	reach := m.held[i].grown(pad)
	reaches := func(v int) bool {
		if m.read[v] != m.round {
			p := s.verts[v]
			m.read[v] = m.round
			m.within[v] = slices.Contains(s.tris[i][:], v) ||
				reach.meets(facetBox{lo: p, hi: p}) && near(pointReach(p, f))
		}
		return m.within[v]
	}
	for _, v := range s.tris[i] {
		for _, o := range m.around(v) {
			m.add(o)
		}
	}
	for len(m.front) > 0 {
		at := m.front[len(m.front)-1]
		m.front = m.front[:len(m.front)-1]
		if err := budget.Step(); err != nil {
			return err
		}
		t := s.tris[at]
		for k, a := range t {
			if reaches(a) {
				for _, o := range m.around(a) {
					m.add(o)
				}
				continue
			}
			b := t[(k+1)%3]
			if reaches(b) || !reach.meets(segmentBox(s.verts[a], s.verts[b])) ||
				!near(edgeReach(s.verts[a], s.verts[b], f)) {
				continue
			}
			for _, o := range m.around(a) {
				if slices.Contains(s.tris[o][:], b) {
					m.add(o)
				}
			}
		}
	}
	return nil
}

func (s *contactScan) corners(i int) [3]r3.Vec {
	t := s.tris[i]
	return [3]r3.Vec{s.verts[t[0]], s.verts[t[1]], s.verts[t[2]]}
}

// pointReach is the length from p to a point of triangle t: the float foot of p
// where it lies in t, or the nearest point of an edge. Apart from rounding it is
// never below the distance, however thin t is.
func pointReach(p r3.Vec, t [3]r3.Vec) float64 {
	best := min(distToSegment(p, t[0], t[1]), distToSegment(p, t[1], t[2]), distToSegment(p, t[2], t[0]))
	u, v, w := t[1].Sub(t[0]), t[2].Sub(t[0]), p.Sub(t[0])
	uu, uv, vv, uw, vw := u.Dot(u), u.Dot(v), v.Dot(v), u.Dot(w), v.Dot(w)
	den := uu*vv - uv*uv
	x, y := (vv*uw-uv*vw)/den, (uu*vw-uv*uw)/den
	if !(den > 0 && x >= 0 && y >= 0 && x+y <= 1) {
		return best
	}
	return min(best, p.Sub(t[0].Add(u.Scale(x)).Add(v.Scale(y))).Len())
}

// edgeReach is pointReach for the nearest point of the segment ab, which does
// not cross t.
func edgeReach(a, b r3.Vec, t [3]r3.Vec) float64 {
	best := min(pointReach(a, t), pointReach(b, t))
	for k := range 3 {
		best = min(best, meshbool.SegSegDist3(a, b, t[k], t[(k+1)%3]))
	}
	return best
}
