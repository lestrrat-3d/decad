package retainedblend

import (
	"cmp"
	"context"
	"fmt"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/meshbool"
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
// the mesh within pad of j joins the two (separate). Facets around a shared
// vertex or edge are joined, so only a separate part of the boundary refuses. It
// runs on a mesh with no contact.
func (s *contactScan) clearance(ctx context.Context) error {
	held := make([]facetBox, len(s.tris))
	boxes := make([]facetBox, len(s.tris))
	bound := make([]float64, len(s.tris))
	var own []int
	for i, t := range s.tris {
		held[i] = boxOf(s.verts, t)
		bound[i] = max(s.beta[t[0]], s.beta[t[1]], s.beta[t[2]])
		boxes[i] = held[i].grown(proofbound.AbsSumUpper(bound[i], s.slack))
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
	ownBoxes := make([]facetBox, len(own))
	for k, i := range own {
		ownBoxes[k] = boxes[i]
	}
	budget := proofbound.NewWorkBudget(ctx)
	grid := newBoxGrid(ownBoxes)
	// near[k] holds the facets not proven clear of rebuilt facet own[k], and the
	// facets that share a vertex with it. apart[k] counts those that share none.
	near := make([][]int, len(own))
	apart := make([]int, len(own))
	var hits []int
	for j, b := range boxes {
		hits = grid.near(b, hits[:0])
		for _, k := range hits {
			i := own[k]
			if i == j || !b.meets(ownBoxes[k]) {
				continue
			}
			if err := budget.Step(); err != nil {
				return err
			}
			shares := s.shares(i, j)
			if !shares && meshbool.TriTriDistanceExceeds(s.corners(i), s.corners(j), s.pad(bound, i, j)) {
				continue
			}
			near[k] = append(near[k], j)
			if !shares {
				apart[k]++
			}
		}
	}
	// all is the grid of every held facet, built when a run through near alone
	// leaves a facet separate: a facet of a small bound between the two may lie
	// farther from i than its own pad.
	var all *boxGrid
	for k, i := range own {
		if apart[k] == 0 {
			continue
		}
		left := make([]int, 0, apart[k])
		for _, j := range near[k] {
			if !s.shares(i, j) {
				left = append(left, j)
			}
		}
		// A facet joined to i within one pad is joined within every larger one.
		slices.SortStableFunc(left, func(a, b int) int { return cmp.Compare(bound[a], bound[b]) })
		for len(left) > 0 {
			j := left[0]
			pad := s.pad(bound, i, j)
			var err error
			if left, err = s.separate(budget, i, pad, near[k], left); err != nil {
				return err
			}
			if !slices.Contains(left, j) {
				continue
			}
			if all == nil {
				all = newBoxGrid(held)
			}
			around := func(f int) []int {
				b := held[f].grown(pad)
				return slices.DeleteFunc(all.near(b, nil), func(m int) bool { return m == f || !b.meets(held[m]) })
			}
			if left, err = s.separate(budget, i, pad, around(i), left); err != nil {
				return err
			}
			if !slices.Contains(left, j) {
				continue
			}
			// The two may join on j's side only: where a narrow facet between them
			// meets i at a sharp corner, i's end lies within pad of j and j's does
			// not lie within pad of i.
			back, err := s.separate(budget, j, pad, around(j), []int{i})
			if err != nil {
				return err
			}
			if len(back) > 0 {
				return fmt.Errorf("%w: the held bounds cannot show that %s clears another facet of the body at %v",
					decaderr.ErrUnsupported, s.subject(i), s.verts[s.tris[j][0]])
			}
			left = left[1:]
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
	return len(sharedVerts(s.tris[i], s.tris[j])) > 0
}

// separate returns the facets of left that no run of facets of links joins to
// facet i within pad of i. Two facets of a run share a vertex, or an edge, that
// comes within pad of i: the part of a facet that lies within pad of i is
// convex, so the run then stays within pad throughout. A vertex or an edge
// farther off joins nothing, however the mesh runs on from there.
func (s *contactScan) separate(budget *proofbound.WorkBudget, i int, pad float64, links, left []int) ([]int, error) {
	at := map[int][]int{}
	for _, m := range links {
		for _, v := range s.tris[m] {
			at[v] = append(at[v], m)
		}
	}
	f := s.corners(i)
	// The readings are lengths between points of the mesh, so they fall short of
	// the distance by rounding alone.
	within := func(d float64) bool { return proofbound.AbsSumUpper(d, s.slack) <= pad }
	joined := map[int]struct{}{}
	var front []int
	join := func(ms []int) {
		for _, m := range ms {
			if _, ok := joined[m]; !ok {
				joined[m] = struct{}{}
				front = append(front, m)
			}
		}
	}
	for _, v := range s.tris[i] {
		join(at[v])
	}
	// reach holds the answer for each vertex read so far.
	reach := map[int]bool{}
	reaches := func(v int) bool {
		r, ok := reach[v]
		if !ok {
			r = slices.Contains(s.tris[i][:], v) || within(pointReach(s.verts[v], f))
			reach[v] = r
		}
		return r
	}
	for len(front) > 0 {
		m := front[len(front)-1]
		front = front[:len(front)-1]
		if err := budget.Step(); err != nil {
			return nil, err
		}
		t := s.tris[m]
		for k, a := range t {
			if reaches(a) {
				join(at[a])
				continue
			}
			b := t[(k+1)%3]
			if reaches(b) || !within(edgeReach(s.verts[a], s.verts[b], f)) {
				continue
			}
			for _, o := range at[a] {
				if slices.Contains(s.tris[o][:], b) {
					join([]int{o})
				}
			}
		}
	}
	return slices.DeleteFunc(left, func(j int) bool {
		_, ok := joined[j]
		return ok
	}), nil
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
