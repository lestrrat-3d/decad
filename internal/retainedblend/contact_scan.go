package retainedblend

import (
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
//   - No blend facet has another part of the mesh within the two facets' held
//     bounds (nearBlend).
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
	// slack covers the rounding of a float distance between two facets.
	slack float64
}

func (s *contactScan) blend(i int) bool { return s.src[i] >= s.groups }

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
	return s.nearBlend(ctx)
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
	what, where := "a face the blend rebuilds", s.verts[s.tris[at][0]]
	if s.blend(at) {
		what = "the blend"
	}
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

// nearBlend refuses when the held bounds cannot show that the blend clears the
// rest of the body: a facet j lies within pad of a blend facet i, their two
// bounds together, and the mesh within pad of i does not join the two through
// shared vertices. Facets around a shared vertex or edge are joined, so only a
// separate part of the boundary refuses. It runs on a mesh with no contact,
// where the distance of two facets is reached at an edge or a corner.
func (s *contactScan) nearBlend(ctx context.Context) error {
	held := make([]facetBox, len(s.tris))
	boxes := make([]facetBox, len(s.tris))
	bound := make([]float64, len(s.tris))
	for i, t := range s.tris {
		held[i] = boxOf(s.verts, t)
		bound[i] = max(s.beta[t[0]], s.beta[t[1]], s.beta[t[2]])
		boxes[i] = held[i].grown(proofbound.AbsSumUpper(bound[i], s.slack))
	}
	var own []int
	var ownBoxes []facetBox
	for i := range s.tris {
		if s.blend(i) {
			own = append(own, i)
			ownBoxes = append(ownBoxes, boxes[i])
		}
	}
	if len(own) == 0 {
		return nil
	}
	budget := proofbound.NewWorkBudget(ctx)
	grid := newBoxGrid(ownBoxes)
	// near[k] holds the facets within the two bounds of blend facet own[k], and
	// the facets that share a vertex with it.
	near := make([][]int, len(own))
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
			if s.shares(i, j) || s.distance(i, j) <= s.pad(bound, i, j) {
				near[k] = append(near[k], j)
			}
		}
	}
	// all is the grid of every held facet, built when a run through near alone
	// leaves a facet unjoined: a facet of a small bound between the two may lie
	// farther from i than the two bounds that made j near.
	var all *boxGrid
	for k, i := range own {
		for _, j := range s.unjoined(i, near[k]) {
			if all == nil {
				all = newBoxGrid(held)
			}
			pad := s.pad(bound, i, j)
			b := held[i].grown(pad)
			var links []int
			hits = all.near(b, hits[:0])
			for _, m := range hits {
				if err := budget.Step(); err != nil {
					return err
				}
				if m != i && b.meets(held[m]) && (s.shares(i, m) || s.distance(i, m) <= pad) {
					links = append(links, m)
				}
			}
			if slices.Contains(s.unjoined(i, links), j) {
				return fmt.Errorf("%w: the held bounds cannot show that the blend clears another facet of the body at %v",
					decaderr.ErrUnsupported, s.verts[s.tris[j][0]])
			}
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

// unjoined returns the facets of near that no run of shared vertices within
// near joins to facet i.
func (s *contactScan) unjoined(i int, near []int) []int {
	left := slices.Clone(near)
	for front := []int{i}; len(front) > 0 && len(left) > 0; {
		at := front[len(front)-1]
		front = front[:len(front)-1]
		left = slices.DeleteFunc(left, func(j int) bool {
			if !s.shares(at, j) {
				return false
			}
			front = append(front, j)
			return true
		})
	}
	return left
}

// distance is the float distance between facets i and j, which do not meet.
func (s *contactScan) distance(i, j int) float64 {
	a, b := s.corners(i), s.corners(j)
	best := math.Inf(1)
	for k := range 3 {
		best = min(best, faceDistance(a[k], b), faceDistance(b[k], a))
		for l := range 3 {
			best = min(best, segmentDistance(a[k], a[(k+1)%3], b[l], b[(l+1)%3]))
		}
	}
	return best
}

func (s *contactScan) corners(i int) [3]r3.Vec {
	t := s.tris[i]
	return [3]r3.Vec{s.verts[t[0]], s.verts[t[1]], s.verts[t[2]]}
}

// faceDistance is the distance from p to the plane of triangle t where the
// foot lies inside t, else +Inf: an edge of t is then nearer than its inside.
func faceDistance(p r3.Vec, t [3]r3.Vec) float64 {
	n, ok := t[1].Sub(t[0]).Cross(t[2].Sub(t[0])).Normalize()
	if !ok {
		return math.Inf(1)
	}
	for k := range 3 {
		if t[(k+1)%3].Sub(t[k]).Cross(p.Sub(t[k])).Dot(n) < 0 {
			return math.Inf(1)
		}
	}
	return math.Abs(p.Sub(t[0]).Dot(n))
}
