package meshbool

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

const (
	// nearFlushScale is how far apart, as a fraction of the largest coordinate
	// of two facets, rounding can leave two planes that were meant to be one:
	// 256 units in the last place, which a placement and a few features stay
	// well inside.
	nearFlushScale = 0x1p-44
	// nearFlushTilt is the largest sine between the facets' normals. The corner
	// distances already make the planes agree. This drops a facet thinner than
	// the tolerance, whose corners are close to every plane through it.
	nearFlushTilt = 0x1p-10
)

// nearFlushPair is one pair of flat faces that overlap in one plane up to
// rounding: the facets of each that do, and the contacts between them.
type nearFlushPair struct {
	fis, fjs []int
	contacts []TouchContact
}

// NearFlushContact returns the contacts of the flat faces of ma and mb that
// overlap in one plane up to rounding, or nil when there are none
// (agent-docs/gap-tolerance-design.md §5.2, "Faces flush within rounding").
// flatA and flatB report whether a facet belongs to a flat face.
//
// It leaves out what the exact predicates decide: two facets in exactly one
// plane, and two exact facets (BoolMesh.Exact), whose tiny gap or crossing is
// the true one. It also leaves out two faces whose source planes separate them
// (separatedSourcePlanes), because Verify decides those as they stand. Every
// contact has zero Slack, so the shift that opens it is the shortest one.
//
// The answer only starts a shifted attempt. It states nothing about the true
// operands.
func NearFlushContact(ctx context.Context, ma, mb *BoolMesh, flatA, flatB func(facet int) bool) (*TouchContactError, error) {
	facets := make([]int, 0, len(mb.Tris))
	boxes := make([][2]r3.Vec, 0, len(mb.Tris))
	widest := 0.0
	for j, box := range mb.Boxes {
		if flatB(j) {
			facets, boxes = append(facets, j), append(boxes, box)
			widest = max(widest, boxReach(box))
		}
	}
	if len(facets) == 0 {
		return nil, ctx.Err()
	}
	tree := newQueryBoxTree(boxes)
	pairs := map[[2]int]*nearFlushPair{}
	var order []*nearFlushPair
	var near, stack []int
	for i, box := range ma.Boxes {
		if i%proofbound.WorkPollInterval == 0 {
			if err := ctx.Err(); err != nil {
				return nil, err
			}
		}
		if !flatA(i) {
			continue
		}
		near, stack = tree.appendWithin(near[:0], stack, box, nearFlushScale*max(widest, boxReach(box)))
		for _, k := range near {
			j := facets[k]
			if !nearFlush(ma, mb, i, j) {
				continue
			}
			key := [2]int{ma.Src[i], mb.Src[j]}
			pair := pairs[key]
			if pair == nil {
				pair = &nearFlushPair{}
				pairs[key] = pair
				order = append(order, pair)
			}
			pair.fis, pair.fjs = append(pair.fis, i), append(pair.fjs, j)
			if exactlyCoplanar(ma, mb, i, j) {
				continue
			}
			if len(pair.contacts) < maxTouchContacts {
				c := coplanarContactOf(ma, mb, i, j)
				c.Slack = 0
				pair.contacts = append(pair.contacts, c)
			}
		}
	}
	budget := proofbound.NewWorkBudget(ctx)
	var contacts []TouchContact
	for _, pair := range order {
		if len(pair.contacts) == 0 {
			continue
		}
		apart, err := separatedSourcePlanes(budget, ma, sortedUnique(pair.fis), mb, sortedUnique(pair.fjs))
		if err != nil {
			return nil, err
		}
		if apart {
			continue
		}
		// Every pair is named at least once, so no flush face keeps a skin (coplanarFacePairs).
		take := max(1, min(len(pair.contacts), maxTouchContacts-len(contacts)))
		contacts = append(contacts, pair.contacts[:take]...)
	}
	if len(contacts) == 0 {
		return nil, nil //nolint:nilnil // no contact is an answer, not an error
	}
	return &TouchContactError{What: TouchCoplanar, Contacts: contacts}, nil
}

// nearFlush reports whether facets i of ma and j of mb, not both exact, overlap
// in one plane up to rounding.
func nearFlush(ma, mb *BoolMesh, i, j int) bool {
	if ma.Exact != nil && mb.Exact != nil && ma.Exact[i] && mb.Exact[j] {
		return false
	}
	ma.PrepareFloatNormal(i)
	mb.PrepareFloatNormal(j)
	na, okA := ma.Fnorms[i].Normalize()
	nb, okB := mb.Fnorms[j].Normalize()
	if !okA || !okB || !(na.Cross(nb).Len() <= nearFlushTilt) {
		return false
	}
	ta, tb := TriCorners(ma, i), TriCorners(mb, j)
	tol := nearFlushScale * max(boxReach(ma.Boxes[i]), boxReach(mb.Boxes[j]))
	// The plane of a thin facet is badly known, so one facet lying in the plane of the other is enough.
	if !(offPlaneOf(ta[0], na, tb) <= tol) && !(offPlaneOf(tb[0], nb, ta) <= tol) {
		return false
	}
	return trianglesOverlap(ta, tb, na, tol)
}

// boxReach is the largest coordinate magnitude in box.
func boxReach(box [2]r3.Vec) float64 {
	return max(math.Abs(box[0].X), math.Abs(box[0].Y), math.Abs(box[0].Z),
		math.Abs(box[1].X), math.Abs(box[1].Y), math.Abs(box[1].Z))
}

// offPlaneOf is the largest distance of a corner of t from the plane through o
// with unit normal n.
func offPlaneOf(o, n r3.Vec, t [3]r3.Vec) float64 {
	off := 0.0
	for _, v := range t {
		off = max(off, math.Abs(v.Sub(o).Dot(n)))
	}
	return off
}

// trianglesOverlap reports whether two triangles in the plane with unit normal n
// overlap by more than tol across every edge of both, so facets that only share
// an edge or a corner do not count.
func trianglesOverlap(ta, tb [3]r3.Vec, n r3.Vec, tol float64) bool {
	for _, t := range [2][3]r3.Vec{ta, tb} {
		for k := range t {
			axis, ok := t[(k+1)%3].Sub(t[k]).Cross(n).Normalize()
			if !ok {
				return false
			}
			loA, hiA := spanAlong(axis, t[k], ta)
			loB, hiB := spanAlong(axis, t[k], tb)
			if !(min(hiA, hiB)-max(loA, loB) > tol) {
				return false
			}
		}
	}
	return true
}

// spanAlong is the range of t's corners along axis, measured from o.
func spanAlong(axis, o r3.Vec, t [3]r3.Vec) (float64, float64) {
	lo, hi := math.Inf(1), math.Inf(-1)
	for _, v := range t {
		s := v.Sub(o).Dot(axis)
		lo, hi = min(lo, s), max(hi, s)
	}
	return lo, hi
}

// exactlyCoplanar reports whether every corner of facet j of mb lies in the
// plane of facet i of ma.
func exactlyCoplanar(ma, mb *BoolMesh, i, j int) bool {
	o := ma.Xverts[ma.Tris[i][0]]
	for _, v := range mb.Tris[j] {
		if proof.XdotSign(ma.Norms[i], proof.Xsub(mb.Xverts[v], o)) != 0 {
			return false
		}
	}
	return true
}

func sortedUnique(facets []int) []int {
	slices.Sort(facets)
	return slices.Compact(facets)
}
