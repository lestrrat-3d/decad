package meshthick

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// Undercuts returns, in mesh order, the triangles of a closed outward-wound mesh
// that the pull proves undercut (agent-docs/mesh-wall-survey-design.md §6). A
// triangle whose outward normal has a component along the pull must be released
// along it, and one with a component against the pull along its reverse. The
// ray from the triangle's centre in that direction leaves the surface into the
// open; a nearer triangle that it crosses from the open into material, at least
// clearance out, blocks the release, and the triangle is undercut. A triangle
// seen edge on to the pull, within edgeOn of square to it, casts no ray, and a
// blocking triangle must be crossed more squarely than edgeOn too. pull must be
// a unit vector.
//
// The test finds blocked triangles and cannot show a triangle free: only the
// triangle's centre is sampled. clearance should cover the mesh's displacement
// bound twice, so a hit is not the mesh's own approximation of the triangle's
// neighbours.
func Undercuts(budget *proofbound.WorkBudget, t *Tree, pull r3.Vec, clearance float64) ([]int, error) {
	return UndercutsOfMoved(budget, t, pull, clearance, 0)
}

// UndercutsOfMoved is Undercuts for a body whose points may each lie up to shift from those of the mesh. A blocking
// triangle then counts only where the ray both leaves its own triangle and meets the blocking one so far inside their
// edges that no such shift, and no rounding of the ray, takes it past one. The ray from a triangle's centre often meets
// the edge two triangles of a flat face share, so three more points are tried.
func UndercutsOfMoved(budget *proofbound.WorkBudget, t *Tree, pull r3.Vec, clearance, shift float64) ([]int, error) {
	return t.undercuts(budget, pull, clearance, shift, true)
}

// UndercutsInside is UndercutsOfMoved for a mesh that stands for the body to within shift, asking less along the ray.
// The held distance has to reach clearance, which alone does not keep the two crossings in order on slanted faces. A
// surface within shift of a triangle whose normal makes cosine c with the ray crosses the ray within shift/c of the
// triangle's plane, so the distance must also exceed that for both triangles. Twice the sum is asked, for rounding.
func UndercutsInside(budget *proofbound.WorkBudget, t *Tree, pull r3.Vec, clearance, shift float64) ([]int, error) {
	return t.undercuts(budget, pull, clearance, shift, false)
}

func (t *Tree) undercuts(budget *proofbound.WorkBudget, pull r3.Vec, clearance, shift float64, along bool) ([]int, error) {
	if t.Empty() {
		return nil, nil
	}
	var blocked []int
	for i, tri := range t.tris {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		a, b, c := t.verts[tri[0]], t.verts[tri[1]], t.verts[tri[2]]
		normal, ok := b.Sub(a).Cross(c.Sub(a)).Normalize()
		if !ok {
			continue
		}
		lean := normal.Dot(pull)
		if lean < edgeOn && lean > -edgeOn {
			continue
		}
		dir := pull
		if lean < 0 {
			dir = pull.Scale(-1)
		}
		centre := a.Add(b).Add(c).Scale(1.0 / 3)
		origins := [4]r3.Vec{centre, a.Add(centre).Scale(0.5), b.Add(centre).Scale(0.5), c.Add(centre).Scale(0.5)}
		for k, origin := range origins {
			if k > 0 && shift == 0 {
				break
			}
			dist, by, hit, err := t.nearestHit(budget, origin, dir, i, clearance, math.Inf(1), Entering)
			if err != nil {
				return nil, err
			}
			if hit && (shift == 0 || t.wellInside(origin, dir, i, by, dist, clearance, shift, along)) {
				blocked = append(blocked, i)
				break
			}
		}
	}
	return blocked, nil
}

// wellInside reports whether the ray still leaves triangle from and meets triangle i when the corners of both each move
// by up to shift, and, where along is set, whether it still meets it beyond clearance.
func (t *Tree) wellInside(origin, dir r3.Vec, from, i int, dist, clearance, shift float64, along bool) bool {
	left, okFrom := t.roomAt(origin, dir, from, shift)
	met, okMet := t.roomAt(origin.Add(dir.Scale(dist)), dir, i, shift)
	if !along {
		// A reach is four times shift and rounding over the cosine; half of it is twice the travel along the ray.
		// nearestHit has already held dist to clearance.
		return okFrom && okMet && dist > (left+met)/2
	}
	return okFrom && okMet && dist-left-met > clearance
}

// roomAt reports whether a line along dir that passes at, a rounded point of triangle i's plane, meets triangle i farther
// inside its edges than reach, which it returns. In the triangle's plane, and along the line, a shift of the corners moves
// the meeting point by at most the shift over the cosine between line and normal, and the rounding of at, some units in
// the last place of the coordinates, does the same. reach is four times both, which covers the turn of the plane and
// the rounding of this reading too.
func (t *Tree) roomAt(at, dir r3.Vec, i int, shift float64) (reach float64, ok bool) {
	n, far := t.normals[i], 0.0
	for _, p := range [4]r3.Vec{at, t.verts[t.tris[i][0]], t.verts[t.tris[i][1]], t.verts[t.tris[i][2]]} {
		far = max(far, math.Abs(p.X), math.Abs(p.Y), math.Abs(p.Z))
	}
	reach = 4 * (shift + 0x1p-49*far) / math.Abs(n.Dot(dir))
	for k := range 3 {
		a, b := t.verts[t.tris[i][k]], t.verts[t.tris[i][(k+1)%3]]
		edge := b.Sub(a)
		if !(n.Dot(edge.Cross(at.Sub(a))) > reach*edge.Len()) {
			return reach, false
		}
	}
	return reach, true
}
