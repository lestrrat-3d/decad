package meshbool

import (
	"math"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

// flatRegionDirTol is how far from a region plane a float unit direction may
// point and still count as lying in it: |u·n| ≤ flatRegionDirTol.
const flatRegionDirTol = 1e-12

// flatRegionDirs returns the reach directions of v that lie in every flat
// region plane at v, and whether v has any such plane (agent-docs/gap-tolerance-design.md §5.1 step 3a). A facet incident
// to v lies in a flat region when another facet sharing one of its corners lies
// exactly in its plane. Where two or more distinct region planes meet at v, the
// crossing line of two of them joins the list when it lies in every other one.
// With no region plane at v it returns dirs and false.
func (e *heldEmbedding) flatRegionDirs(v int, dirs []r3.Vec) ([]r3.Vec, bool, error) {
	var planes []int
	var normals []r3.Vec
	for _, f := range e.inc[v] {
		flat, err := e.inFlatRegion(f)
		if err != nil {
			return nil, false, err
		}
		if !flat {
			continue
		}
		dup := false
		for _, g := range planes {
			same, err := e.coplanarFacets(g, f)
			if err != nil {
				return nil, false, err
			}
			if same {
				dup = true
				break
			}
		}
		if dup {
			continue
		}
		n, ok := e.facetUnitNormal(f)
		if !ok {
			// A facet too thin for its normal to round to a unit vector gives
			// no plane a float direction can be tested against; it limits
			// nothing, as without step 3a.
			continue
		}
		planes = append(planes, f)
		normals = append(normals, n)
	}
	if len(planes) == 0 {
		return dirs, false, nil
	}
	inAll := func(u r3.Vec) bool {
		for _, n := range normals {
			if math.Abs(u.Dot(n)) > flatRegionDirTol {
				return false
			}
		}
		return true
	}
	var out []r3.Vec
	for _, u := range dirs {
		if inAll(u) {
			out = append(out, u)
		}
	}
	if len(normals) >= 2 {
		for j := 1; j < len(normals); j++ {
			line, ok := normals[0].Cross(normals[j]).Normalize()
			if !ok {
				continue
			}
			if inAll(line) {
				out = append(out, line, line.Scale(-1))
			}
			break
		}
	}
	return out, true, nil
}

// inFlatRegion reports whether a facet sharing a corner with f lies exactly in
// f's plane. A facet whose exact corners are collinear has no plane.
func (e *heldEmbedding) inFlatRegion(f int) (bool, error) {
	if exactCollinear(e.h.Exact, e.h.Tris[f]) {
		return false, nil
	}
	for _, c := range e.h.Tris[f] {
		for _, g := range e.inc[c] {
			if g == f || exactCollinear(e.h.Exact, e.h.Tris[g]) {
				continue
			}
			same, err := e.coplanarFacets(f, g)
			if err != nil {
				return false, err
			}
			if same {
				return true, nil
			}
		}
	}
	return false, nil
}

// coplanarFacets reports whether every corner of g lies exactly in the plane
// of f's exact corners. f must not be collinear.
func (e *heldEmbedding) coplanarFacets(f, g int) (bool, error) {
	t := e.h.Tris[f]
	a, b, c := e.h.Exact[t[0]], e.h.Exact[t[1]], e.h.Exact[t[2]]
	for _, w := range e.h.Tris[g] {
		if err := e.budget.Step(); err != nil {
			return false, err
		}
		if proof.OrientSignExact(a, b, c, e.h.Exact[w]) != 0 {
			return false, nil
		}
	}
	return true, nil
}

// facetUnitNormal is the float unit normal of f's exact corners.
func (e *heldEmbedding) facetUnitNormal(f int) (r3.Vec, bool) {
	t := e.h.Tris[f]
	a, b, c := e.h.Exact[t[0]].Vec(), e.h.Exact[t[1]].Vec(), e.h.Exact[t[2]].Vec()
	return b.Sub(a).Cross(c.Sub(a)).Normalize()
}

// exactCollinear reports whether a facet's three exact corners lie on one line.
func exactCollinear(exact []proof.Xpt, t [3]int) bool {
	ax, ay, az := proof.XhpRat(proof.Xhp(exact[t[0]]))
	bx, by, bz := proof.XhpRat(proof.Xhp(exact[t[1]]))
	cx, cy, cz := proof.XhpRat(proof.Xhp(exact[t[2]]))
	sub := func(p, q *big.Rat) *big.Rat { return new(big.Rat).Sub(p, q) }
	ux, uy, uz := sub(bx, ax), sub(by, ay), sub(bz, az)
	vx, vy, vz := sub(cx, ax), sub(cy, ay), sub(cz, az)
	cross := func(p, q, r, s *big.Rat) *big.Rat {
		return new(big.Rat).Sub(new(big.Rat).Mul(p, q), new(big.Rat).Mul(r, s))
	}
	return cross(uy, vz, uz, vy).Sign() == 0 && cross(uz, vx, ux, vz).Sign() == 0 && cross(ux, vy, uy, vx).Sign() == 0
}

// flatFirst lists the in-region directions, then every other direction of
// dirs, so a step tries the moves that stay in the region before the rest.
func flatFirst(flat, dirs []r3.Vec) []r3.Vec {
	out := slices.Clone(flat)
	for _, u := range dirs {
		if !slices.Contains(flat, u) {
			out = append(out, u)
		}
	}
	return out
}
