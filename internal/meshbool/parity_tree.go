package meshbool

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
)

// treeParity answers as MeshParityAllContext does, errors too, for a point with float coordinates, over a tree whose boxes
// hold pm's facets. It reads only the facets whose boxes meet a line, and fills nothing: any number of callers may share pm
// and tree, and a caller with few points pays for no index.
//
// p lies on a facet, or a line crosses it, only where p projects into the facet's triangle along the line. The three signs
// around a projected triangle add up to its area. So they differ where p projects outside it, and are all 0 where the
// triangle projects to a line through p, which is ambiguous like any other 0. Such a facet may lie anywhere along its line,
// away from p, so edgeOn holds those lines (edgeOnLines). Any facet is ambiguous on either side of p, so the whole line
// through p is read, and the ray the other way is ambiguous too. The scan of the facets in order ends at the first that is
// ambiguous or holds p, so the least of them says which it is.
func treeParity(ctx context.Context, p r3.Vec, tree *BoxTree, pm *ParityMesh, edgeOn *[3]edgeOnLines) (inside, onBoundary bool, _ error) {
	at := [3]float64{p.X, p.Y, p.Z}
	for axis := range 3 {
		u, v := (axis+1)%3, (axis+2)%3
		from, to := at, at
		from[axis], to[axis] = math.Inf(-1), math.Inf(1)
		crossings, first, on := 0, edgeOn[axis].first(at[u], at[v], len(pm.Tris)), false
		line := [2]r3.Vec{{X: from[0], Y: from[1], Z: from[2]}, {X: to[0], Y: to[1], Z: to[2]}}
		_, err := tree.anyOverlap(line, ctx.Err, func(t int) bool {
			tri := pm.Tris[t]
			a, b, c := pm.Verts[tri[0]], pm.Verts[tri[1]], pm.Verts[tri[2]]
			au, av, bu, bv, cu, cv := CoordOf(a, u), CoordOf(a, v), CoordOf(b, u), CoordOf(b, v), CoordOf(c, u), CoordOf(c, v)
			s1 := projectedSign(au, av, bu, bv, at[u], at[v])
			s2 := projectedSign(bu, bv, cu, cv, at[u], at[v])
			if s1*s2 < 0 {
				return false
			}
			s3 := projectedSign(cu, cv, au, av, at[u], at[v])
			if min(s1, s2, s3) < 0 && max(s1, s2, s3) > 0 {
				return false
			}
			// The facet's normal points along the axis as s1 says, so p lies before the facet where it is on the other side.
			side := 0
			ambiguous := s1 == 0 || s2 == 0 || s3 == 0
			if !ambiguous {
				side = proof.OrientSign(a, b, c, p)
			}
			switch {
			case side == 0 && t < first:
				first, on = t, !ambiguous
			case side != 0 && side != s1:
				crossings++
			}
			return false
		})
		if err != nil || on {
			return false, on && err == nil, err
		}
		if first == len(pm.Tris) {
			return crossings%2 == 1, false, nil
		}
	}
	inside, onBoundary, decided, err := pm.obliqueParity(ctx, proof.XptOf(p), len(pm.Tris), func(i int) int { return i })
	if err != nil || decided {
		return inside, onBoundary, err
	}
	return false, false, fmt.Errorf(`%w: every parity ray was ambiguous`, decaderr.ErrBooleanFailed)
}

// edgeOnLines are the lines that the facets edge-on to one axis project to, each with the first facet on it.
type edgeOnLines struct {
	flat, upright map[float64]int // by the one v or u
	slanted       map[[4]float64]int
}

// first is the first facet whose line passes through (pu, pv), or none.
func (l *edgeOnLines) first(pu, pv float64, none int) int {
	if t, ok := l.flat[pv]; ok {
		none = min(none, t)
	}
	if t, ok := l.upright[pu]; ok {
		none = min(none, t)
	}
	for s, t := range l.slanted {
		if t < none && projectedSign(s[0], s[1], s[2], s[3], pu, pv) == 0 {
			none = t
		}
	}
	return none
}

// edgeOn lists the edge-on facets of each axis, for a mesh of which indexesAll holds.
func (pm *ParityMesh) edgeOn() *[3]edgeOnLines {
	var out [3]edgeOnLines
	for axis := range out {
		u, v := (axis+1)%3, (axis+2)%3
		l := edgeOnLines{map[float64]int{}, map[float64]int{}, map[[4]float64]int{}}
		for t, tri := range pm.Tris {
			a, b, c := pm.Verts[tri[0]], pm.Verts[tri[1]], pm.Verts[tri[2]]
			au, av, bu, bv, cu, cv := CoordOf(a, u), CoordOf(a, v), CoordOf(b, u), CoordOf(b, v), CoordOf(c, u), CoordOf(c, v)
			if projectedSign(au, av, bu, bv, cu, cv) != 0 {
				continue
			}
			switch {
			case av == bv && av == cv:
				keepFirst(l.flat, av, t)
			case au == bu && au == cu:
				keepFirst(l.upright, au, t)
			default:
				keepFirst(l.slanted, parityProjectedSegmentKey(pm, tri, u, v), t)
			}
		}
		out[axis] = l
	}
	return &out
}

func keepFirst[K comparable](m map[K]int, key K, t int) {
	if _, ok := m[key]; !ok {
		m[key] = t
	}
}

// indexesAll reports that all three parity indexes are sure to build (allIndexed), without building one. Where it does not,
// they may still build.
//
// placeParityIndex refuses a facet that projects to a point, a mesh flat along an axis, more than the membership limit on
// its coarsest grid, and a coordinate, difference, slope or product outside its guards. A facet has at most one membership
// per cell. The guards hold where every coordinate is 0 or from 2^-80 to 2^60 in size:
//
//   - Differences of coordinates are 0 or from 2^-132 to 2^61, as multiples of the least unit in the last place, and so
//     slopes are 0 or from 2^-193 to 2^193.
//   - An inner cell edge is the sum of a coordinate and at least 2^-140, so it is a multiple of 2^-192. The step out of it
//     keeps a multiple of 2^-245, or is 2^-299 from 0. A run along an edge is therefore 0 or at least 2^-299, and at least
//     2^-245 where it is not from 0 to that step.
//   - A run times a slope is 0 or from 2^-492 to 2^255.
//
// The guards are 2^-300 to 2^240 for coordinates, to 2^250 for differences and runs, and 2^-600 to 2^500 for slopes and
// products.
func (pm *ParityMesh) indexesAll() bool {
	n := len(pm.Tris)
	if n < ParityIndexMinFacets || n > math.MaxInt32 {
		return false
	}
	inner := parityGridInner(n)
	for inner/2 >= parityGridMinInner {
		inner /= 2
	}
	if n > pm.membershipLimit()/((inner+2)*(inner+2)) {
		return false
	}
	least, most := pm.Verts[pm.Tris[0][0]], pm.Verts[pm.Tris[0][0]]
	for _, tri := range pm.Tris {
		a, b, c := pm.Verts[tri[0]], pm.Verts[tri[1]], pm.Verts[tri[2]]
		for _, x := range [9]float64{a.X, a.Y, a.Z, b.X, b.Y, b.Z, c.X, c.Y, c.Z} {
			if x != 0 && !(absf(x) >= 0x1p-80 && absf(x) <= 0x1p60) {
				return false
			}
		}
		x, y, z := a.X == b.X && a.X == c.X, a.Y == b.Y && a.Y == c.Y, a.Z == b.Z && a.Z == c.Z
		if x && y || y && z || z && x {
			return false
		}
		least = r3.Vec{X: min(least.X, a.X, b.X, c.X), Y: min(least.Y, a.Y, b.Y, c.Y), Z: min(least.Z, a.Z, b.Z, c.Z)}
		most = r3.Vec{X: max(most.X, a.X, b.X, c.X), Y: max(most.Y, a.Y, b.Y, c.Y), Z: max(most.Z, a.Z, b.Z, c.Z)}
	}
	return least.X < most.X && least.Y < most.Y && least.Z < most.Z
}

// projectedSign is the exact sign of (b − a) × (c − a) for finite points: by floats where their error bound allows
// (ParityAreaErrCoef), and else exactly.
func projectedSign(au, av, bu, bv, cu, cv float64) int {
	left, right := (bu-au)*(cv-av), (bv-av)*(cu-au)
	bound := ParityAreaErrCoef*(proof.Abs(left)+proof.Abs(right)) + ParityAreaFloor
	switch det := left - right; {
	case det > bound:
		return 1
	case det < -bound:
		return -1
	}
	if s, ok := projectedAreaSign(au, av, bu, bv, cu, cv); ok {
		return s
	}
	return Cross2xSign(newXP2FromFloats(au, av), newXP2FromFloats(bu, bv), newXP2FromFloats(cu, cv))
}
