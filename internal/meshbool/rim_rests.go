package meshbool

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// restsOn reports that a corner on a crease that runs along the other operand is within its segments' bound of a point
// where the two true boundaries meet, because the true crease lies on the other's surface from end to end
// (agent-docs/faceted-vertex-bounds-design.md §3.2.1, *Resting creases*). The held crease through p stands for the true
// one, so a true point x of it is within the bound w of the crease's ends. The crease is a circle of the other's torus
// tube, lies with a face of its own on the other's cylinder, or is a circle of its operand's record in the other's
// exact plane, so x is on that surface. It is on the true face too:
// only facets of that face come near p, so its rim is farther away than the way over the surface from x to a point of
// the face.
func restsOn(pair [2]*cornerMesh, segs []rimSegment, p *rimPoint, faces [2][]int) bool {
	if pair[0].bm.StatedSurfaceOf == nil || pair[1].bm.StatedSurfaceOf == nil {
		return false
	}
	for k, m := range pair {
		other := pair[1-k]
		if len(faces[k]) != 2 || len(faces[1-k]) != 1 {
			continue
		}
		c, ok := m.creaseAt(segs, p, k)
		if !ok {
			continue
		}
		at := segs[p.segs[0]].facet[1-k]
		on, s, t := other.bm.StatedSurfaceOf(at), m.bm.StatedSurfaceOf(c.facets[0]), m.bm.StatedSurfaceOf(c.facets[1])
		// The other's surface is nowhere more curved than 1/thin. Two points of it closer than thin are joined over it by a
		// way under twice as long.
		var thin float64
		switch {
		case on.Torus != nil && circleOfTube(s, t, on.Torus):
			thin = min(on.Torus.Minor, on.Torus.Major-on.Torus.Minor)
		case on.Cylinder != nil && (on.same(s) || on.same(t)):
			// One of the crease's own faces lies on the other's cylinder, and the crease with it.
			thin = on.Cylinder.Radius
		case other.bm.creaseInPlane(at, m.bm, c):
			thin = math.Inf(1)
		default:
			continue
		}
		w := max(m.bm.VertexBound[c.a], m.bm.VertexBound[c.b])
		if !(w <= p.rim) {
			continue
		}
		d := 0.0
		for _, s := range p.segs {
			d = max(d, other.bm.FacetBound[segs[s].facet[1-k]])
		}
		reach := proofbound.AbsSumUpper(4*w, 4*d, cornerSlack*largestCoordinate(p.at))
		if !(reach < thin) {
			continue
		}
		if !slices.ContainsFunc(other.near(p.at, reach), func(f int) bool { return other.bm.trueFace(f) != other.bm.trueFace(at) }) {
			return true
		}
	}
	return false
}

// creaseInPlane reports that the true crease c of operand m lies in the exact plane under facet at of bm.
func (bm *BoolMesh) creaseInPlane(at int, m *BoolMesh, c crease) bool {
	if bm.ExactSurfaceOf == nil || m.CreaseLiesIn == nil {
		return false
	}
	on := bm.ExactSurfaceOf(at)
	return on.Plane != nil && m.CreaseLiesIn(c.facets[0], c.facets[1], *on.Plane)
}

// circleOfTube reports that the circle in which the plane and the cylinder of s and t meet is one of the circles the tube
// of torus is made of. It reads the exact records and is exact.
func circleOfTube(s, t TrueSurface, torus *TrueTorus) bool {
	if s.Plane == nil {
		s, t = t, s
	}
	if s.Plane == nil || t.Cylinder == nil || s.Plane.delta != 0 || t.Cylinder.Delta != 0 || torus.Delta != 0 || torus.Minor != t.Cylinder.Radius ||
		math.IsInf(torus.Major, 0) {
		return false
	}
	n, o := s.Plane.plane.n, s.Plane.plane.o
	along, axis, center := proof.DyVec(t.Cylinder.Axis), proof.DyVec(torus.Axis), proof.DyVec(torus.Center)
	from := proof.DyVec(t.Cylinder.Origin)
	if !proof.DvIsZero(proof.DvCross(n, along)) || !proof.DvDot(n, axis).IsZero() || !proof.DvDot(n, proof.DvSub(center, o)).IsZero() {
		return false
	}
	// out is the way from the torus's center to the circle's, times n·along.
	scale := proof.DvDot(n, along)
	out := proof.DvAdd(proof.DvScale(proof.DvSub(from, center), scale), proof.DvScale(along, proof.DvDot(n, proof.DvSub(o, from))))
	if scale.IsZero() || !proof.DvDot(out, axis).IsZero() {
		return false
	}
	major := proof.DyMul(proof.DyOfFinite(torus.Major), scale)
	return proof.DyCmp(proof.DvDot(out, out), proof.DyMul(major, major)) == 0
}
