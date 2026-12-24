package booleaneval

import (
	"errors"
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/boolshift"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// errThinIntersect is the reason an Intersect whose operands share only a sheet between two touching planes is empty.
var errThinIntersect = errors.New("the operands share no more than the rounding of two touching planes")

// maxPlaneTilt is the largest normal bound a plane tag may state and still be off by rounding alone. A tag that stands
// for a surface that is not flat states far more.
const maxPlaneTilt = 0x1p-45

// roundOff is the rounding of one stored float64, relative to its size.
const roundOff = 0x1p-53

// thinIntersect reports whether an Intersect holds nothing but sheets between touching planes. The largest facet a
// piece has from each operand names the piece's two planes. The piece is a sheet when the exact separation of those
// planes is no more than the digits they are stored with can lose, at every vertex, and every vertex lies on both.
// groups[:split] are the first operand's. Two flats drawn to touch at a turned angle share such a sheet or not by
// rounding alone.
//
// A separation the stored planes establish is an overlap, however thin, and is never a sheet. A plane across a
// coordinate axis stores its level exactly, so two of those have no rounding to lose. The true planes of a turned pair
// may still cross by their rounding, so only an operation with a gap tolerance reads this. It takes one pass over the
// facets to choose the planes and one to read the vertices.
func thinIntersect(stitched *meshbool.StitchedMesh, groups []facetedrecord.Group, split int) bool {
	verts, tris := stitched.Verts, stitched.Tris
	if len(tris) == 0 {
		return false
	}
	pc := boolshift.PiecesOf(&topo.Mesh{Vertices: verts, Triangles: tris})
	type largest struct {
		area  [2]float64
		group [2]int
	}
	widest := make([]largest, pc.Count())
	for i, t := range tris {
		w, side := &widest[pc.Facet(i)], 0
		if stitched.Src[i] >= split {
			side = 1
		}
		if area := verts[t[1]].Sub(verts[t[0]]).Cross(verts[t[2]].Sub(verts[t[0]])).Len(); area > w.area[side] {
			w.area[side], w.group[side] = area, stitched.Src[i]
		}
	}
	pairs := make([]planePair, pc.Count())
	for i, w := range widest {
		if !(w.area[0] > 0 && w.area[1] > 0) {
			return false
		}
		a, oka := flatTag(groups[w.group[0]])
		b, okb := flatTag(groups[w.group[1]])
		if !oka || !okb {
			return false
		}
		pairs[i] = planePair{a, b}
	}
	read := make([]bool, len(verts))
	for i, t := range tris {
		for _, c := range t {
			if !read[c] && !pairs[pc.Facet(i)].touchAt(verts[c]) {
				return false
			}
			read[c] = true
		}
	}
	return true
}

// flatPlane is a plane tag read for its exact position and for what its stored digits can lose.
type flatPlane struct {
	origin, normal r3.Vec
	xo, xn         proof.DyV3 // exact; xn is the exact cross product of the held axes
	tilt           float64    // the tag's stated normal bound
	level          bool       // the normal runs along a coordinate axis exactly
}

// flatTag is the plane g's face lies in, for a face whose tag departs from it by no more than rounding.
func flatTag(g facetedrecord.Group) (flatPlane, bool) {
	p, ok := g.Surface.(surfacegeom.Plane)
	if !ok || g.ExtentDelta != 0 || !(g.NormalBound <= maxPlaneTilt) {
		return flatPlane{}, false
	}
	out := flatPlane{origin: p.Frame.Origin(), normal: p.Frame.N(), tilt: g.NormalBound}
	out.xo, out.xn = proof.DyVec(out.origin), proof.DvCross(proof.DyVec(p.Frame.U()), proof.DyVec(p.Frame.V()))
	zeros := 0
	for _, c := range out.xn {
		if c.IsZero() {
			zeros++
		}
	}
	out.level = zeros == 2
	return out, zeros < 3
}

// slack is how far the stored digits of the plane can move it at v, and how far those of v can move v off it.
func (p flatPlane) slack(v r3.Vec) (float64, float64) {
	turn := p.tilt * v.Sub(p.origin).Len()
	if p.level {
		return turn, 0
	}
	n := p.normal
	along := func(q r3.Vec) float64 { return math.Abs(q.X*n.X) + math.Abs(q.Y*n.Y) + math.Abs(q.Z*n.Z) }
	return turn + roundOff*(along(p.origin)+2*v.Sub(p.origin).Len()), 2 * roundOff * along(v)
}

// planePair is a plane of the first operand and one of the second.
type planePair [2]flatPlane

// touchAt reports whether v lies on both planes and their exact separation there is within what their digits lose.
func (p planePair) touchAt(v r3.Vec) bool {
	xv := proof.DyVec(v)
	da := proof.DvDot(proof.DvSub(xv, p[0].xo), p[0].xn)
	db := proof.DvDot(proof.DvSub(xv, p[1].xo), p[1].xn)
	apart := proof.DySubScalar(da, db)
	if proof.DvDot(p[0].xn, p[1].xn).Sign() < 0 {
		apart = proof.DyAdd(da, db)
	}
	sa, va := p[0].slack(v)
	sb, vb := p[1].slack(v)
	return withinDyadic(apart, sa+sb) && withinDyadic(da, sa+sb+va) && withinDyadic(db, sa+sb+vb)
}

// withinDyadic reports whether |d| is at most limit, decided exactly.
func withinDyadic(d proof.Dyadic, limit float64) bool {
	bound, ok := proof.DyOf(limit)
	return ok && proof.DyCmp(proof.DyAbs(d), bound) <= 0
}
