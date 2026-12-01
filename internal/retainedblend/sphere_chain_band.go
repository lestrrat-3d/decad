package retainedblend

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// The bands of a sphere chain's rewrite (agent-docs/modify-design.md Part E §4.11, "Rewrite"): the triangles that zip
// a window's cut ring to its contact ring, each facing the surface's outward radial, and their distance bounds.

// bandSurface is the exact surface a band lies on: a sphere about centre, or a cylinder about the axis through
// centre along axis, of the given radius.
type bandSurface struct {
	centre, axis r3.Vec
	radius       float64
	cylinder     bool
}

// radial is the outward radial direction of the surface at p: from the centre, or from the axis.
func (s bandSurface) radial(p r3.Vec) r3.Vec {
	d := p.Sub(s.centre)
	if s.cylinder {
		d = d.Sub(s.axis.Scale(d.Dot(s.axis)))
	}
	return d
}

// facing decides in exact rationals on the held floats that facet t's normal has a positive component along the
// surface's outward radial direction at each of its vertices (D6.4's bandFacing): the facet's radial projection
// onto the surface then keeps its orientation, so the band is embedded.
func (s bandSurface) facing(verts []r3.Vec, t [3]int) bool {
	a, b, c := ratVecOf(verts[t[0]]), ratVecOf(verts[t[1]]), ratVecOf(verts[t[2]])
	n := b.sub(a).cross(c.sub(a))
	o := ratVecOf(s.centre)
	ax := ratVecOf(s.axis)
	aa := ax.dot(ax)
	for _, v := range t {
		d := ratVecOf(verts[v]).sub(o)
		if s.cylinder {
			d = d.sub(ax.scale(quoRat(d.dot(ax), aa)))
		}
		if n.dot(d).Sign() <= 0 {
			return false
		}
	}
	return true
}

// quoRat is a/b in rationals.
func quoRat(a, b *big.Rat) *big.Rat { return proofarith.QuoRat(new(big.Rat), a, b) }

// maxBandSpread is the largest angle about a sphere's centre a band facet may span (D6.4): the factor 1.01 of the
// band bound covers the spherical excess only below it.
const maxBandSpread = 0.1

// bandBound is a band facet's distance bound from its surface, d the largest bound of its vertices (D6.4). On a
// cylinder it is d + R·Δ²/8 with Δ the facet's angular spread about the axis widened by 2d/(R − d). On a sphere it
// is d + R·ρ²/2 with ρ = 1.01·(Δ + 2d/(R − d))/√3, Δ the largest angle about the centre between two of its
// vertices: a planar triangle whose largest side is a lies in a disc of radius a/√3, and a flat facet over a cap of
// angular radius ρ lies within R(1 − cos ρ) ≤ Rρ²/2 of the sphere. ok is false for a sphere facet wider than
// maxBandSpread.
func (s bandSurface) bandBound(ps [3]r3.Vec, d float64) (float64, bool) {
	R := s.radius
	if !(R > d) {
		return 0, false
	}
	widen := proofbound.DivUpper(2*d, R-d)
	spread := 0.0
	for i := range 3 {
		for j := i + 1; j < 3; j++ {
			a, b := s.radial(ps[i]), s.radial(ps[j])
			spread = max(spread, math.Atan2(a.Cross(b).Len(), a.Dot(b)))
		}
	}
	spread = proofbound.AbsSumUpper(spread, 1e-12)
	if s.cylinder {
		sp := proofbound.AbsSumUpper(spread, widen)
		return proofbound.AbsSumUpper(d, proofbound.DivUpper(proofbound.ProductUpper(R, proofbound.ProductUpper(sp, sp)), 8)), true
	}
	if spread > maxBandSpread {
		return 0, false
	}
	rho := proofbound.DivUpper(proofbound.ProductUpper(1.01, proofbound.AbsSumUpper(spread, widen)), math.Sqrt(3)*(1-0x1p-50))
	return proofbound.AbsSumUpper(d, proofbound.DivUpper(proofbound.ProductUpper(R, proofbound.ProductUpper(rho, rho)), 2)), true
}

// zipBand joins the held cut ring to the exact ring of contact points on surface s, emitting the band under group
// (D6.4). Both rings are in window order with their positions as ang: a closed band (the base's) zips around, an
// open one runs from its first points to its last over [0, span]. Each facet is wound toward the surface's outward
// side and must face it at every vertex (bandFacing), else D7 row 23. exactBound holds the bound of each exact ring
// point, its strip's sample. It returns the band's bound and an upper bound on its held area.
func (w *work) zipBand(cut, exact []ringPt, s bandSurface, group, face int, closed bool, span int,
	exactBound map[int]float64) (float64, float64, error) {
	var tris [][3]int
	if closed {
		scale := 2 * math.Pi / float64(span)
		a, b := make([]ringPt, len(cut)), make([]ringPt, len(exact))
		for i, p := range cut {
			a[i] = ringPt{idx: p.idx, ang: p.ang * scale}
		}
		for i, p := range exact {
			b[i] = ringPt{idx: p.idx, ang: p.ang * scale}
		}
		tris = zipper(a, b)
	} else {
		a, b := make([]colPt, len(cut)), make([]colPt, len(exact))
		for i, p := range cut {
			a[i] = colPt{idx: p.idx, t: p.ang / float64(span)}
		}
		for i, p := range exact {
			b[i] = colPt{idx: p.idx, t: p.ang / float64(span)}
		}
		tris = zipOpen(a, b)
	}
	from := len(w.out)
	eps := 0.0
	for _, t := range tris {
		if t[0] == t[1] || t[1] == t[2] || t[2] == t[0] {
			continue
		}
		ps := [3]r3.Vec{w.verts[t[0]], w.verts[t[1]], w.verts[t[2]]}
		out := s.radial(ps[0]).Add(s.radial(ps[1])).Add(s.radial(ps[2]))
		if ps[1].Sub(ps[0]).Cross(ps[2].Sub(ps[0])).Dot(out) < 0 {
			t[1], t[2] = t[2], t[1]
		}
		if !s.facing(w.verts, t) {
			return 0, 0, fmt.Errorf("%w: the sphere chain's band on face %d folds", decaderr.ErrUnsupported, face)
		}
		d := 0.0
		for _, v := range t {
			b, ok := exactBound[v]
			if !ok {
				b = w.beta[v]
			}
			d = max(d, b)
		}
		e, ok := s.bandBound([3]r3.Vec{w.verts[t[0]], w.verts[t[1]], w.verts[t[2]]}, d)
		if !ok {
			return 0, 0, fmt.Errorf("%w: the sphere chain's band on face %d folds", decaderr.ErrUnsupported, face)
		}
		eps = max(eps, e)
		w.emit(t, group)
	}
	held, slop := heldArea(w.verts, w.out[from:])
	return eps, proofbound.AbsSumUpper(held, slop), nil
}
