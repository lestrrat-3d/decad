package topo

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/r3"
)

// DrawnPlane is the exact plane a straight wall's record draws, for a wall whose float tag is not that plane
// (agent-docs/faceted-source-retention-design.md §3.7): the plane of the line from Start to End on Frame, swept along the
// frame's normal and placed by Move, or else the image of From under x -> Linear*x + Shift. It holds the record's numbers and
// not the plane, since few walls are ever asked for it, and never changes.
type DrawnPlane struct {
	Frame      r3.Frame
	Move       r3.Transform
	Start, End [2]float64

	From   *DrawnPlane
	Linear [3][3]*big.Rat
	Shift  [3]*big.Rat
}

// At is a point o and a nonzero normal n of d in exact numbers, and false where the record gives no plane. The sense of n
// says nothing.
func (d *DrawnPlane) At() (o, n [3]*big.Rat, ok bool) {
	if d.From != nil {
		return d.image()
	}
	basis := d.Move.Basis()
	for _, v := range [10]r3.Vec{{X: d.Start[0], Y: d.Start[1]}, {X: d.End[0], Y: d.End[1]}, d.Frame.Origin(), d.Frame.U(),
		d.Frame.V(), d.Frame.N(), basis.EX, basis.EY, basis.EZ, d.Move.Translation()} {
		if !proofbound.FiniteVec(v) {
			return o, n, false
		}
	}
	at := func(p [2]float64) proof.DyV3 {
		local := proof.DvAdd(proof.DvScale(proof.DyVec(d.Frame.U()), proof.MustDyOf(p[0])),
			proof.DvScale(proof.DyVec(d.Frame.V()), proof.MustDyOf(p[1])))
		return proof.DvTransform(d.Move, proof.DvAdd(proof.DyVec(d.Frame.Origin()), local))
	}
	start := at(d.Start)
	sweep := proof.DvSub(proof.DvTransform(d.Move, proof.DyVec(d.Frame.N())), proof.DyVec(d.Move.Translation()))
	normal := proof.DvCross(proof.DvSub(at(d.End), start), sweep)
	for k := range 3 {
		o[k], n[k] = start[k].Rat(), normal[k].Rat()
	}
	return o, n, !proof.DvIsZero(normal)
}

// image is the exact image of From: its point moves, and its normal takes the cofactors of Linear.
func (d *DrawnPlane) image() (o, n [3]*big.Rat, ok bool) {
	from, normal, ok := d.From.At()
	if !ok {
		return o, n, false
	}
	mul := func(a, b *big.Rat) *big.Rat { return new(big.Rat).Mul(a, b) }
	for i := range 3 {
		o[i], n[i] = new(big.Rat).Set(d.Shift[i]), new(big.Rat)
		a, b := d.Linear[(i+1)%3], d.Linear[(i+2)%3]
		for k := range 3 {
			o[i].Add(o[i], mul(d.Linear[i][k], from[k]))
			c := mul(a[(k+1)%3], b[(k+2)%3])
			n[i].Add(n[i], mul(c.Sub(c, mul(a[(k+2)%3], b[(k+1)%3])), normal[k]))
		}
	}
	return o, n, n[0].Sign() != 0 || n[1].Sign() != 0 || n[2].Sign() != 0
}

// WithDrawn is p with the exact plane d the record draws, and p itself where p needs none: a nil, exact or unproven one.
func (p *TruePlane) WithDrawn(d *DrawnPlane) *TruePlane {
	if d == nil || p == nil || p.Exact() || p.Unproven() {
		return p
	}
	return &TruePlane{tag: p.tag, through: p.through, drawn: d}
}

// Drawn is the exact plane p states beside its corners, or nil.
func (p *TruePlane) Drawn() *DrawnPlane {
	if p == nil {
		return nil
	}
	return p.drawn
}

// DrawnPlane is the exact plane f's true piece lies in where f's tag is only a rounding of it, or nil.
func (f *Face) DrawnPlane() *DrawnPlane {
	if _, ok := f.Surface.(surfacegeom.Plane); !ok {
		return nil
	}
	if f.TruePlane == nil {
		return f.Truth().Drawn
	}
	if !f.TruePlane.Names(f.Surface) {
		return nil
	}
	return f.TruePlane.drawn
}
