package brepmodify

import (
	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// sectionRound bounds how far a corner of a whole-loop cutter of straight segments lies from the true one by rounding,
// over its sections at heights. Corner i of a section is where the segments i-1 and i cross. Such a cutter takes no
// chord, so rounding is all its bound has to cover.
func (l *chamferLoop) sectionRound(sections []section, heights []float64, d float64) float64 {
	n, bound := len(l.segs), 0.0
	for k, sec := range sections {
		for i, p := range sec.points {
			bound = max(bound, l.cornerRound(p, d, heights[k], (i+n-1)%n, i))
		}
	}
	return proofbound.AbsSumUpper(bound, l.wallBound)
}

// runRound is sectionRound for the cutter of a run of count straight segments from first. The first count+1 points of
// each of its rings, before a flip, run along the bevel: the extended start, the corners and the extended end. The rest
// stand outside the receiver and bevel nothing.
func (l *chamferLoop) runRound(cr cutterRings, d float64, first, count int) float64 {
	n, bound := len(l.segs), 0.0
	for k, ring := range cr.rings {
		for j := range count + 1 {
			p := ring[j]
			if cr.flipped {
				p = ring[len(ring)-1-j]
			}
			i, o := (first+max(j-1, 0))%n, (first+min(j, count-1))%n
			bound = max(bound, l.cornerRound(p, d, cr.heights[k], i, o))
		}
	}
	return proofbound.AbsSumUpper(bound, l.wallBound)
}

// cornerRound bounds how far the held corner p at height h lies from the true one of the straight segments i and j,
// which are one segment at the end of a run. It charges p its exact distance from the segment's offset line, or both
// distances over the sine between two, so an exact corner is charged nothing. Every corner is read, however far off.
func (l *chamferLoop) cornerRound(p pt2, d, h float64, i, j int) float64 {
	a, b := l.segs[i], l.segs[j]
	far := l.offLine(a, p, d, h)
	if i != j {
		other := l.offLine(b, p, d, h)
		// Segments that run on one line have no crossing, and each distance stands alone.
		if sine := turnSine(a.p1.sub(a.p0).unit(), b.p1.sub(b.p0).unit()); sine >= touchSine {
			far = proofbound.DivUpper(proofbound.AbsSumUpper(far, other), sine*(1-0x1p-40))
		} else {
			far = max(far, other)
		}
	}
	return proofbound.AbsSumUpper(far, l.placeError(p, h))
}

// roundingRoom is a bound no corner's rounding reaches, cheap to read: a sagitta at or over it needs no lineRound. h
// is the largest offset the cutter takes its sections at, and verts bound the cutter.
func (l *chamferLoop) roundingRoom(verts []r3.Vec, h float64) float64 {
	widest := 1.0
	for i, s := range l.segs {
		widest = max(widest, (1+2*maxMitre*h/s.p0.dist(s.p1))/l.cornerSine(i))
	}
	return proofbound.AbsSumUpper(4*placeRound(verts, l.origin, 0, 0)*widest, l.wallBound)
}

// offLine bounds the distance of p from the line the segment s moves to at height h of a chamfer of setback d. The
// walls of the cutters of lines alone stand square to the face, so that line lies exactly d+h into the material.
func (l *chamferLoop) offLine(s loopSeg, p pt2, d, h float64) float64 {
	dy := proof.DyOfFinite
	ux, uy := proof.DySubScalar(dy(s.p1.x), dy(s.p0.x)), proof.DySubScalar(dy(s.p1.y), dy(s.p0.y))
	side := proof.DySubScalar(proof.DyMul(ux, proof.DySubScalar(dy(p.y), dy(s.p0.y))),
		proof.DyMul(uy, proof.DySubScalar(dy(p.x), dy(s.p0.x))))
	if !l.materialLeft {
		side = proof.DyNeg(side)
	}
	// side is |u| times the distance into the material, and the line lies at |u| times shift.
	shift := proof.DyAdd(dy(d), dy(h))
	length2 := proof.DyAdd(proof.DyMul(ux, ux), proof.DyMul(uy, uy))
	side2, shift2 := proof.DyMul(side, side), proof.DyMul(proof.DyMul(shift, shift), length2)
	length := proof.DySqrtDown(length2)
	if side.Sign()*shift.Sign() < 0 {
		return proofbound.DivUpper(proofbound.AbsSumUpper(proof.DySqrtUp(side2), proof.DySqrtUp(shift2)), length)
	}
	gap := proof.DyAbs(proof.DySubScalar(side2, shift2))
	if gap.IsZero() {
		return 0
	}
	// |a-b| = |a²-b²|/(a+b) for a and b of one sign.
	sum := (proof.DySqrtDown(side2) + proof.DySqrtDown(shift2)) * (1 - 0x1p-40)
	return proofbound.DivUpper(proofbound.DivUpper(proof.DyFloatUp(gap), sum), length)
}

// placeError bounds the rounding of to3 at p and h.
func (l *chamferLoop) placeError(p pt2, h float64) float64 {
	exact := proof.DvAdd(proof.DvAdd(proof.DyVec(l.origin), proof.DvScale(proof.DyVec(l.u), proof.DyOfFinite(p.x))),
		proof.DvAdd(proof.DvScale(proof.DyVec(l.v), proof.DyOfFinite(p.y)),
			proof.DvScale(proof.DyVec(l.n), proof.DyOfFinite(h))))
	gap := proof.DvSub(proof.DyVec(l.to3(p, h)), exact)
	if proof.DvIsZero(gap) {
		return 0
	}
	_, up := proof.DvNormBounds(gap)
	return up
}
