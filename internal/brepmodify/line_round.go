package brepmodify

import (
	"math"

	"github.com/lestrrat-3d/r3"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// lineRound bounds how far a corner of a cutter of straight segments lies from the true one by rounding: rings are the
// cutter's sections at heights, and the count segments from first are the ones it bevels. Such a cutter takes no chord,
// so rounding is all its bound has to cover. A corner on the offset line of a segment is charged its exact distance from
// that line, and one on two lines both distances over the sine between them, so a cutter whose corners are exact is
// charged nothing. A wall that leans takes its float offset with surfaceRound.
func (l *chamferLoop) lineRound(rings [][]pt2, heights []float64, d float64, first, count int) float64 {
	n, bound := len(l.segs), 0.0
	var on []int
	var off []float64
	for k, ring := range rings {
		h := heights[k]
		for _, p := range ring {
			on, off = on[:0], off[:0]
			for c := range count {
				i := (first + c) % n
				s := l.segs[i]
				if s.arc || s.held {
					continue
				}
				m, shift := l.materialNormal(s, s.p0), l.shift(s, d+h)
				// Every rounded corner lies far closer to its line than this, and no other point of a section does.
				if !(math.Abs(p.sub(s.p0).dot(m)-shift) < 1e-6) {
					continue
				}
				on, off = append(on, i), append(off, l.offLine(s, p, d, h))
			}
			if len(on) == 0 {
				continue
			}
			far := 0.0
			for a, i := range on {
				far = max(far, off[a])
				for b := a + 1; b < len(on); b++ {
					s, o := l.segs[i], l.segs[on[b]]
					if sine := turnSine(s.p1.sub(s.p0).unit(), o.p1.sub(o.p0).unit()); sine >= touchSine {
						far = max(far, proofbound.DivUpper(proofbound.AbsSumUpper(off[a], off[b]), sine*(1-0x1p-40)))
					}
				}
			}
			bound = max(bound, proofbound.AbsSumUpper(far, l.placeError(p, h)))
		}
	}
	return proofbound.AbsSumUpper(bound, l.wallBound)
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

// offLine bounds the distance of p from the line the segment s moves to at height h of a chamfer of setback d. Beside a
// wall square to the face that line lies exactly d+h-out into the material.
func (l *chamferLoop) offLine(s loopSeg, p pt2, d, h float64) float64 {
	if s.wall.lean != 0 {
		shift := l.shift(s, d+h)
		gap := math.Abs(p.sub(s.p0).dot(l.materialNormal(s, s.p0)) - shift)
		return proofbound.AbsSumUpper(gap, surfaceRound(l.to3(p, h), math.Abs(shift)))
	}
	dy := proof.DyOfFinite
	ux, uy := proof.DySubScalar(dy(s.p1.x), dy(s.p0.x)), proof.DySubScalar(dy(s.p1.y), dy(s.p0.y))
	side := proof.DySubScalar(proof.DyMul(ux, proof.DySubScalar(dy(p.y), dy(s.p0.y))),
		proof.DyMul(uy, proof.DySubScalar(dy(p.x), dy(s.p0.x))))
	if !l.materialLeft {
		side = proof.DyNeg(side)
	}
	// side is |u| times the distance into the material, and the line lies at |u| times shift.
	shift := proof.DySubScalar(proof.DyAdd(dy(d), dy(h)), dy(l.out))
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
