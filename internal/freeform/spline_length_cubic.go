package freeform

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// Length at the production depth uses three squared-numerator quartics.
// Each row holds the value followed by its first through fourth differences.
type lengthQuartic [5]big.Int

func (q *lengthQuartic) advance() {
	for i := range len(q) - 1 {
		q[i].Add(&q[i], &q[i+1])
	}
}

type cubicLengthLeaves struct {
	first, middle, chord lengthQuartic
	denSq                *big.Int
	exp                  uint
}

func cubicLengthLeavesOf(net LengthEdgeNet) cubicLengthLeaves {
	const n = 1 << FreeformLengthDepth
	leaves := cubicLengthLeaves{denSq: net.DenSq, exp: net.Exp + 3*FreeformLengthDepth}
	for k := int64(0); k < int64(len(leaves.first)); k++ {
		// Restrict the quadratic derivative to [k/N, (k+1)/N].
		// Its three blossom values, scaled by N², give the leg
		// numerators at the original splitter's exponent exp + 3d.
		a, b := n-k, k
		c, d := a-1, b+1
		first := [3]int64{a * a, 2 * a * b, b * b}
		middle := [3]int64{a * c, a*d + b*c, b * d}
		last := [3]int64{c * c, 2 * c * d, d * d}
		var chord [3]int64
		for i := range chord {
			chord[i] = first[i] + middle[i] + last[i]
		}
		cubicLengthSquare(&leaves.first[k], net.Edges, first)
		cubicLengthSquare(&leaves.middle[k], net.Edges, middle)
		cubicLengthSquare(&leaves.chord[k], net.Edges, chord)
	}
	for _, q := range [...]*lengthQuartic{&leaves.first, &leaves.middle, &leaves.chord} {
		// Subtract from right to left so each order retains its first entry.
		for order := 1; order < len(q); order++ {
			for i := len(q) - 1; i >= order; i-- {
				q[i].Sub(&q[i], &q[i-1])
			}
		}
	}
	return leaves
}

func cubicLengthSquare(out *big.Int, edges []LengthEdge, weights [3]int64) {
	var u, v, term, weight big.Int
	for i, coefficient := range weights {
		weight.SetInt64(coefficient)
		u.Add(&u, term.Mul(&edges[i].U, &weight))
		v.Add(&v, term.Mul(&edges[i].V, &weight))
	}
	out.Add(u.Mul(&u, &u), v.Mul(&v, &v))
}

func (l *cubicLengthLeaves) squared(num *big.Int) SpanSquaredDistance {
	return SpanSquaredDistance{Num: num, DenSq: l.denSq, Exp: l.exp}
}

func (l *cubicLengthLeaves) bracket(depth int, scratch *LengthDistanceScratch) (float64, float64) {
	if depth > 0 {
		leftLo, leftHi := l.bracket(depth-1, scratch)
		rightLo, rightHi := l.bracket(depth-1, scratch)
		return DownRound(leftLo + rightLo), proofbound.UpRound(leftHi + rightHi)
	}

	lo := SpanSqrtDownScratch(l.squared(&l.chord[0]), scratch)
	first := scratch.LastUpper
	if !scratch.HasLastUpper {
		first = SpanSqrtUpScratch(l.squared(&l.first[0]), scratch)
		scratch.HasLastUpper = true
	}
	hi := proofbound.UpRound(0.0 + first)
	hi = proofbound.UpRound(hi + SpanSqrtUpScratch(l.squared(&l.middle[0]), scratch))
	// This leaf's last leg has the next leaf's first numerator.
	l.first.advance()
	scratch.LastUpper = SpanSqrtUpScratch(l.squared(&l.first[0]), scratch)
	hi = proofbound.UpRound(hi + scratch.LastUpper)
	l.middle.advance()
	l.chord.advance()
	return lo, hi
}
