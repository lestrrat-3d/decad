package meshbool

import (
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
)

// ClipPiece is the part of one coplanar edge that lies in a closed triangle:
// the segment P0 to P1, and whether each end lies on the triangle's own
// boundary.
type ClipPiece struct {
	P0, P1       proof.Xpt
	P0OnA, P1OnA bool
}

// CoplanarClip clips edge to the closed triangle xta, exactly
// (agent-docs/coplanar-contact-design.md §3.2). The edge and the triangle lie
// in one plane with exact normal n, and the clip runs in the dominant-axis
// projection of n. The answer is false when the piece is empty, a single
// point, or runs along an edge of xta: a piece on the triangle's own boundary
// is no cut. Every value is an exact rational.
//
// An end of the piece that is an end of the edge is that edge end itself, so
// a corner shared with the mesh keeps its point identity.
func CoplanarClip(edge [2]proof.Xpt, xta [3]proof.Xpt, n proof.Xpt) (ClipPiece, bool, error) {
	var scratch clipProjectionScratch
	return scratch.clip(edge, xta, n)
}

// clipProjectionScratch holds the rational headers of the projected triangle
// corners and edge endpoints. Each clip overwrites them, and fills them only
// where a float cache cannot decide a sign.
type clipProjectionScratch [5][2]big.Rat

func (s *clipProjectionScratch) project(p proof.Xpt, u, v, i int) Xp2 {
	return newDeferredXP2(XIntCoordOf(p, u), XIntCoordOf(p, v), p.W, &s[i][0], &s[i][1])
}

func (s *clipProjectionScratch) clip(edge [2]proof.Xpt, xta [3]proof.Xpt, n proof.Xpt) (ClipPiece, bool, error) {
	u, v := ProjAxes(n)
	var tri [3]Xp2
	for i := range 3 {
		tri[i] = s.project(xta[i], u, v, i)
	}
	a := s.project(edge[0], u, v, 3)
	b := s.project(edge[1], u, v, 4)
	ccw := Cross2xSign(tri[0], tri[1], tri[2])
	if ccw == 0 {
		return ClipPiece{}, false, fmt.Errorf(`%w: a coplanar clip met a degenerate facet`, decaderr.ErrBooleanFailed)
	}
	// side[i] is the side of the triangle's edge i each end lies on: positive
	// inside, zero on that edge's line.
	var side [3][2]int
	for i := range 3 {
		e0, e1 := tri[i], tri[(i+1)%3]
		sa, sb := ccw*Cross2xSign(e0, e1, a), ccw*Cross2xSign(e0, e1, b)
		if sa < 0 && sb < 0 {
			return ClipPiece{}, false, nil
		}
		side[i] = [2]int{sa, sb}
	}
	for i := range 3 {
		// Both ends on one triangle edge's line: the piece would run along
		// the triangle's boundary, which is no cut.
		if side[i] == [2]int{} {
			return ClipPiece{}, false, nil
		}
	}
	lo := ClipFrac{Num: big.NewInt(0), Den: big.NewInt(1)}
	hi := ClipFrac{Num: big.NewInt(1), Den: big.NewInt(1)}
	var loCut, hiCut bool
	for i := range 3 {
		sa, sb := side[i][0], side[i][1]
		if sa >= 0 && sb >= 0 {
			continue
		}
		// Exactly one sign is negative, so t = fa/(fa - fb) is defined. fa
		// and fb share one factor and each keeps its own point's weight.
		fa, fb := EdgeCross2Fracs(tri[i], tri[(i+1)%3], a, b)
		num, den := new(big.Int).Mul(fa.Num, fb.Den), new(big.Int).Mul(fb.Num, fa.Den)
		den.Sub(num, den)
		if den.Sign() < 0 {
			num.Neg(num)
			den.Neg(den)
		}
		if g := new(big.Int).GCD(nil, nil, new(big.Int).Abs(num), den); g.Cmp(big.NewInt(1)) > 0 {
			num.Quo(num, g)
			den.Quo(den, g)
		}
		t := ClipFrac{Num: num, Den: den}
		if sa < 0 {
			if CmpClipFrac(t, lo) > 0 {
				lo, loCut = t, true
			}
			continue
		}
		if CmpClipFrac(t, hi) < 0 {
			hi, hiCut = t, true
		}
	}
	if CmpClipFrac(lo, hi) >= 0 || (CompareCoord(edge[0], edge[1], 0) == 0 &&
		CompareCoord(edge[0], edge[1], 1) == 0 && CompareCoord(edge[0], edge[1], 2) == 0) {
		return ClipPiece{}, false, nil
	}
	// A cut end lies on the edge that cut it. An end that is the edge's own lies
	// on the boundary when some side reads zero there.
	piece := ClipPiece{P0: edge[0], P1: edge[1], P0OnA: loCut, P1OnA: hiCut}
	if loCut {
		piece.P0 = proof.Xlerp(edge[0], edge[1], lo.Num, lo.Den)
	}
	if hiCut {
		piece.P1 = proof.Xlerp(edge[0], edge[1], hi.Num, hi.Den)
	}
	for i := range 3 {
		piece.P0OnA = piece.P0OnA || side[i][0] == 0
		piece.P1OnA = piece.P1OnA || side[i][1] == 0
	}
	return piece, true, nil
}
