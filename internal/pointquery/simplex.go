package pointquery

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/r3"
)

type simplexKind uint8

const (
	simplexPoint simplexKind = iota
	simplexSegment
	simplexTriangle
)

type simplex struct {
	kind simplexKind
	v    [3]int32
}

// classify reads a triangle as a closed triangle, its longest segment, or a point.
func classify(verts []r3.Vec, tri [3]int) simplex {
	out := simplex{kind: simplexTriangle, v: [3]int32{int32(tri[0]), int32(tri[1]), int32(tri[2])}}
	a, b, c := verts[tri[0]], verts[tri[1]], verts[tri[2]]
	if normalNonzeroFloat(a, b, c) || !degenerateTriangle(a, b, c) {
		return out
	}
	if a == b && b == c {
		out.kind = simplexPoint
		return out
	}
	corners := [3]ratVec{exactVec(a), exactVec(b), exactVec(c)}
	pairs := [3][2]int{{0, 1}, {1, 2}, {2, 0}}
	var best *big.Rat
	for _, pair := range pairs {
		delta := subtract(corners[pair[0]], corners[pair[1]])
		d := dot(delta, delta)
		if best == nil || d.Cmp(best) > 0 {
			best = d
			out.v[0], out.v[1] = int32(tri[pair[0]]), int32(tri[pair[1]])
		}
	}
	out.kind = simplexSegment
	return out
}

// simplexPairNearest returns the exact minimum and the lexicographically first witness pair.
func simplexPairNearest(s, t [3]ratVec, ks, kt simplexKind, boxesDisjoint bool) (pairWitness, error) {
	if ks == simplexPoint && kt != simplexPoint {
		d, foot, err := pointSimplexNearest(s[0], t, kt)
		return pairWitness{distance: d, a: s[0], b: foot}, err
	}
	if ks == simplexSegment && kt == simplexTriangle {
		return segmentTriangleNearest(s, t, boxesDisjoint)
	}
	switch {
	case ks == simplexTriangle && kt == simplexTriangle:
		return trianglePairNearestWithDisjointBoxes(s, t, boxesDisjoint)
	case ks == simplexTriangle && kt == simplexSegment:
		return triangleSegmentNearest(s, t, boxesDisjoint)
	case kt == simplexPoint:
		d, foot, err := pointSimplexNearest(t[0], s, ks)
		return pairWitness{distance: d, a: foot, b: t[0]}, err
	default:
		return segmentPairNearest(s[0], s[1], t[0], t[1]), nil
	}
}

func triangleSegmentNearest(tri, seg [3]ratVec, boxesDisjoint bool) (pairWitness, error) {
	if !boxesDisjoint {
		if p, ok := segmentTriangleHit(seg[0], seg[1], tri[0], tri[1], tri[2]); ok {
			return pairWitness{distance: new(big.Rat), a: p, b: p}, nil
		}
	}
	var best pairWitness
	for _, p := range seg[:2] {
		d, foot, err := triangleNearest(p, tri[0], tri[1], tri[2])
		if err != nil {
			return pairWitness{}, err
		}
		if w := (pairWitness{distance: d, a: foot, b: p}); w.better(best) {
			best = w
		}
	}
	for i := range 3 {
		if w := segmentPairNearest(tri[i], tri[(i+1)%3], seg[0], seg[1]); w.better(best) {
			best = w
		}
	}
	return best, nil
}

func segmentTriangleNearest(seg, tri [3]ratVec, boxesDisjoint bool) (pairWitness, error) {
	if !boxesDisjoint {
		if p, ok := segmentTriangleHit(seg[0], seg[1], tri[0], tri[1], tri[2]); ok {
			return pairWitness{distance: new(big.Rat), a: p, b: p}, nil
		}
	}
	var best pairWitness
	for _, p := range seg[:2] {
		d, foot, err := triangleNearest(p, tri[0], tri[1], tri[2])
		if err != nil {
			return pairWitness{}, err
		}
		if w := (pairWitness{distance: d, a: p, b: foot}); w.better(best) {
			best = w
		}
	}
	for i := range 3 {
		if w := segmentPairNearest(seg[0], seg[1], tri[i], tri[(i+1)%3]); w.better(best) {
			best = w
		}
	}
	return best, nil
}

func pointSimplexDistance(p proof.DyV3, v [3]proof.DyV3, kind simplexKind) (dyFraction, error) {
	switch kind {
	case simplexTriangle:
		return triangleDistanceFraction(p, v[0], v[1], v[2])
	case simplexSegment:
		return segmentDistanceSquared(p, v[0], v[1]), nil
	default:
		d := proof.DvSub(p, v[0])
		return dyFraction{proof.DvDot(d, d), dyOne}, nil
	}
}

func pointSimplexNearest(p ratVec, v [3]ratVec, kind simplexKind) (*big.Rat, ratVec, error) {
	switch kind {
	case simplexTriangle:
		return triangleNearest(p, v[0], v[1], v[2])
	case simplexSegment:
		d, foot := segmentNearest(p, v[0], v[1])
		return d, foot, nil
	default:
		d := subtract(p, v[0])
		return dot(d, d), v[0], nil
	}
}
