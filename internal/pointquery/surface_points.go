package pointquery

import (
	"context"
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// maxSurfacePoints bounds exact point-simplex evaluations per query.
var maxSurfacePoints uint64 = proofbound.MaxFacetPairTestsPerCall

type pointSlot struct{ point, slot int32 }

// PointDistance returns the point's boundary distance with the surface bound charged.
func (s *Surface) PointDistance(ctx context.Context, p r3.Vec) (SurfaceReading, error) {
	if ctx == nil || s == nil {
		return SurfaceReading{}, fmt.Errorf("%w: point distance needs a surface and a context", decaderr.ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return SurfaceReading{}, err
	}
	if !proofbound.FiniteVec(p) {
		return SurfaceReading{}, fmt.Errorf("%w: point is not finite", decaderr.ErrNotFinite)
	}
	tree := &s.tree
	heap := make(distanceHeap, 0, 64)
	q := vecArray(p)
	heap.push(distanceEntry{lower: boxLower(q, &tree.nodes[0].lo, &tree.nodes[0].hi), node: 0, slot: -1})
	points := []r3.Vec{p}
	var ties []pointSlot
	var minimum dyFraction
	have := false
	upper := math.Inf(1)
	exact := make([]proof.DyV3, len(s.verts))
	for i, v := range s.verts {
		exact[i] = proof.DyVec(v)
	}
	point := proof.DyVec(p)
	var work uint64
	pops := 0
	for len(heap) > 0 {
		top := heap.pop()
		if top.lower > upper {
			break
		}
		pops++
		if pops%256 == 0 {
			if err := ctx.Err(); err != nil {
				return SurfaceReading{}, err
			}
		}
		if top.node < 0 {
			x := s.simplices[tree.order[top.slot]]
			work++
			if err := surfacePointWork(work); err != nil {
				return SurfaceReading{}, err
			}
			d, err := surfacePointFraction(point, exact, x)
			if err != nil {
				return SurfaceReading{}, err
			}
			cmp := compareFraction(d, minimum, have)
			if cmp < 0 {
				minimum = d
				have = true
				ties = ties[:0]
				upper = proofbound.RatFloatUp(d.rat())
			}
			if cmp <= 0 {
				ties = append(ties, pointSlot{point: 0, slot: top.slot})
			}
			continue
		}
		node := &tree.nodes[top.node]
		if node.leafCount > 0 {
			for slot := node.leafStart; slot < node.leafStart+node.leafCount; slot++ {
				lower := boxLower(q, &tree.boxLo[slot], &tree.boxHi[slot])
				if lower <= upper {
					heap.push(distanceEntry{lower: lower, node: -1, slot: slot})
				}
			}
		} else {
			for _, child := range [2]int32{node.left, node.right} {
				c := &tree.nodes[child]
				lower := boxLower(q, &c.lo, &c.hi)
				if lower <= upper {
					heap.push(distanceEntry{lower: lower, node: child, slot: -1})
				}
			}
		}
	}
	if err := ctx.Err(); err != nil {
		return SurfaceReading{}, err
	}
	return s.pointReading(points, ties, minimum)
}

// LeastPointDistance returns the least boundary distance over a nonempty point set.
func (s *Surface) LeastPointDistance(ctx context.Context, input []r3.Vec) (SurfaceReading, error) {
	if ctx == nil || s == nil {
		return SurfaceReading{}, fmt.Errorf("%w: point distance needs a surface and a context", decaderr.ErrDegenerate)
	}
	if err := ctx.Err(); err != nil {
		return SurfaceReading{}, err
	}
	if len(input) == 0 {
		return SurfaceReading{}, fmt.Errorf("%w: point set is empty", decaderr.ErrDegenerate)
	}
	if !distanceIndexFits(len(input)) {
		return SurfaceReading{}, fmt.Errorf("%w: too many points", decaderr.ErrUnsupported)
	}
	points := append([]r3.Vec(nil), input...)
	tris := make([][3]int, len(points))
	for i, p := range points {
		if !proofbound.FiniteVec(p) {
			return SurfaceReading{}, fmt.Errorf("%w: point %d is not finite", decaderr.ErrNotFinite, i)
		}
		tris[i] = [3]int{i, i, i}
	}
	pt := buildBoxTree(points, tris)
	st := &s.tree
	heap := make(pairHeap, 0, 64)
	heap.push(pairEntry{lower: boxPairLower(&pt.nodes[0].lo, &pt.nodes[0].hi, &st.nodes[0].lo, &st.nodes[0].hi)})
	exact := make([]proof.DyV3, len(s.verts))
	for i, v := range s.verts {
		exact[i] = proof.DyVec(v)
	}
	dyPoints := make([]proof.DyV3, len(points))
	for i, p := range points {
		dyPoints[i] = proof.DyVec(p)
	}
	var ties []pointSlot
	var minimum dyFraction
	have := false
	upper := math.Inf(1)
	var work uint64
	pops := 0
	for len(heap) > 0 {
		top := heap.pop()
		if top.lower > upper {
			break
		}
		pops++
		if pops%256 == 0 {
			if err := ctx.Err(); err != nil {
				return SurfaceReading{}, err
			}
		}
		pn, sn := &pt.nodes[top.na], &st.nodes[top.nb]
		if pn.leafCount > 0 && sn.leafCount > 0 {
			for ps := pn.leafStart; ps < pn.leafStart+pn.leafCount; ps++ {
				for ss := sn.leafStart; ss < sn.leafStart+sn.leafCount; ss++ {
					lower := boxPairLower(&pt.boxLo[ps], &pt.boxHi[ps], &st.boxLo[ss], &st.boxHi[ss])
					if lower > upper {
						continue
					}
					pi := pt.order[ps]
					x := s.simplices[st.order[ss]]
					work++
					if err := surfacePointWork(work); err != nil {
						return SurfaceReading{}, err
					}
					d, err := surfacePointFraction(dyPoints[pi], exact, x)
					if err != nil {
						return SurfaceReading{}, err
					}
					cmp := compareFraction(d, minimum, have)
					if cmp < 0 {
						minimum = d
						have = true
						ties = ties[:0]
						upper = proofbound.RatFloatUp(d.rat())
					}
					if cmp <= 0 {
						ties = append(ties, pointSlot{point: pi, slot: ss})
					}
				}
			}
			continue
		}
		splitSurface := sn.leafCount == 0 && (pn.leafCount > 0 || boxDiagonalSquared(sn) >= boxDiagonalSquared(pn))
		if splitSurface {
			for _, child := range [2]int32{sn.left, sn.right} {
				c := &st.nodes[child]
				lower := boxPairLower(&pn.lo, &pn.hi, &c.lo, &c.hi)
				if lower <= upper {
					heap.push(pairEntry{lower: lower, na: top.na, nb: child})
				}
			}
		} else {
			for _, child := range [2]int32{pn.left, pn.right} {
				c := &pt.nodes[child]
				lower := boxPairLower(&c.lo, &c.hi, &sn.lo, &sn.hi)
				if lower <= upper {
					heap.push(pairEntry{lower: lower, na: child, nb: top.nb})
				}
			}
		}
	}
	if err := ctx.Err(); err != nil {
		return SurfaceReading{}, err
	}
	return s.pointReading(points, ties, minimum)
}

func boxDiagonalSquared(n *distanceNode) float64 {
	x, y, z := n.hi[0]-n.lo[0], n.hi[1]-n.lo[1], n.hi[2]-n.lo[2]
	return x*x + y*y + z*z
}

func surfacePointFraction(p proof.DyV3, verts []proof.DyV3, x simplex) (dyFraction, error) {
	var corners [3]proof.DyV3
	for i := 0; i <= int(x.kind); i++ {
		corners[i] = verts[x.v[i]]
	}
	return pointSimplexDistance(p, corners, x.kind)
}

func compareFraction(a, b dyFraction, have bool) int {
	if !have {
		return -1
	}
	return proof.DyCmp(proof.DyMul(a.num, b.den), proof.DyMul(b.num, a.den))
}

func surfacePointWork(work uint64) error {
	if work > maxSurfacePoints {
		return proofbound.WithWorkLimit(fmt.Errorf("%w: mesh surface needs more than %d point tests", decaderr.ErrUnsupported, maxSurfacePoints), "mesh surface points", work, maxSurfacePoints)
	}
	return nil
}

func (s *Surface) pointReading(points []r3.Vec, ties []pointSlot, minimum dyFraction) (SurfaceReading, error) {
	exact := newLazyVertices(s.verts)
	var best pairWitness
	for _, tie := range ties {
		x := s.simplices[s.tree.order[tie.slot]]
		var corners [3]ratVec
		for i := 0; i <= int(x.kind); i++ {
			corners[i] = exact.at(int(x.v[i]))
		}
		p := exactVec(points[tie.point])
		d, foot, err := pointSimplexNearest(p, corners, x.kind)
		if err != nil {
			return SurfaceReading{}, err
		}
		w := pairWitness{distance: d, a: p, b: foot}
		if w.better(best) {
			best = w
		}
	}
	if best.distance == nil {
		return SurfaceReading{}, fmt.Errorf("%w: point distance found no surface", decaderr.ErrUnsupported)
	}
	return surfaceReading(minimum.rat(), best.a, best.b, proof.FloatRat(s.bound))
}
