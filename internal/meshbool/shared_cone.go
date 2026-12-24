package meshbool

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/flushface"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/surfacenormal"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// SharedCones names the face pairs of two prepared operands whose copies of one cone the caller moved apart
// (agent-docs/shared-cone-join-design.md). The held facets of such a pair do not meet. The proximity gate reads the
// pair as decided when the true faces provably lie on one cone and their outlines keep their arrangement.
type SharedCones struct {
	ops   [2]*flushOperand
	apart map[[2]*topo.Face]struct{}
}

// AttachSharedCones gives the first operand bmA the pairs that apart names, each a face of ma and one of mb.
func AttachSharedCones(ma, mb *topo.Mesh, bmA, bmB *BoolMesh, planarA, planarB func(*topo.Face) bool,
	apart map[[2]*topo.Face]struct{}) {
	bmA.SharedCones = &SharedCones{apart: apart,
		ops: [2]*flushOperand{newFlushOperand(ma, bmA, planarA), newFlushOperand(mb, bmB, planarB)}}
}

// decided reports whether the pair of faces fa and fb needs no reading of its facets.
func (s *SharedCones) decided(budget *proofbound.WorkBudget, fa, fb faceFacets) (bool, error) {
	if s == nil {
		return false, nil
	}
	if _, ok := s.apart[[2]*topo.Face{fa.source, fb.source}]; !ok {
		return false, nil
	}
	cone, ok := fa.source.Denoted.ExactCone()
	if !ok {
		return false, nil
	}
	if other, ok := fb.source.Denoted.ExactCone(); !ok || !cone.Same(other) {
		return false, nil
	}
	_, w, _ := fa.source.Denoted.ExactAxis()
	view, ok := newAxisView(cone.Apex, w, fa.source.Denoted)
	if !ok {
		return false, nil
	}
	var outlines [2][]flushface.SectionEdge
	for k, f := range [2]faceFacets{fa, fb} {
		var err error
		outlines[k], err = s.ops[k].sectionOutline(budget, s.ops[k].bm.Src[f.facets[0]], cone, view)
		if err != nil || outlines[k] == nil {
			return false, err
		}
	}
	return flushface.SectionsClear(budget, outlines[0], outlines[1])
}

// axisView projects points along a cone's axis onto two orthogonal vectors of one length, exactly but for one
// rounding. scale is that length, rounded up.
type axisView struct {
	origin, u, v [3]*big.Rat
	scale        float64
}

func newAxisView(origin, w [3]*big.Rat, r *surfacenormal.Revolved) (axisView, bool) {
	u, okU := pointVec(r.Basis[0])
	v, okV := pointVec(r.Basis[1])
	if !okU || !okV || ratDot(u, w).Sign() != 0 {
		return axisView{}, false
	}
	sq, _ := ratDot(u, u).Float64()
	scale := proofbound.UpRound(math.Sqrt(math.Nextafter(sq, math.Inf(1))))
	return axisView{origin: origin, u: u, v: v, scale: scale}, scale > 0 && !proofbound.IsNonFinite(scale)
}

func (a axisView) at(bm *BoolMesh, vertex int) ([2]float64, float64) {
	d := ratSub(ratVec(bm.Verts[vertex]), a.origin)
	x, _ := ratDot(d, a.u).Float64()
	y, _ := ratDot(d, a.v).Float64()
	return [2]float64{x, y}, (math.Abs(x) + math.Abs(y)) * 0x1p-52
}

// sectionOutline is face s's held outline seen along the cone's axis, or nil when it has no edge.
func (op *flushOperand) sectionOutline(budget *proofbound.WorkBudget, s int, cone surfacenormal.ExactCone,
	view axisView) ([]flushface.SectionEdge, error) {
	f := op.head(s)
	if f == nil {
		return nil, nil
	}
	edges, err := op.heldOutline(budget, f)
	if err != nil {
		return nil, err
	}
	sections := map[int]bool{}
	var out []flushface.SectionEdge
	for _, e := range edges {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		section, seen := sections[e.g]
		if !seen {
			section = op.cutsSection(e.g, cone)
			sections[e.g] = section
		}
		a, ra := view.at(op.bm, e.a)
		b, rb := view.at(op.bm, e.b)
		bound := func(beta float64) float64 {
			return proofbound.AbsSumUpper(proofbound.ProductUpper(beta, view.scale), ra, rb)
		}
		se := flushface.SectionEdge{VA: e.a, VB: e.b, A: a, B: b, Side: e.g, Section: section,
			W: bound(max(op.bm.VertexBound[e.a], op.bm.VertexBound[e.b])), RA: math.Inf(1), RB: math.Inf(1)}
		if op.analytic {
			se.RA, se.RB = bound(op.bm.VertexBound[e.a]), bound(op.bm.VertexBound[e.b])
		}
		out = append(out, se)
	}
	return out, nil
}

// cutsSection reports whether face g's true surface meets the cone in one plane: g is planar, or it is a surface of
// revolution about the cone's own axis, and a connected edge between the two is then part of one circle about it.
func (op *flushOperand) cutsSection(g int, cone surfacenormal.ExactCone) bool {
	f := op.head(g)
	if f == nil || f.source == nil {
		return false
	}
	if f.planar {
		return true
	}
	origin, axis, ok := f.source.Denoted.ExactAxis()
	if !ok || !cone.OnAxis(origin, axis) {
		return false
	}
	if f.source.Denoted.Circular {
		return true
	}
	if other, ok := f.source.Denoted.ExactCone(); ok {
		return !cone.Same(other)
	}
	return f.source.Denoted.ExactSquare()
}
