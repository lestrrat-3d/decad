package meshbool

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/flushface"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// ContactSupport reads the sides and the enclosing box of a certified Union
// operand for use when carrying its source proof into the result.
func ContactSupport(m *BoolMesh) ([]CapSide, *flushface.ContactRegion, bool) {
	op, k := supportOperand(m)
	region, ok := contactRegion(op)
	return m.Flush.sides[k], region, ok
}

// ContactFaceBounds bounds the true and held face, including when that face
// loses its source group in the certified join.
func ContactFaceBounds(m *BoolMesh, face *topo.Face) (flushface.ContactRegion, bool) {
	op, _ := supportOperand(m)
	src, ok := op.srcOf(face)
	if !ok {
		return flushface.ContactRegion{}, false
	}
	bound, ok := op.m.FaceBound[face]
	if !ok || proofbound.IsNonFinite(bound) {
		return flushface.ContactRegion{}, false
	}
	facets := op.facetsOf[src]
	box := paddedFacetBox(m.Boxes[facets[0]], max(bound, m.FacetBound[facets[0]]))
	for _, t := range facets[1:] {
		next := paddedFacetBox(m.Boxes[t], max(bound, m.FacetBound[t]))
		box[0] = r3.Vec{X: min(box[0].X, next[0].X), Y: min(box[0].Y, next[0].Y), Z: min(box[0].Z, next[0].Z)}
		box[1] = r3.Vec{X: max(box[1].X, next[1].X), Y: max(box[1].Y, next[1].Y), Z: max(box[1].Z, next[1].Z)}
	}
	return flushface.EncloseContactBox(box), proofbound.FiniteVec(box[0]) && proofbound.FiniteVec(box[1])
}

func supportOperand(m *BoolMesh) (*flushOperand, int) {
	if m.Flush.ops[0].bm == m {
		return m.Flush.ops[0], 0
	}
	return m.Flush.ops[1], 1
}

func paddedFacetBox(box [2]r3.Vec, reach float64) [2]r3.Vec {
	lo, hi := box[0], box[1]
	outLo := func(x float64) float64 { return math.Nextafter(x-reach, math.Inf(-1)) }
	outHi := func(x float64) float64 { return math.Nextafter(x+reach, math.Inf(1)) }
	return [2]r3.Vec{{X: outLo(lo.X), Y: outLo(lo.Y), Z: outLo(lo.Z)},
		{X: outHi(hi.X), Y: outHi(hi.Y), Z: outHi(hi.Z)}}
}

// ContactOutline saves a bounded source outline on its certified support.
func ContactOutline(m *BoolMesh, side CapSide) (*flushface.Outline, error) {
	if side.Outline != nil {
		return side.Outline, nil
	}
	op, _ := supportOperand(m)
	src, ok := op.srcOf(side.Face)
	if !ok {
		return nil, nil //nolint:nilnil // no bounded source outline is available
	}
	f := op.head(src)
	budget := m.Flush.budget
	on, err := op.faceOnSide(budget, f, side)
	if err != nil || !on {
		return nil, err
	}
	if err := op.readOutline(budget, f); err != nil {
		return nil, err
	}
	if proofbound.IsNonFinite(f.outline.Reach()) {
		return nil, nil //nolint:nilnil // no bounded source outline is available
	}
	return &f.outline, nil
}

// localOutline uses the source outline only where the result retains exactly
// those held edges and the partner clears all excluded source material.
func (ff *FlushFaces) localOutline(k int, side CapSide, held flushface.Outline,
) (flushface.Outline, flushface.Outline, bool, error) {
	out := *side.Outline
	local := flushface.Outline{Axis: out.Axis}
	region, ok := contactRegion(ff.ops[1-k])
	if !ok || held.Axis != out.Axis {
		return out, local, false, nil
	}
	reach := out.Reach()
	for _, box := range side.Excluded {
		if region.Within(box, reach) {
			return out, local, false, nil
		}
	}
	near := func(e flushface.Edge) bool {
		return region.Within(flushface.EncloseContact([]r3.Vec{e.A, e.B}, 0), reach)
	}
	edges := map[[2]r3.Vec]struct{}{}
	for _, e := range out.Edges {
		if err := ff.budget.Step(); err != nil {
			return out, local, false, err
		}
		if near(e) {
			edges[[2]r3.Vec{e.A, e.B}] = struct{}{}
			local.Edges = append(local.Edges, e)
		}
	}
	for _, e := range held.Edges {
		if err := ff.budget.Step(); err != nil {
			return out, local, false, err
		}
		if !near(e) {
			continue
		}
		key := [2]r3.Vec{e.A, e.B}
		if _, ok := edges[key]; !ok {
			return out, local, false, nil
		}
		delete(edges, key)
	}
	return out, local, len(edges) == 0, nil
}

func (ff *FlushFaces) inLocalHeldOutlines(p r3.Vec, a, b CapSide, fx, fy *flushFace) (bool, error) {
	for k, side := range [2]CapSide{a, b} {
		if side.Outline == nil {
			continue
		}
		f := [2]*flushFace{fx, fy}[k]
		ok, err := flushface.Deep(ff.budget, f.outline, p, 0)
		if err != nil || !ok {
			return false, err
		}
	}
	return true, nil
}

func contactRegion(op *flushOperand) (*flushface.ContactRegion, bool) {
	_, pad, ok := heldRegionWithPad(op)
	if !ok {
		return nil, false
	}
	region := flushface.EncloseContact(op.bm.Verts, pad)
	return &region, true
}
