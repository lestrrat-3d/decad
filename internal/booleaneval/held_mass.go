package booleaneval

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/measurement"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// TightenMass gives body, built from ev, the volume and centroid the operands'
// own readings give, and the area ev reads, where they are tighter than those of its mesh.
func (ev *Evaluation) TightenMass(ctx context.Context, body *topo.Body) error {
	if ev.box != nil && ev.box.Bound.Base() < body.Bounds.Bound.Base() {
		body.Bounds = *ev.box
	}
	if ev.area != nil {
		if err := heldmass.TighterArea(body, *ev.area); err != nil {
			return err
		}
	}
	if ev.touching != nil {
		area, ok, err := ev.touching(ctx, body.Area.Bound.Base())
		if err != nil {
			return err
		}
		if ok {
			if err := heldmass.TighterArea(body, area); err != nil {
				return err
			}
		}
	}
	if ev.mass == nil {
		return nil
	}
	reading, err := ev.mass(ctx)
	if err != nil || reading == nil {
		return err
	}
	return heldmass.Tighter(body, *reading)
}

// DropMass forgets the operands' readings, for a caller that changes ev's mesh.
func (ev *Evaluation) DropMass() { ev.mass, ev.area, ev.box, ev.touching = nil, nil, nil, nil }

// touchingArea is the area reading of a Union with a coplanar contact (evaluator §9 "Coplanar contact"), made once
// the result's own area bound is known. ok is false where the reading's bound would reach limit.
type touchingArea func(ctx context.Context, limit float64) (measurement.Measurement, bool, error)

// pairArea reads the area of a Cut or a Union from its operands' stated ones
// (heldmass.BooleanArea), and that of an Intersect from the held result
// (heldmass.CommonArea). ok is false where no reading follows. unclear is the
// area of the close parts (meshbool.CloseArea).
func pairArea(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, ma, mb *topo.Mesh, bmA, bmB *meshbool.BoolMesh,
	stitched *meshbool.StitchedMesh) (_ measurement.Measurement, unclear float64, ok bool, _ error) {
	budget := proofbound.NewWorkBudget(ctx)
	boxA, err := heldBox(budget, ma)
	if err != nil {
		return measurement.Measurement{}, 0, false, err
	}
	boxB, err := heldBox(budget, mb)
	if err != nil {
		return measurement.Measurement{}, 0, false, err
	}
	near := func(boundA, boundB []float64) (float64, error) {
		return meshbool.CloseArea(ctx, bmA, bmB, boundA, boundB)
	}
	round := proofbound.AbsSumUpper(stitched.RoundingAreaBound(), stitched.MoveArea)
	held := heldmass.Held{Verts: stitched.Verts, Tris: stitched.Tris}
	if op == meshbool.OpIntersect {
		return heldmass.CommonArea(budget, areaOperand(a, ma, bmA, boxA), areaOperand(b, mb, bmB, boxB), held, round, near)
	}
	return heldmass.BooleanArea(budget, op == meshbool.OpUnion, areaOperand(a, ma, bmA, boxA), areaOperand(b, mb, bmB, boxB), held, round, near)
}

// unionAreaWithin is pairArea of a Union with a coplanar contact whose bound stays under limit. No mesh is shifted,
// and the close parts read two sheets of which the Union keeps one as they lie (meshbool.Shifted.SheetsAtRest).
func unionAreaWithin(ctx context.Context, a, b *topo.Body, ma, mb *topo.Mesh, bmA, bmB *meshbool.BoolMesh,
	stitched *meshbool.StitchedMesh, limit float64) (measurement.Measurement, bool, error) {
	budget := proofbound.NewWorkBudget(ctx)
	boxA, err := heldBox(budget, ma)
	if err != nil {
		return measurement.Measurement{}, false, err
	}
	boxB, err := heldBox(budget, mb)
	if err != nil {
		return measurement.Measurement{}, false, err
	}
	near := func(boundA, boundB []float64, room float64) (float64, error) {
		return meshbool.CloseAreaShifted(ctx, bmA, bmB, boundA, boundB,
			meshbool.Shifted{Op: meshbool.OpUnion, SheetsAtRest: true, Limit: room})
	}
	round := proofbound.AbsSumUpper(stitched.RoundingAreaBound(), stitched.MoveArea)
	held := heldmass.Held{Verts: stitched.Verts, Tris: stitched.Tris}
	return heldmass.UnionAreaWithin(budget, areaOperand(a, ma, bmA, boxA), areaOperand(b, mb, bmB, boxB), held, round, limit, near)
}

// closeParts bounds the area of the facets of bmA and bmB whose side of the other true body the held meshes do not
// show (meshbool.CloseArea), for a second mesh that was shifted by at most move and so gets no area reading. Every
// facet counts with its own bound, and one of bmB with move more, by which its mesh lies off its operand.
func closeParts(ctx context.Context, ma, mb *topo.Mesh, bmA, bmB *meshbool.BoolMesh, by meshbool.Shifted) (float64, error) {
	move := by.Shift
	if err := proofbound.NewWorkBudget(ctx).SpendWork(uint64(len(bmB.FacetBound))); err != nil {
		return 0, err
	}
	boundB := wholeBounds(mb, bmB)
	if move > 0 {
		boundB = slices.Clone(boundB)
		for i, b := range boundB {
			boundB[i] = proofbound.AbsSumUpper(b, move)
		}
	}
	return meshbool.CloseAreaShifted(ctx, bmA, bmB, wholeBounds(ma, bmA), boundB, by)
}

// wholeBounds is each facet's bound for an area reading. That of an earlier Boolean's mesh m covers its corners' vertex
// bounds, not the smaller figure of the mesh's flat record (agent-docs/faceted-vertex-bounds-design.md §3.8).
func wholeBounds(m *topo.Mesh, bm *meshbool.BoolMesh) []float64 {
	if !m.HoldsFlatRecord() {
		return bm.FacetBound
	}
	out := slices.Clone(bm.FacetBound)
	for t, tri := range bm.Tris {
		out[t] = max(out[t], bm.VertexBound[tri[0]], bm.VertexBound[tri[1]], bm.VertexBound[tri[2]])
	}
	return out
}

// areaOperand is body's prepared mesh bm for heldmass.BooleanArea. box holds the
// true body.
func areaOperand(body *topo.Body, m *topo.Mesh, bm *meshbool.BoolMesh, box topo.Box) heldmass.AreaOperand {
	op := heldmass.AreaOperand{Held: heldmass.Held{Verts: bm.Verts, Tris: bm.Tris}, Src: bm.Src, Bound: wholeBounds(m, bm),
		Slack: m.AreaSlack, Runs: m.Runs, Box: box, Stated: body.Area}
	// An earlier Boolean's many small facets would each add their own charge, more than the mesh's slack in all.
	if bm.PlanarOwn != nil && !m.HoldsFlatRecord() {
		// Chording moves a planar face only within its reach of a chord
		// (topo.PlanarRecord). Clear of them the facet stands for the triangle
		// on its corners' true points, within its planar bound.
		op.Flat = func(t int, box topo.Box) (float64, bool) {
			return bm.PlanarOwn[t], !math.IsInf(bm.PlanarOwn[t], 1) &&
				meshbool.ChordClear(box.Lo, box.Hi, bm.PlanarChords[t], bm.PlanarReach[t])
		}
	}
	return op
}

// locatedPair is what the volume errors of two operand meshes give a Boolean
// (agent-docs/evaluator-design.md §9 "Mass from the operands"): the errors of
// both located for the result, and near, the part of them that can change the
// volume the operands share. box holds both operands, held and true.
type locatedPair struct {
	cells []topo.ErrorCell
	rest  float64
	near  float64
	box   topo.Box
}

// locatePair reads the located errors of ma and mb. An error of one operand
// changes the shared volume only inside the other operand.
func locatePair(budget *proofbound.WorkBudget, ma, mb *topo.Mesh) (locatedPair, error) {
	boxA, err := heldBox(budget, ma)
	if err != nil {
		return locatedPair{}, err
	}
	boxB, err := heldBox(budget, mb)
	if err != nil {
		return locatedPair{}, err
	}
	ea, eb := locatedError(ma, boxA), locatedError(mb, boxB)
	inB, err := ea.Within(budget, boxB)
	if err != nil {
		return locatedPair{}, err
	}
	inA, err := eb.Within(budget, boxA)
	if err != nil {
		return locatedPair{}, err
	}
	if err := budget.SpendWork(uint64(len(ea.Cells) + len(eb.Cells))); err != nil {
		return locatedPair{}, err
	}
	out := locatedPair{near: proofbound.AbsSumUpper(inA, inB)}
	ca, restA := recorded(ea, ma, boxA)
	cb, restB := recorded(eb, mb, boxB)
	out.rest = proofbound.AbsSumUpper(restA, restB)
	out.cells = append(append(make([]topo.ErrorCell, 0, len(ca)+len(cb)), ca...), cb...)
	if out.cells, err = topo.MergeCells(budget, out.cells); err != nil {
		return locatedPair{}, err
	}
	out.box = boxA.With(boxB)
	return out, nil
}

// heldBox is a box holding both the mesh and the true body, whose boundary lies
// within Bound of the mesh.
func heldBox(budget *proofbound.WorkBudget, m *topo.Mesh) (topo.Box, error) {
	if err := budget.SpendWork(uint64(len(m.Vertices))); err != nil {
		return topo.Box{}, err
	}
	return topo.BoxOf(m.Vertices...).Grown(m.Bound), nil
}

// recorded is what a Boolean's result keeps of the error record e of its operand m: the record itself, or the one
// cell of a mesh that states none where the cells serve only here (topo.LocatedError).
func recorded(e *topo.LocatedError, m *topo.Mesh, box topo.Box) ([]topo.ErrorCell, float64) {
	if e.Here {
		e = wholeError(m, box)
	}
	return e.Cells, e.Rest
}

// locatedError is the error record of m, or its whole error in the one box of
// the body when m states none.
func locatedError(m *topo.Mesh, box topo.Box) *topo.LocatedError {
	if e := m.Located.Of(m.Vertices, m.Triangles, m.VolSymDiff); e != nil {
		return e
	}
	return wholeError(m, box)
}

// wholeError is m's whole volume error in box.
func wholeError(m *topo.Mesh, box topo.Box) *topo.LocatedError {
	var cells []topo.ErrorCell
	if m.VolSymDiff > 0 {
		cells = []topo.ErrorCell{{Box: box, Volume: m.VolSymDiff}}
	}
	return topo.NewLocatedError(m.Vertices, m.Triangles, m.VolSymDiff, cells, 0)
}

// mass reads the result's volume and centroid from the operands' own readings.
// It is nil where that cannot be tighter than held, the bound the result's mesh
// gives the volume: an operand kept apart must state its volume more tightly
// than its mesh does.
func (p locatedPair) mass(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, ma, mb *topo.Mesh,
	result heldmass.Held, round, moved, held float64) (*heldmass.Reading, error) {
	var sources []heldmass.Source
	bound := proofbound.AbsSumUpper(p.near, round)
	add := func(n *topo.Body, m *topo.Mesh) {
		bound = proofbound.AbsSumUpper(bound, n.Volume.Bound.Base())
		sources = append(sources, heldmass.Source{Reading: heldmass.Of(n), Held: heldmass.Held{Verts: m.Vertices, Tris: m.Triangles}})
	}
	switch op {
	case meshbool.OpCut:
		add(a, ma)
	case meshbool.OpUnion:
		add(a, ma)
		add(b, mb)
	case meshbool.OpIntersect:
	default:
		return nil, nil //nolint:nilnil // no other operation reads its operands' mass
	}
	if !(bound < held) {
		return nil, nil //nolint:nilnil // the result's own mesh reads at least as tightly
	}
	r, ok, err := heldmass.Boolean(ctx, sources, result, p.near, round, p.box.Grown(moved))
	if err != nil || !ok {
		return nil, err
	}
	return &r, nil
}
