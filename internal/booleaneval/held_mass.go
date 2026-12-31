package booleaneval

import (
	"context"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/facetedrecord"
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
	if ev.mass == nil {
		return nil
	}
	if ev.area != nil {
		if err := heldmass.TighterArea(body, *ev.area); err != nil {
			return err
		}
	}
	reading, err := ev.mass(ctx)
	if err != nil || reading == nil {
		return err
	}
	return heldmass.Tighter(body, *reading)
}

// DropMass forgets the operands' readings, for a caller that changes ev's mesh.
func (ev *Evaluation) DropMass() { ev.mass, ev.area, ev.box, ev.flushArea = nil, nil, nil, nil }

// PublishFlushArea makes the area read beside a coplanar contact the one body publishes, where it is tighter than
// body's own (topo.Body.ReadArea). body's own area stays what every copy and later operation reads, so this refuses
// nothing. Call it once body.Area is final.
func (ev *Evaluation) PublishFlushArea(body *topo.Body) {
	if ev.flushArea != nil {
		heldmass.PublishArea(body, *ev.flushArea)
	}
}

// pairArea reads the area of a Cut or a Union from its operands' stated ones
// (heldmass.BooleanArea), and that of an Intersect from the held result
// (heldmass.CommonArea). ok is false where no reading follows. unclear is the
// area of the close parts (meshbool.CloseArea).
//
// flush reads beside a coplanar contact: facets in one plane count only beside
// their edges, and an operand's ReadArea, where it has one, is its stated area.
func pairArea(ctx context.Context, op meshbool.OperationKind, a, b *topo.Body, ma, mb *topo.Mesh, bmA, bmB *meshbool.BoolMesh,
	stitched *meshbool.StitchedMesh, flush bool) (_ measurement.Measurement, unclear float64, ok bool, _ error) {
	budget := proofbound.NewWorkBudget(ctx)
	boxA, err := heldBox(budget, ma)
	if err != nil {
		return measurement.Measurement{}, 0, false, err
	}
	boxB, err := heldBox(budget, mb)
	if err != nil {
		return measurement.Measurement{}, 0, false, err
	}
	by := meshbool.Shifted{OnePlane: flush}
	if !flush {
		// A corner of an unsettled rim has a bound that need not reach its true corner.
		by.CornerA, by.CornerB = rimsSettled(a), rimsSettled(b)
	}
	near := func(boundA, boundB []float64) (float64, error) {
		return meshbool.CloseAreaShifted(ctx, bmA, bmB, boundA, boundB, by)
	}
	opA, opB := areaOperand(a, ma, bmA, boxA), areaOperand(b, mb, bmB, boxB)
	if flush {
		if a.ReadArea != nil {
			opA.Stated = *a.ReadArea
		}
		if b.ReadArea != nil {
			opB.Stated = *b.ReadArea
		}
	}
	round := proofbound.AbsSumUpper(stitched.RoundingAreaBound(), stitched.MoveArea)
	held := heldmass.Held{Verts: stitched.Verts, Tris: stitched.Tris}
	if op == meshbool.OpIntersect {
		return heldmass.CommonArea(budget, opA, opB, held, round, near)
	}
	return heldmass.BooleanArea(budget, op == meshbool.OpUnion, opA, opB, held, round, near)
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
// volume the operands share, from the places proven for them. least and every mass reading charge near.
type locatedPair struct {
	cells []topo.ErrorCell
	rest  float64
	near  float64
	// least bounds the symmetric difference of the held and the true result, from the places proven for the errors.
	least float64
	// box holds both held operands and, where placed is set, every point where the true shared solid and the held one differ.
	box    topo.Box
	placed bool
	// whole holds the true result, or is nil where nothing proves such a box.
	whole *topo.Box
}

// locatePair reads the located errors of ma and mb. An error of one operand
// changes the shared volume only inside the other operand. a and b are the
// operands, and round is the volume the result's rounding swept.
func locatePair(budget *proofbound.WorkBudget, op meshbool.OperationKind, a, b *topo.Body, ma, mb *topo.Mesh, round float64) (locatedPair, error) {
	boxA, err := heldBox(budget, ma)
	if err != nil {
		return locatedPair{}, err
	}
	boxB, err := heldBox(budget, mb)
	if err != nil {
		return locatedPair{}, err
	}
	ea, eb := locatedError(a, ma, boxA), locatedError(b, mb, boxB)
	if err := budget.SpendWork(2 * uint64(len(ea.Cells)+len(eb.Cells))); err != nil {
		return locatedPair{}, err
	}
	wholeA, wholeB := enclosure(a, ea, boxA), enclosure(b, eb, boxB)
	near := sharedSymDiff(ea, eb, boxA, boxB, wholeA, wholeB)
	out := locatedPair{near: near, least: provenSymDiff(op, ma.VolSymDiff, near, eb, boxA, round), box: boxA.With(boxB)}
	out.enclose(op, wholeA, wholeB)
	ca, restA := recorded(ea, a, ma, boxA)
	cb, restB := recorded(eb, b, mb, boxB)
	out.rest = proofbound.AbsSumUpper(restA, restB)
	out.cells = append(append(make([]topo.ErrorCell, 0, len(ca)+len(cb)), ca...), cb...)
	if out.cells, err = topo.MergeCells(budget, out.cells); err != nil {
		return locatedPair{}, err
	}
	return out, nil
}

// enclose states box, placed and whole from the operands' enclosures. The true shared solid lies in both true operands, and the held one in
// both held ones, so a point where they differ lies in both enclosures. One enclosure is therefore enough for it. A Cut's
// result lies in its target.
func (p *locatedPair) enclose(op meshbool.OperationKind, wholeA, wholeB *topo.Box) {
	shared := wholeA
	switch {
	case wholeA != nil && wholeB != nil:
		shared = nil
		if common, meet := wholeA.Common(*wholeB); meet {
			shared = &common
		}
	case wholeB != nil:
		shared = wholeB
	}
	p.placed = wholeA != nil || wholeB != nil
	if shared != nil {
		p.box = p.box.With(*shared)
	}
	switch op {
	case meshbool.OpCut:
		p.whole = wholeA
	case meshbool.OpIntersect:
		p.whole = shared
	case meshbool.OpUnion:
		if wholeA != nil && wholeB != nil {
			both := wholeA.With(*wholeB)
			p.whole = &both
		}
	}
}

// enclosure is a box proven to hold body and its mesh, whose error record is e, or nil. box is heldBox of that mesh, which is such a
// box for an analytic body (wholeError).
func enclosure(body *topo.Body, e *topo.LocatedError, box topo.Box) *topo.Box {
	if _, faceted := body.Payload.(facetedrecord.Payload); !faceted {
		return &box
	}
	if whole, ok := e.Enclosure(box); ok {
		return &whole
	}
	return nil
}

// sharedSymDiff bounds the volume where the operands' true shared solid A∩B and the held one A′∩B′ differ. That is in
// E_A∩B and in E_B∩A′, and as well in E_B∩A and in E_A∩B′ (provenSymDiff). B itself lies in B′ and E_B,
// and in wholeB where that is set. A′ and B′ lie in boxA and boxB.
func sharedSymDiff(ea, eb *topo.LocatedError, boxA, boxB topo.Box, wholeA, wholeB *topo.Box) float64 {
	// The parts of E_B with no proven cell are in the second term whole, so the first may leave them out.
	return min(proofbound.AbsSumUpper(eb.WithinProven(boxA, nil, nil), ea.WithinProven(boxB, eb, wholeB)),
		proofbound.AbsSumUpper(eb.WithinProven(boxA, ea, wholeA), ea.WithinProven(boxB, nil, nil)))
}

// provenSymDiff bounds the symmetric difference of a Boolean's held solid and its true one, or is +Inf where the operands'
// own sum is the bound, as for a Union (agent-docs/evaluator-design.md §9 "Held result"). A′ and B′ are the held meshes, A
// and B the true operands, and E_A and E_B their errors, symA bounding E_A's volume. shared is sharedSymDiff.
//
// Outside E_A, a point is in A exactly when it is in A′. So A−B and A′−B′ differ only in E_A and in E_B∩A′, and A∩B and
// A′∩B′ only in E_A∩B and in E_B∩A′. B itself lies in B′ and E_B. No box has to hold a true operand: what a mesh misses is
// in its error, whose cells say where.
func provenSymDiff(op meshbool.OperationKind, symA, shared float64, eb *topo.LocatedError, boxA topo.Box, round float64) float64 {
	switch op {
	case meshbool.OpCut:
		return proofbound.AbsSumUpper(symA, eb.WithinProven(boxA, nil, nil), round)
	case meshbool.OpIntersect:
		return proofbound.AbsSumUpper(shared, round)
	default:
		return math.Inf(1)
	}
}

// heldBox is the box of the mesh grown by its bound. It holds the true body too, but for a lump that a faceted body's mesh
// lost (enclosure).
func heldBox(budget *proofbound.WorkBudget, m *topo.Mesh) (topo.Box, error) {
	if err := budget.SpendWork(uint64(len(m.Vertices))); err != nil {
		return topo.Box{}, err
	}
	return topo.BoxOf(m.Vertices...).Grown(m.Bound), nil
}

// recorded is what a Boolean's result keeps of the error record e of its operand m: the record itself, or the one
// cell of a mesh that states none where the cells serve only here (topo.LocatedError).
func recorded(e *topo.LocatedError, body *topo.Body, m *topo.Mesh, box topo.Box) ([]topo.ErrorCell, float64) {
	if e.Here {
		e = wholeError(body, m, box)
	}
	return e.Cells, e.Rest
}

// locatedError is the error record of m, or its whole error in the one box of
// the body when m states none.
func locatedError(body *topo.Body, m *topo.Mesh, box topo.Box) *topo.LocatedError {
	if e := m.Located.Of(m.Vertices, m.Triangles, m.VolSymDiff); e != nil {
		return e
	}
	return wholeError(body, m, box)
}

// wholeError is the whole volume error of m, the mesh of body, in box. An analytic mesh proves that box: its bound holds
// both ways (agent-docs/tessellation-design.md §1). A faceted body's does not (booloperand.IntersectionEnclosure).
func wholeError(body *topo.Body, m *topo.Mesh, box topo.Box) *topo.LocatedError {
	var cells []topo.ErrorCell
	if m.VolSymDiff > 0 {
		_, faceted := body.Payload.(facetedrecord.Payload)
		cells = []topo.ErrorCell{{Box: box, Volume: m.VolSymDiff, Assumed: faceted}}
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
	r.VolumeOnly = !p.placed
	return &r, nil
}
