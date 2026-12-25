package booleaneval

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/heldmass"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// TightenMass gives body, built from ev, the volume and centroid the operands'
// own readings give, and the area of a closed form, where they are tighter than those of its mesh.
func (ev *Evaluation) TightenMass(ctx context.Context, body *topo.Body) error {
	if ev.mass == nil {
		return nil
	}
	reading, err := ev.mass(ctx)
	if err != nil || reading == nil {
		return err
	}
	if ev.area != nil {
		if err := heldmass.TighterArea(body, *ev.area); err != nil {
			return err
		}
	}
	return heldmass.Tighter(body, *reading)
}

// DropMass forgets the operands' readings, for a caller that changes ev's mesh.
func (ev *Evaluation) DropMass() { ev.mass, ev.area = nil, nil }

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
	out := locatedPair{rest: proofbound.AbsSumUpper(ea.Rest, eb.Rest), near: proofbound.AbsSumUpper(inA, inB)}
	out.cells = append(append(make([]topo.ErrorCell, 0, len(ea.Cells)+len(eb.Cells)), ea.Cells...), eb.Cells...)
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

// locatedError is the error record of m, or its whole error in the one box of
// the body when m states none.
func locatedError(m *topo.Mesh, box topo.Box) *topo.LocatedError {
	if e := m.Located.Of(m.Vertices, m.Triangles, m.VolSymDiff); e != nil {
		return e
	}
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
