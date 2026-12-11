package decad

import (
	"context"
	"fmt"
	"math"
	"unsafe"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/r3"
)

// circlePlacementWitness records what Transform actually passed to Placed.
type circlePlacementWitness struct {
	source, placed   *Body
	motion, composed r3.Transform
}

type circlePlacementSnapshot struct {
	budget                   *proofbound.ReplayBudget
	witness                  *circlePlacementWitness
	operation                *Operation
	source, placed           *Body
	motion, composed         r3.Transform
	sourceFaces, placedFaces *prismrecord.CircleBuildFacesSnapshot
}

var errCirclePlacementReplay = fmt.Errorf("%w: circle placement evidence changed", ErrUnsupported)

func captureCirclePlacement(ctx context.Context, d *Document, placed *Body, budget *proofbound.ReplayBudget) (*circlePlacementSnapshot, error) {
	if d == nil || placed == nil || budget == nil || !budget.IsCircleReplay() {
		return nil, errCirclePlacementReplay
	}
	if err := budget.SpendWork(ctx, 64); err != nil {
		return nil, err
	}
	w := d.circlePlacementOf(placed)
	if w == nil || w.source == nil || w.placed != placed {
		return nil, errCirclePlacementReplay
	}
	a, err := prismrecord.CaptureCircleBuildFaces(ctx, bodyNode(w.source), d.circleBuildOf(w.source), budget)
	if err != nil {
		return nil, err
	}
	b, err := prismrecord.CaptureCircleBuildFaces(ctx, bodyNode(placed), d.circleBuildOf(placed), budget)
	if err != nil {
		return nil, err
	}
	if err := budget.ReserveRecords(ctx, 1); err != nil {
		return nil, err
	}
	if err := budget.ReserveArray(ctx, 1, uint64(unsafe.Sizeof(circlePlacementSnapshot{}))); err != nil {
		return nil, err
	}
	d.n.LiveMu.RLock()
	op := d.producers[placed]
	d.n.LiveMu.RUnlock()
	s := &circlePlacementSnapshot{budget: budget, witness: w, operation: op, source: w.source, placed: placed,
		motion: w.motion, composed: w.composed, sourceFaces: a, placedFaces: b}
	if err := s.revalidate(ctx, d, budget); err != nil {
		return nil, err
	}
	return s, nil
}

// revalidate authenticates held composition and history, not its rounding bound.
func (s *circlePlacementSnapshot) revalidate(ctx context.Context, d *Document, budget *proofbound.ReplayBudget) error {
	if s == nil || d == nil || budget == nil || budget != s.budget || s.source == nil || s.placed == nil || s.witness == nil {
		return errCirclePlacementReplay
	}
	if err := budget.SpendWork(ctx, 1024); err != nil {
		return err
	}
	w := s.witness
	if d.circlePlacementOf(s.placed) != w || w.source != s.source || w.placed != s.placed ||
		!sameCircleTransform(w.motion, s.motion) || !sameCircleTransform(w.composed, s.composed) ||
		s.source.n.Doc != &d.n || s.placed.n.Doc != &d.n || bodyNode(s.source).ReadPayload() == nil || bodyNode(s.placed).ReadPayload() == nil {
		return errCirclePlacementReplay
	}
	d.n.LiveMu.RLock()
	op := d.producers[s.placed]
	valid := op != nil && op == s.operation && op.doc == &d.n && op.kind == OperationTransform &&
		len(op.inputs) == 1 && op.inputs[0].Body == s.source && op.inputs[0].Role == operationRoleSource &&
		op.inputs[0].Use == InputConsumed && len(op.outputs) == 1 && op.outputs[0] == s.placed
	d.n.LiveMu.RUnlock()
	if !valid {
		return errCirclePlacementReplay
	}
	equal, err := prismrecord.SameCircleSource(ctx, s.sourceFaces, s.placedFaces, bodyNode(s.source), bodyNode(s.placed), budget)
	if err != nil {
		return err
	}
	if !equal {
		return errCirclePlacementReplay
	}
	composed, err := bodyNode(s.source).ReadPayload().Transform().Then(s.motion)
	if err != nil || !sameCircleTransform(composed, s.composed) || !sameCircleTransform(bodyNode(s.placed).ReadPayload().Transform(), s.composed) {
		return errCirclePlacementReplay
	}
	return nil
}

func sameCircleTransform(a, b r3.Transform) bool {
	av, bv := a.Basis(), b.Basis()
	return sameCircleTransformVec(a.Translation(), b.Translation()) && sameCircleTransformVec(av.EX, bv.EX) &&
		sameCircleTransformVec(av.EY, bv.EY) && sameCircleTransformVec(av.EZ, bv.EZ)
}

func sameCircleTransformVec(a, b r3.Vec) bool {
	return math.Float64bits(a.X) == math.Float64bits(b.X) && math.Float64bits(a.Y) == math.Float64bits(b.Y) &&
		math.Float64bits(a.Z) == math.Float64bits(b.Z)
}

// compositionBound encloses only the rounding committed by this Then call.
// Earlier placement steps and the frame lift need their own bounds.
func (s *circlePlacementSnapshot) compositionBound(ctx context.Context, d *Document, budget *proofbound.ReplayBudget) (float64, error) {
	if err := s.revalidate(ctx, d, budget); err != nil {
		return 0, err
	}
	if err := budget.SpendWork(ctx, 4096); err != nil {
		return 0, err
	}
	p, ok := bodyNode(s.source).ReadPayload().(prismrecord.Payload)
	if !ok || len(p.Profile.Outer.Segments) != 1 || p.Walks == nil || len(p.Walks.Outer) != 1 {
		return 0, errCirclePlacementReplay
	}
	c, ok := p.Profile.Outer.Segments[0].(sectionrecord.CircleSeg)
	if !ok {
		return 0, errCirclePlacementReplay
	}
	w := p.Walks.Outer[0]
	if proofbound.IsNonFinite(w.RadiusBound) || w.RadiusBound < 0 {
		return 0, errCirclePlacementReplay
	}
	radius := proofbound.AbsSumUpper(w.Radius, w.RadiusBound)
	u := proofbound.AbsSumUpper(c.Center.U, radius)
	v := proofbound.AbsSumUpper(c.Center.V, radius)
	z := math.Max(math.Abs(p.Z0), math.Abs(p.Z1))
	local := proofbound.AbsSumUpper(proofbound.VecMaxAbs(p.Frame.Origin()),
		proofbound.ProductUpper(proofbound.VecMaxAbs(p.Frame.U()), u),
		proofbound.ProductUpper(proofbound.VecMaxAbs(p.Frame.V()), v),
		proofbound.ProductUpper(proofbound.VecMaxAbs(p.Frame.N()), z))
	basis := p.Xform.Basis()
	input := math.Max(proofbound.VecMaxAbs(basis.EX), math.Max(proofbound.VecMaxAbs(basis.EY), proofbound.VecMaxAbs(basis.EZ)))
	column := proofbound.RigidRoundAllow(input, 0)
	translation := proofbound.RigidRoundAllow(proofbound.VecMaxAbs(p.Xform.Translation()), proofbound.VecMaxAbs(s.motion.Translation()))
	bound := proofbound.AbsSumUpper(translation, proofbound.ProductUpper(proofbound.ProductUpper(3, local), column))
	if proofbound.IsNonFinite(bound) {
		return 0, errCirclePlacementReplay
	}
	return bound, nil
}

// linearCompositionBound bounds the operator norm of this Then call's
// linear-part rounding. It does not include earlier placement steps.
func (s *circlePlacementSnapshot) linearCompositionBound(ctx context.Context, d *Document, budget *proofbound.ReplayBudget) (float64, error) {
	if err := s.revalidate(ctx, d, budget); err != nil {
		return 0, err
	}
	if err := budget.SpendWork(ctx, 1024); err != nil {
		return 0, err
	}
	basis := bodyNode(s.source).ReadPayload().Transform().Basis()
	input := math.Max(proofbound.VecMaxAbs(basis.EX), math.Max(proofbound.VecMaxAbs(basis.EY), proofbound.VecMaxAbs(basis.EZ)))
	// RigidRoundAllow bounds each of the three column errors in 3D. Their
	// sum bounds the difference matrix's Frobenius and operator norms.
	bound := proofbound.ProductUpper(3, proofbound.RigidRoundAllow(input, 0))
	if proofbound.IsNonFinite(bound) {
		return 0, errCirclePlacementReplay
	}
	return bound, nil
}

// circleBuildOf returns b's circle build witness, read under LiveMu because
// a commit on another goroutine writes the map under it.
func (d *Document) circleBuildOf(b *Body) *prismrecord.CircleBuildWitness {
	d.n.LiveMu.RLock()
	defer d.n.LiveMu.RUnlock()
	return d.circleBuilds[b]
}

// circlePlacementOf returns b's placement witness, read under LiveMu because
// a Transform on another goroutine writes the map under it.
func (d *Document) circlePlacementOf(b *Body) *circlePlacementWitness {
	d.n.LiveMu.RLock()
	defer d.n.LiveMu.RUnlock()
	return d.circlePlacements[b]
}
