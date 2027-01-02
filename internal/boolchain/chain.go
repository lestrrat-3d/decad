// Package boolchain flattens a refused two-body Boolean over mesh Boolean results into
// a normal form of source-body literals, and evaluates a regrouped plan over it
// (agent-docs/prism-boolean-design.md Part R). It reads no document: a Source supplies
// the recorded producer of a body, and Run takes the Boolean steps as callbacks.
package boolchain

import (
	"github.com/lestrrat-3d/decad/internal/apartrecord"
	"github.com/lestrrat-3d/decad/internal/boxball"
	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/cavityrecord"
	"github.com/lestrrat-3d/decad/internal/draftrecord"
	"github.com/lestrrat-3d/decad/internal/facetedrecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/opdiagnostic"
	"github.com/lestrrat-3d/decad/internal/pipejoin"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolvebore"
	"github.com/lestrrat-3d/decad/internal/revolveinset"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// MaxLiterals bounds the literals of a chain; a longer chain is not flattened.
const MaxLiterals = 6

// Literal is one source body of a chain, complemented when Negated.
type Literal struct {
	Body    *topo.Body
	Negated bool
}

// Chain is a conjunction of literals, or a disjunction of positive literals.
// For a conjunction Literals[0] is positive.
type Chain struct {
	Disjunction bool
	Literals    []Literal
}

// Source reports the public Boolean producer of a body.
type Source interface {
	// BooleanProducer returns the kind of the Cut, Union or Intersect that built n and the
	// consumed inputs in order (a Cut's target then its tool). ok is false when n has no
	// such producer.
	BooleanProducer(n *topo.Body) (meshbool.OperationKind, []*topo.Body, bool)
}

// RecordedSource also reads a producer under a work budget. RecordedProducer is
// BooleanProducer that charges budget one step for each recorded input before
// it reads the input, kept or not. The error is the budget's.
type RecordedSource interface {
	Source
	RecordedProducer(budget *proofbound.WorkBudget, n *topo.Body) (meshbool.OperationKind, []*topo.Body, bool, error)
}

// Flatten returns the normal form of op over a and b, expanding each operand that
// is an expandable mesh Boolean result. ok is false when nothing expands, when op is
// not Cut, Union or Intersect, or when the chain has more than MaxLiterals literals.
// a, b and src must not be nil.
func Flatten(op meshbool.OperationKind, a, b *topo.Body, src Source) (Chain, bool) {
	return walker{src: src}.flatten(op, a, b)
}

// FlattenRecorded is Flatten that also expands a Boolean result the evaluator holds as an exact prism. The caller
// rebuilds the result from the sources alone, so the prism's own record is not read.
func FlattenRecorded(op meshbool.OperationKind, a, b *topo.Body, src Source) (Chain, bool) {
	return walker{src: src, prisms: true}.flatten(op, a, b)
}

func (w walker) flatten(op meshbool.OperationKind, a, b *topo.Body) (Chain, bool) {
	var start []Literal
	switch op {
	case meshbool.OpCut:
		start = []Literal{{Body: a}, {Body: b, Negated: true}}
	case meshbool.OpIntersect:
		start = []Literal{{Body: a}, {Body: b}}
	case meshbool.OpUnion:
		w.disjunction = true
		start = []Literal{{Body: a}, {Body: b}}
	default:
		return Chain{}, false
	}
	for _, l := range start {
		if !w.walk(l) {
			return Chain{}, false
		}
	}
	if !w.expanded {
		return Chain{}, false
	}
	return Chain{Disjunction: w.disjunction, Literals: w.out}, true
}

// FlattenShiftedUnion expands Union(a, b) to its recorded sources, past the analytic Unions and the two-body Unions
// the gap retry shifted, where translated proves that the shift translated the second input as a whole. A growth moves
// a true curved surface farther than the held vertices its bound reads, so it stays a leaf. The first source never
// moved and every other one moved by at most the returned distance. ok is false when no shifted Union expands. No
// argument may be nil.
func FlattenShiftedUnion(a, b *topo.Body, src Source, translated func(result, a, b *topo.Body) bool) (Chain, float64, bool) {
	w := walker{src: src, disjunction: true, translated: translated}
	ok := w.walk(Literal{Body: a}) && w.walk(Literal{Body: b}) && w.distance > 0 && !proofbound.IsNonFinite(w.distance)
	return Chain{Disjunction: true, Literals: w.out}, w.distance, ok
}

type walker struct {
	translated  func(result, a, b *topo.Body) bool // set to expand past shifted Unions
	distance    float64                            // the summed displacements of the shifted Unions expanded
	src         Source
	disjunction bool
	prisms      bool // set to expand past exact prisms
	expanded    bool
	out         []Literal
}

// walk appends l's expansion to the output, depth first. It returns false once the
// literal limit is passed.
func (w *walker) walk(l Literal) bool {
	children := w.replacement(l)
	if children == nil {
		w.out = append(w.out, l)
		return len(w.out) <= MaxLiterals
	}
	w.expanded = true
	for _, child := range children {
		if !w.walk(child) {
			return false
		}
	}
	return true
}

// replacement returns the expansion of l, or nil when l stays a leaf.
func (w *walker) replacement(l Literal) []Literal {
	kind, in, ok := Expandable(w.src, l.Body)
	if _, prism := l.Body.Payload.(prismrecord.Payload); prism && w.prisms && l.Body.PrivateShift == nil && WarningsMoveNoGeometry(l.Body) {
		kind, in, ok = w.src.BooleanProducer(l.Body)
	}
	if !ok && w.translated != nil {
		kind, in, ok = w.shiftedUnion(l.Body)
	}
	if !ok {
		return nil
	}
	switch {
	case w.disjunction:
		if kind != meshbool.OpUnion {
			return nil
		}
		return literals(in, false)
	case !l.Negated && kind == meshbool.OpCut:
		if len(in) != 2 {
			return nil
		}
		return []Literal{{Body: in[0]}, {Body: in[1], Negated: true}}
	case !l.Negated && kind == meshbool.OpIntersect:
		return literals(in, false)
	case l.Negated && kind == meshbool.OpUnion:
		return literals(in, true)
	}
	return nil
}

// shiftedUnion reads a Union Expandable refuses: an analytic one, or a two-body one that only a translation moved.
func (w *walker) shiftedUnion(n *topo.Body) (meshbool.OperationKind, []*topo.Body, bool) {
	kind, in, ok := w.src.BooleanProducer(n)
	p, faceted := n.Payload.(facetedrecord.Payload)
	if !ok || kind != meshbool.OpUnion || faceted && (p.PointCone != nil || len(in) != 2) {
		return 0, nil, false
	}
	distance := w.distance
	for _, r := range n.OperationWarnings {
		if r.Code == opdiagnostic.CodeGapShiftApplied && faceted {
			distance = proofbound.AbsSumUpper(distance, r.DisplacementBound)
		} else if !movesNoGeometry(r) {
			return 0, nil, false
		}
	}
	if distance > w.distance && !w.translated(n, in[0], in[1]) {
		return 0, nil, false
	}
	w.distance = distance
	return kind, in, true
}

func literals(bodies []*topo.Body, negated bool) []Literal {
	if len(bodies) < 2 {
		return nil
	}
	out := make([]Literal, len(bodies))
	for i, b := range bodies {
		out[i] = Literal{Body: b, Negated: negated}
	}
	return out
}

// Expandable returns n's recorded Boolean producer and consumed inputs when n
// denotes that operation over those inputs exactly (Eligibility of an
// expandable body): n is a mesh Boolean result with no point-cone record whose
// every operation warning is classified as moving no geometry. ok is false
// otherwise. Point location reads the same eligibility
// (agent-docs/point-containment-design.md §8), and so does Body.Section of a
// mesh Boolean result (agent-docs/section-design.md).
func Expandable(src Source, n *topo.Body) (meshbool.OperationKind, []*topo.Body, bool) {
	p, ok := n.Payload.(facetedrecord.Payload)
	if !ok || p.PointCone != nil || !WarningsMoveNoGeometry(n) {
		return 0, nil, false
	}
	return src.BooleanProducer(n)
}

// BooleanRecord is an exact record of a Boolean from a package that this one cannot import: internal/boredshaft's
// shafts, bars and pipes.
type BooleanRecord interface{ RecordsBoolean() }

// RecordedOperands is Expandable extended to the exact records of a Boolean: a
// BRep, a prism, a stacked prism, a prism with turned holes or a joined pipe, a bored
// shaft or crossing bars, bored or not, with no operation warning that moves geometry and no
// private shift, whose producer is a Cut of two inputs or a Union or Intersect
// of two or more. The exact routes build the regularized operation over their
// inputs, and a displacement on the record bounds how far its held corners lie
// from that set, so the set is the operation itself. A body whose record
// changed since, by a placement or a modify operation, has another producer.
// Each operation warning and each recorded input charges budget one step before
// it is read, and the error is the budget's.
func RecordedOperands(budget *proofbound.WorkBudget, src RecordedSource, n *topo.Body) (meshbool.OperationKind, []*topo.Body, bool, error) {
	recorded := false
	switch p := n.Payload.(type) {
	case breprecord.Payload, prismrecord.Payload, stackedrecord.Payload, revolveinset.Payload, revolveinset.Bored, revolveinset.Floored, pipejoin.Payload,
		cavityrecord.Payload,
		apartrecord.Payload, BooleanRecord:
		if n.PrivateShift != nil {
			return 0, nil, false, nil
		}
		recorded = true
	case revolvebore.Payload:
		// A bore past its tool's ends is the Cut of its pair, and its record has no reader of its own.
		if n.PrivateShift != nil || !p.Candidate.Overrun {
			return 0, nil, false, nil
		}
		recorded = true
	case boxball.Payload:
		// The join is read on its ordinary mesh; a carved box and ball answers from its operands.
		if n.PrivateShift != nil || !p.Carved() {
			return 0, nil, false, nil
		}
		recorded = true
	case revolveplan.Payload:
		// Half a torus is the Cut of its pair; no other revolve records a Boolean that its readings ask.
		if n.PrivateShift != nil || !p.HalfCut {
			return 0, nil, false, nil
		}
		recorded = true
	case draftrecord.Payload:
		// A half-space clip of a draft is the Intersect of its pair; no other draft records a Boolean.
		if n.PrivateShift != nil || p.MeshChord == 0 {
			return 0, nil, false, nil
		}
		recorded = true
	case facetedrecord.Payload:
		if p.PointCone != nil {
			return 0, nil, false, nil
		}
	default:
		return 0, nil, false, nil
	}
	for _, r := range n.OperationWarnings {
		if err := budget.Step(); err != nil {
			return 0, nil, false, err
		}
		if !movesNoGeometry(r) {
			return 0, nil, false, nil
		}
	}
	kind, inputs, ok, err := src.RecordedProducer(budget, n)
	if err != nil || !ok {
		return 0, nil, false, err
	}
	if recorded && (len(inputs) < 2 || kind == meshbool.OpCut && len(inputs) != 2) {
		return 0, nil, false, nil
	}
	return kind, inputs, true, nil
}

// CommonStockSource authenticates Boolean producers and a direct unchanged Copy.
type CommonStockSource interface {
	Source
	UnchangedCopy(image, source *topo.Body) bool
}

// CommonStock identifies S, A and B from (S intersect A) and (S intersect B).
// Only recorded, unadjusted Intersects qualify. A direct unchanged Copy on
// either side resolves to its source without following any more history.
// Masks stay in the order of a and b.
func CommonStock(src CommonStockSource, a, b *topo.Body) (*topo.Body, [2]*topo.Body, bool) {
	ak, left, aok := Expandable(src, a)
	bk, right, bok := Expandable(src, b)
	if !aok || !bok || ak != meshbool.OpIntersect || bk != meshbool.OpIntersect ||
		len(left) != 2 || len(right) != 2 {
		return nil, [2]*topo.Body{}, false
	}
	for i, x := range left {
		for j, y := range right {
			masks := [2]*topo.Body{left[1-i], right[1-j]}
			if x == y || src.UnchangedCopy(y, x) {
				return x, masks, true
			}
			if src.UnchangedCopy(x, y) {
				return y, masks, true
			}
		}
	}
	return nil, [2]*topo.Body{}, false
}

// WarningsMoveNoGeometry reports whether every operation warning n carries is
// classified as leaving the accepted geometry unchanged, so that n denotes its
// operation over its inputs exactly. n must not be nil.
func WarningsMoveNoGeometry(n *topo.Body) bool {
	for _, r := range n.OperationWarnings {
		if !movesNoGeometry(r) {
			return false
		}
	}
	return true
}

// movesNoGeometry reports whether r is a warning classified as leaving the
// accepted geometry unchanged. It fails closed: only a chain allowance with no
// change mechanism qualifies, so a record with any other code, including one
// added later, makes the body a leaf.
func movesNoGeometry(r opdiagnostic.Record) bool {
	return r.Code == opdiagnostic.CodeChainAllowanceApplied && r.Change == opdiagnostic.ChangeUnknown
}
