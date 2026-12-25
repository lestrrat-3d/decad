package prismboolean

import (
	"context"
	"errors"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// maxSourcePrisms bounds the prisms one body remembers. A scene of more
// sections than this is past every arrangement cap.
const maxSourcePrisms = 4096

// SourcePrisms are the prisms an analytic Boolean result was built from
// (agent-docs/prism-boolean-design.md Part G §3 "A1 from remembered sources"):
// one slab of one undisplaced, hole-free region each, in one frame, and the
// Booleans that combine them. A joined body's own section is cut and rounded,
// so a later Boolean arranges these instead. topo.Body.UnionSources holds it,
// and it never changes once made. Its placement is the body's.
//
// It is one node of a tree: a prism, or the Boolean of two operands' nodes. A
// result shares its operands' nodes, so each Boolean of a chain adds its own
// node and its new prism alone, however many results stay alive.
type SourcePrisms struct {
	frame r3.Frame
	// prism is a leaf's slab, nil for a Boolean of left and right by mark.
	prism       *stackedrecord.Slab
	mark        int
	left, right *SourcePrisms
	count       int  // leaves below, itself included
	curved      bool // a leaf has a circular wall
	turned      bool // a leaf is a ring of a turned solid
}

// combined is the Boolean of two nodes in one frame.
func combined(left, right *SourcePrisms, mark int) *SourcePrisms {
	return &SourcePrisms{frame: left.frame, mark: mark, left: left, right: right,
		count: left.count + right.count, curved: left.curved || right.curved, turned: left.turned || right.turned}
}

// sourceList is a SourcePrisms read out for one build.
type sourceList struct {
	prisms []stackedrecord.Slab
	// expr combines the prisms in postfix order: a prism's index, or one of
	// the exprUnion, exprCut and exprIntersect marks over the two results
	// before it.
	expr []int
}

// list reads the tree out, left operands first.
func (s *SourcePrisms) list(budget *proofbound.WorkBudget) (sourceList, error) {
	out := sourceList{prisms: make([]stackedrecord.Slab, 0, s.count), expr: make([]int, 0, 2*s.count-1)}
	var walk func(n *SourcePrisms) error
	walk = func(n *SourcePrisms) error {
		if err := budget.Step(); err != nil {
			return err
		}
		if n.prism != nil {
			out.expr = append(out.expr, len(out.prisms))
			out.prisms = append(out.prisms, *n.prism)
			return nil
		}
		if err := walk(n.left); err != nil {
			return err
		}
		if err := walk(n.right); err != nil {
			return err
		}
		out.expr = append(out.expr, n.mark)
		return nil
	}
	return out, walk(s)
}

const (
	exprUnion     = -1
	exprCut       = -2
	exprIntersect = -3
)

func exprMark(op meshbool.OperationKind) (int, bool) {
	switch op {
	case meshbool.OpUnion:
		return exprUnion, true
	case meshbool.OpCut:
		return exprCut, true
	case meshbool.OpIntersect:
		return exprIntersect, true
	}
	return 0, false
}

// unionOnly reports whether the body is the plain union of its prisms.
func (s sourceList) unionOnly() bool {
	return !slices.ContainsFunc(s.expr, func(t int) bool { return t == exprCut || t == exprIntersect })
}

// holds reports whether a point is in the body, given the prisms it is in.
func (s sourceList) holds(in func(prism int) bool) bool {
	stack := make([]bool, 0, 8)
	for _, t := range s.expr {
		if t >= 0 {
			stack = append(stack, in(t))
			continue
		}
		a, b := stack[len(stack)-2], stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		switch t {
		case exprUnion:
			a = a || b
		case exprCut:
			a = a && !b
		case exprIntersect:
			a = a && b
		}
		stack[len(stack)-1] = a
	}
	return stack[0]
}

// sourceFrame is the frame the first operand that states one holds its source
// prisms in. A turned solid states none: its cylinders are read in this frame.
func sourceFrame(operands []*topo.Body) (r3.Frame, bool) {
	for _, operand := range operands {
		if src, ok := operand.UnionSources.(*SourcePrisms); ok {
			return src.frame, true
		}
		if p, ok := operand.Payload.(prismrecord.Payload); ok {
			return p.Frame, true
		}
	}
	return r3.Frame{}, false
}

// turnedSources is a turned solid's rings as source prisms in frame ref, nil
// when revolveplan.Payload.TurnedCells states none.
func turnedSources(budget *proofbound.WorkBudget, rp revolveplan.Payload, ref r3.Frame) (*SourcePrisms, error) {
	cells, ok, err := rp.TurnedCells(budget, ref, maxSourcePrisms)
	if err != nil || !ok {
		return nil, err
	}
	var all *SourcePrisms
	for _, cell := range cells {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		leaf := func(loop momentinput.LoopRecord) *SourcePrisms {
			return &SourcePrisms{frame: ref, count: 1, curved: true, turned: true, prism: &stackedrecord.Slab{
				Regions: []momentinput.Profile{{Outer: loop}}, Z0: cell.Z0, Z1: cell.Z1,
			}}
		}
		ring := leaf(cell.Outer)
		if cell.Bored {
			ring = combined(ring, leaf(cell.Inner), exprCut)
		}
		if all == nil {
			all = ring
			continue
		}
		all = combined(all, ring, exprUnion)
	}
	return all, nil
}

// sourcePrismsOf is the prisms body was built from: those it remembers, the
// rings of a turned solid read in frame ref, or itself when it is an admitted
// prism. remembered tells the last apart.
func sourcePrismsOf(budget *proofbound.WorkBudget, body *topo.Body, ref r3.Frame) (src *SourcePrisms, remembered bool, err error) {
	if src, ok := body.UnionSources.(*SourcePrisms); ok {
		return src, true, nil
	}
	if rp, ok := body.Payload.(revolveplan.Payload); ok {
		src, err := turnedSources(budget, rp, ref)
		return src, src != nil, err
	}
	p, ok := body.Payload.(prismrecord.Payload)
	if !ok || p.SurfaceResult || prismrecord.HasInset(p) || p.SectionDelta != 0 ||
		len(p.Profile.Holes) != 0 || len(p.Profile.Outer.Segments) == 0 {
		return nil, false, nil
	}
	curved := false
	for _, segment := range p.Profile.Outer.Segments {
		if err := budget.Step(); err != nil {
			return nil, false, err
		}
		if !wholeAnalytic(segment) {
			return nil, false, nil
		}
		if _, line := segment.(momentinput.LineSeg); !line {
			curved = true
		}
	}
	return &SourcePrisms{frame: p.Frame, count: 1, curved: curved, prism: &stackedrecord.Slab{
		Regions: []momentinput.Profile{{Outer: p.Profile.Outer}},
		Z0:      p.Z0, Z1: p.Z1, Z0Delta: p.Z0Delta, Z1Delta: p.Z1Delta,
		Z0Denoted: p.Z0Denoted, Z1Denoted: p.Z1Denoted,
	}}, false, nil
}

// AnyCurvedJoin reports whether an operand remembers the prisms it was joined
// from, one with a circular wall among them.
func AnyCurvedJoin(operands []*topo.Body) bool {
	for _, operand := range operands {
		if src, ok := operand.UnionSources.(*SourcePrisms); ok && src.curved {
			return true
		}
	}
	return false
}

// gatherSources combines every operand's source prisms by mark, in operand
// order, with their one placement, in the first of sourceFrames that states
// them all exactly. Without a turned solid among them they must share one frame
// already. remembered reports whether any operand is a joined body. A
// nil result means an operand has none, or stands elsewhere.
func gatherSources(budget *proofbound.WorkBudget, operands []*topo.Body, mark int) (all *SourcePrisms, xform r3.Transform, remembered bool, err error) {
	frames, restate := sourceFrames(operands)
	for _, ref := range frames {
		all, xform, remembered, err = gatherSourcesIn(budget, operands, mark, ref, restate)
		if err != nil || all != nil {
			return all, xform, remembered, err
		}
	}
	return nil, r3.Transform{}, false, nil
}

func gatherSourcesIn(budget *proofbound.WorkBudget, operands []*topo.Body, mark int, ref r3.Frame, restate bool) (all *SourcePrisms, xform r3.Transform, remembered bool, err error) {
	for i, operand := range operands {
		src, joined, err := sourcePrismsOf(budget, operand, ref)
		if err != nil || src == nil {
			return nil, r3.Transform{}, false, err
		}
		remembered = remembered || joined
		at := operand.Payload.Transform()
		if i > 0 && (at != xform || all.count+src.count > maxSourcePrisms) {
			return nil, r3.Transform{}, false, nil
		}
		if src.frame != ref && !restate {
			return nil, r3.Transform{}, false, nil
		}
		if src, err = src.in(budget, ref, at); err != nil || src == nil {
			return nil, r3.Transform{}, false, err
		}
		if i == 0 {
			all, xform = src, at
			continue
		}
		all = combined(all, src, mark)
	}
	return all, xform, remembered, nil
}

// RememberSources records on an analytic result of op the prisms it was built
// from, when every operand has them in one frame and placement. A Cut or an
// Intersect records them when an operand remembers its own, so one of two plain
// prisms records none. A result that is an admitted prism itself stands for
// itself and records none either. Any other result is left as it is. Only
// cancellation returns an error.
func RememberSources(ctx context.Context, op meshbool.OperationKind, result *topo.Body, operands []*topo.Body) error {
	mark, ok := exprMark(op)
	if !ok {
		return nil
	}
	switch result.Payload.(type) {
	case prismrecord.Payload, stackedrecord.Payload, breprecord.Payload:
	default:
		return nil
	}
	result.UnionSources = nil
	err := func() error {
		budget := proofbound.NewWorkBudget(ctx)
		if own, _, err := sourcePrismsOf(budget, result, r3.Frame{}); err != nil || own != nil {
			return err
		}
		all, xform, remembered, err := gatherSources(budget, operands, mark)
		if err != nil {
			return err
		}
		if all != nil && (remembered || op == meshbool.OpUnion) && result.Payload.Transform() == xform {
			result.UnionSources = all
		}
		return nil
	}()
	if errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) {
		return err
	}
	if err != nil {
		return ctx.Err()
	}
	return nil
}
