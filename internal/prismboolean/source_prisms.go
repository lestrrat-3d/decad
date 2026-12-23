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
type SourcePrisms struct {
	frame  r3.Frame
	prisms []stackedrecord.Slab
	// expr combines the prisms in postfix order: a prism's index, or one of
	// the exprUnion, exprCut and exprIntersect marks over the two results
	// before it.
	expr []int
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
func (s *SourcePrisms) unionOnly() bool {
	return !slices.ContainsFunc(s.expr, func(t int) bool { return t == exprCut || t == exprIntersect })
}

// holds reports whether a point is in the body, given the prisms it is in.
func (s *SourcePrisms) holds(in func(prism int) bool) bool {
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

// add appends src combined by mark. The first body takes no mark.
func (s *SourcePrisms) add(src *SourcePrisms, mark int) {
	shift, first := len(s.prisms), len(s.prisms) == 0
	s.prisms = append(s.prisms, src.prisms...)
	for _, t := range src.expr {
		if t >= 0 {
			t += shift
		}
		s.expr = append(s.expr, t)
	}
	if !first {
		s.expr = append(s.expr, mark)
	}
}

// curved reports whether any source prism has a circular wall.
func (s *SourcePrisms) curved() bool {
	for _, prism := range s.prisms {
		for _, segment := range prism.Regions[0].Outer.Segments {
			if _, line := segment.(momentinput.LineSeg); !line {
				return true
			}
		}
	}
	return false
}

// sourcePrismsOf is the prisms body was built from: those it remembers, or
// itself when it is an admitted prism. remembered tells the two apart.
func sourcePrismsOf(budget *proofbound.WorkBudget, body *topo.Body) (src *SourcePrisms, remembered bool, err error) {
	if src, ok := body.UnionSources.(*SourcePrisms); ok {
		return src, true, nil
	}
	p, ok := body.Payload.(prismrecord.Payload)
	if !ok || p.SurfaceResult || prismrecord.HasInset(p) || p.SectionDelta != 0 ||
		len(p.Profile.Holes) != 0 || len(p.Profile.Outer.Segments) == 0 {
		return nil, false, nil
	}
	for _, segment := range p.Profile.Outer.Segments {
		if err := budget.Step(); err != nil {
			return nil, false, err
		}
		if !wholeAnalytic(segment) {
			return nil, false, nil
		}
	}
	return &SourcePrisms{frame: p.Frame, expr: []int{0}, prisms: []stackedrecord.Slab{{
		Regions: []momentinput.Profile{{Outer: p.Profile.Outer}},
		Z0:      p.Z0, Z1: p.Z1, Z0Delta: p.Z0Delta, Z1Delta: p.Z1Delta,
		Z0Denoted: p.Z0Denoted, Z1Denoted: p.Z1Denoted,
	}}}, false, nil
}

// AnyCurvedJoin reports whether an operand remembers the prisms it was joined
// from, one with a circular wall among them.
func AnyCurvedJoin(operands []*topo.Body) bool {
	for _, operand := range operands {
		if src, ok := operand.UnionSources.(*SourcePrisms); ok && src.curved() {
			return true
		}
	}
	return false
}

// gatherSources combines every operand's source prisms by mark, in operand
// order, with their one frame and placement. remembered reports whether any operand is a
// joined body. ok=false means an operand has none, or stands elsewhere.
func gatherSources(budget *proofbound.WorkBudget, operands []*topo.Body, mark int) (all SourcePrisms, xform r3.Transform, remembered, ok bool, err error) {
	for i, operand := range operands {
		src, joined, err := sourcePrismsOf(budget, operand)
		if err != nil || src == nil {
			return SourcePrisms{}, r3.Transform{}, false, false, err
		}
		if i == 0 {
			all.frame, xform = src.frame, operand.Payload.Transform()
		} else if src.frame != all.frame || operand.Payload.Transform() != xform {
			return SourcePrisms{}, r3.Transform{}, false, false, nil
		}
		if len(all.prisms)+len(src.prisms) > maxSourcePrisms {
			return SourcePrisms{}, r3.Transform{}, false, false, nil
		}
		all.add(src, mark)
		remembered = remembered || joined
	}
	return all, xform, remembered, true, nil
}

// RememberSources records on an analytic result of op the prisms it was built
// from, when every operand has them in one frame and placement. A Cut or an
// Intersect records them when an operand remembers its own, so one of two plain
// prisms records none. Any other result is left as it is. Only cancellation
// returns an error.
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
	all, xform, remembered, ok, err := gatherSources(proofbound.NewWorkBudget(ctx), operands, mark)
	if err != nil {
		if errors.Is(err, context.Canceled) || errors.Is(err, context.DeadlineExceeded) {
			return err
		}
		return ctx.Err()
	}
	if ok && (remembered || op == meshbool.OpUnion) && result.Payload.Transform() == xform {
		result.UnionSources = &all
	}
	return nil
}
