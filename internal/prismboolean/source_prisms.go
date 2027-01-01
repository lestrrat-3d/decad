package prismboolean

import (
	"context"
	"errors"
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/offset2d"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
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
// one slab of one hole-free region each, displaced only where it is one whole
// circle, and the Booleans that combine them. A joined body's own section is cut and rounded,
// so a later Boolean arranges these instead. topo.Body.UnionSources holds it,
// and it never changes once made. Its placement is the body's.
//
// It is one node of a tree: a prism, or the Boolean of two operands' nodes. A
// result shares its operands' nodes, so each Boolean of a chain adds its own
// node and its new prism alone, however many results stay alive.
type SourcePrisms struct {
	// frame is the frame a leaf's slab is recorded in, and for a Boolean the one
	// it was built in. The leaves below keep their own; list states them in one.
	frame r3.Frame
	// prism is a leaf's slab, nil for a Boolean of left and right by mark.
	prism     *stackedrecord.Slab
	displaced float64 // a leaf's section displacement
	// rounding is what restating a leaf's circle through a turned map left uncharged in its record
	// (frameChange.radiusCharge). The build charges it to its result; it takes no part in any decision.
	rounding    float64
	mark        int
	left, right *SourcePrisms
	count       int  // leaves below, itself included
	curved      bool // a leaf has a circular wall
	turned      bool // a leaf is a ring or a sector of a turned solid
	sector      bool // a leaf is a sector, of a solid turned part of the way
	moved       bool // a leaf is displaced
	wide        bool // RebuildStacked leaves these to RebuildWide
	notch       bool // the Boolean of two plain prisms, kept only because its result is a BRep
	onNotch     bool // a node below is a notch
}

// blendViewRefinement is how many times finer than a pair's chord BlendViewRefinement asks for. The mesh Cut of the same
// bodies meshes their small tools at chords of their own, and this makes the area bound of the blend no wider than its.
const blendViewRefinement = 5

// BlendViewRefinement is how many times finer than its own chord body is meshed for a blend that its record refuses:
// more than 1 for a body rebuilt from a remembered notch, 1 for any other.
func BlendViewRefinement(body *topo.Body) float64 {
	if src, ok := body.UnionSources.(*SourcePrisms); ok && src.onNotch {
		return blendViewRefinement
	}
	return 1
}

// combined is the Boolean of two nodes, built in frame.
func combined(frame r3.Frame, left, right *SourcePrisms, mark int) *SourcePrisms {
	return &SourcePrisms{frame: frame, mark: mark, left: left, right: right,
		count: left.count + right.count, curved: left.curved || right.curved,
		turned: left.turned || right.turned, sector: left.sector || right.sector,
		moved: left.moved || right.moved, wide: left.wide || right.wide,
		onNotch: left.notch || left.onNotch || right.notch || right.onNotch}
}

// sourceList is a SourcePrisms read out for one build.
type sourceList struct {
	prisms []stackedrecord.Slab
	// displaced is each prism's section displacement.
	displaced []float64
	// rounding is the largest radius charge of any prism (SourcePrisms.rounding).
	rounding float64
	// expr combines the prisms in postfix order: a prism's index, or one of
	// the exprUnion, exprCut and exprIntersect marks over the two results
	// before it.
	expr []int
}

// list reads the tree out, left operands first, with every prism stated in frame
// ref under xform. ok is false where one has no exact image there. The tree is
// left as it is. Each node charges budget one step.
func (s *SourcePrisms) list(budget *proofbound.WorkBudget, ref r3.Frame, xform r3.Transform, pass *TurnedPass) (out sourceList, ok bool, err error) {
	changes := frameChanges{ref: ref, xform: xform, own: xform, pass: pass}
	out = sourceList{prisms: make([]stackedrecord.Slab, 0, s.count), displaced: make([]float64, 0, s.count), expr: make([]int, 0, 2*s.count-1)}
	var walk func(n *SourcePrisms) (bool, error)
	walk = func(n *SourcePrisms) (bool, error) {
		if err := budget.Step(); err != nil {
			return false, err
		}
		if n.prism != nil {
			change, err := changes.from(budget, n.frame)
			if err != nil || !change.ok {
				return false, err
			}
			slab, ok, err := change.slab(budget, *n.prism)
			if err != nil || !ok {
				return false, err
			}
			out.expr = append(out.expr, len(out.prisms))
			out.prisms = append(out.prisms, slab)
			out.displaced = append(out.displaced, n.displaced)
			out.rounding = max(out.rounding, n.rounding, change.radiusCharge(slab.Regions[0]))
			return true, nil
		}
		if ok, err := walk(n.left); err != nil || !ok {
			return false, err
		}
		if ok, err := walk(n.right); err != nil || !ok {
			return false, err
		}
		out.expr = append(out.expr, n.mark)
		return true, nil
	}
	ok, err = walk(s)
	return out, ok, err
}

// restated is a copy of the tree with every prism stated in frame c.ref under
// c.xform, nil where one has no exact image there. Each node charges budget one
// step.
func (s *SourcePrisms) restated(budget *proofbound.WorkBudget, c *frameChanges) (*SourcePrisms, error) {
	if err := budget.Step(); err != nil {
		return nil, err
	}
	out := *s
	out.frame = c.ref
	if s.prism == nil {
		var err error
		if out.left, err = s.left.restated(budget, c); err != nil || out.left == nil {
			return nil, err
		}
		if out.right, err = s.right.restated(budget, c); err != nil || out.right == nil {
			return nil, err
		}
		return &out, nil
	}
	change, err := c.from(budget, s.frame)
	if err != nil || !change.ok {
		return nil, err
	}
	slab, ok, err := change.slab(budget, *s.prism)
	if err != nil || !ok {
		return nil, err
	}
	out.prism = &slab
	out.rounding = max(s.rounding, change.radiusCharge(slab.Regions[0]))
	return &out, nil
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

// sourceFrame is the frame operand holds its source prisms in, if it states one.
// A turned solid states none: its cylinders are read in the frame another gives.
func sourceFrame(operand *topo.Body) (r3.Frame, bool) {
	if src, ok := operand.UnionSources.(*SourcePrisms); ok {
		return src.frame, true
	}
	if p, ok := operand.Payload.(prismrecord.Payload); ok {
		return p.Frame, true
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
			return &SourcePrisms{frame: ref, count: 1, curved: true, turned: true, sector: !rp.Full, prism: &stackedrecord.Slab{
				Regions: []momentinput.Profile{{Outer: loop}}, Z0: cell.Z0, Z1: cell.Z1,
			}}
		}
		ring := leaf(cell.Outer)
		if cell.Bored {
			ring = combined(ref, ring, leaf(cell.Inner), exprCut)
		}
		if all == nil {
			all = ring
			continue
		}
		all = combined(ref, all, ring, exprUnion)
	}
	return all, nil
}

// sourcePrismsOf is the prisms body was built from: those it remembers, the
// rings of a turned solid read in frame ref, or itself when it is an admitted
// prism, less one prism for each of its holes. remembered tells the last apart.
func sourcePrismsOf(budget *proofbound.WorkBudget, body *topo.Body, ref r3.Frame) (src *SourcePrisms, remembered bool, err error) {
	if src, ok := body.UnionSources.(*SourcePrisms); ok {
		return src, true, nil
	}
	if rp, ok := body.Payload.(revolveplan.Payload); ok {
		src, err := turnedSources(budget, rp, ref)
		return src, src != nil, err
	}
	p, ok := body.Payload.(prismrecord.Payload)
	if !ok || p.SurfaceResult || prismrecord.HasInset(p) || p.SectionDelta != 0 {
		return nil, false, nil
	}
	src, ok, err = prismSource(budget, p, p.Profile.Outer)
	if err != nil || !ok {
		return nil, false, err
	}
	for _, hole := range p.Profile.Holes {
		whole, ok, err := wholeLoop(budget, hole)
		if err != nil || !ok {
			return nil, false, err
		}
		loop, err := offset2d.ReverseLoopRecordBudget(budget, whole)
		if err != nil {
			return nil, false, budget.Err()
		}
		tool, ok, err := prismSource(budget, p, loop)
		if err != nil || !ok {
			return nil, false, err
		}
		src = combined(p.Frame, src, tool, exprCut)
		src.wide = true
	}
	return src, false, nil
}

// wholeLoop is loop with every trimmed line whose two ends are pairs of floats restated between them, as where a hole's
// sides are drawn past its corners. Any other trimmed segment answers false: the reversal states every line by its walked
// ends, and those ends are rounded.
func wholeLoop(budget *proofbound.WorkBudget, loop momentinput.LoopRecord) (momentinput.LoopRecord, bool, error) {
	out := momentinput.LoopRecord{Segments: slices.Clone(loop.Segments)}
	for i, segment := range out.Segments {
		if err := budget.Step(); err != nil {
			return momentinput.LoopRecord{}, false, err
		}
		if wholeAnalytic(segment) {
			continue
		}
		line, ok := segment.(momentinput.LineSeg)
		if !ok {
			return momentinput.LoopRecord{}, false, nil
		}
		start, exact := pointOnLine(line, line.TStart)
		end, exactEnd := pointOnLine(line, line.TEnd)
		if !exact || !exactEnd {
			return momentinput.LoopRecord{}, false, nil
		}
		out.Segments[i] = momentinput.LineSeg{Start: start, End: end, TStart: 0, TEnd: 1}
	}
	return out, true, nil
}

// pointOnLine is line's point at parameter t. ok is false where that is no pair of floats.
func pointOnLine(line momentinput.LineSeg, t float64) (momentinput.Point2, bool) {
	at := func(a, b float64) (float64, bool) {
		ra, rb, rt := proof.FloatRat(a), proof.FloatRat(b), proof.FloatRat(t)
		if ra == nil || rb == nil || rt == nil {
			return 0, false
		}
		rb.Sub(rb, ra)
		return rb.Add(ra, rb.Mul(rb, rt)).Float64()
	}
	u, okU := at(line.Start.U, line.End.U)
	v, okV := at(line.Start.V, line.End.V)
	return momentinput.Point2{U: u, V: v}, okU && okV
}

// prismSource is the prism of one outline over p's interval as a leaf. It answers false where
// the outline holds another segment than whole lines, circles and arcs.
func prismSource(budget *proofbound.WorkBudget, p prismrecord.Payload, outline momentinput.LoopRecord) (*SourcePrisms, bool, error) {
	if len(outline.Segments) == 0 {
		return nil, false, nil
	}
	curved := false
	for _, segment := range outline.Segments {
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
		Regions: []momentinput.Profile{{Outer: outline}},
		Z0:      p.Z0, Z1: p.Z1, Z0Delta: p.Z0Delta, Z1Delta: p.Z1Delta,
		Z0Denoted: p.Z0Denoted, Z1Denoted: p.Z1Denoted,
	}}, true, nil
}

// displacedRound is an operand that is one displaced round prism, as a leaf. Its carrier record must prove that the section
// it denotes is one whole circle too. ok is false for any other operand.
func displacedRound(budget *proofbound.WorkBudget, body *topo.Body) (src *SourcePrisms, ok bool, err error) {
	p, ok := prismrecord.OwnedPayload(body).(prismrecord.Payload)
	if !ok || p.SurfaceResult || prismrecord.HasInset(p) || !(p.SectionDelta > 0) || proofbound.IsNonFinite(p.SectionDelta) ||
		len(p.Profile.Holes) != 0 || len(p.Profile.Outer.Segments) != 1 {
		return nil, false, nil
	}
	if circle, ok := p.Profile.Outer.Segments[0].(momentinput.CircleSeg); !ok || !wholeAnalytic(circle) {
		return nil, false, nil
	}
	if _, ok, err := p.CarrierRecord(budget); err != nil || !ok {
		return nil, false, err
	}
	return &SourcePrisms{frame: p.Frame, count: 1, curved: true, displaced: p.SectionDelta, moved: true, wide: true, prism: &stackedrecord.Slab{
		Regions: []momentinput.Profile{{Outer: p.Profile.Outer}},
		Z0:      p.Z0, Z1: p.Z1, Z0Delta: p.Z0Delta, Z1Delta: p.Z1Delta,
		Z0Denoted: p.Z0Denoted, Z1Denoted: p.Z1Denoted,
	}}, true, nil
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

// gathered is the operands' source prisms under one Boolean.
type gathered struct {
	// all is the tree, built in frame all.frame. nil means an operand has no
	// source prisms, or stands elsewhere.
	all   *SourcePrisms
	xform r3.Transform
	// remembered reports whether any operand is a joined body.
	remembered bool
	// stated is all read out in its frame, when the gathering had to do that.
	stated *sourceList
	// pass says whether a prism may be stated through a turned map.
	pass *TurnedPass
}

// list reads the gathered prisms out in the frame they are built in.
func (g gathered) list(budget *proofbound.WorkBudget) (sourceList, bool, error) {
	if g.stated != nil {
		return *g.stated, true, nil
	}
	return g.all.list(budget, g.all.frame, g.xform, g.pass)
}

// gatherSources combines every operand's source prisms by mark, in operand
// order, under the first one's placement, in the first of sourceFrames that states
// them all exactly. Without planes or a turned solid among them they must share
// one frame and one placement already. displaced admits displaced round prisms too.
// narrow admits only the sets RebuildStacked takes: prisms without holes or
// displacements, on one placement and, without a turned solid, on one plane.
func gatherSources(budget *proofbound.WorkBudget, operands []*topo.Body, mark int, planes, displaced, narrow bool, pass *TurnedPass) (gathered, error) {
	frames, restate, err := sourceFrames(budget, operands, planes)
	if err != nil {
		return gathered{}, err
	}
	for _, ref := range frames {
		if out, err := gatherSourcesIn(budget, operands, mark, ref, restate, displaced, narrow, pass); err != nil || out.all != nil {
			return out, err
		}
	}
	return gathered{}, nil
}

func gatherSourcesIn(budget *proofbound.WorkBudget, operands []*topo.Body, mark int, ref r3.Frame, restate, displaced, narrow bool, pass *TurnedPass) (gathered, error) {
	out := gathered{pass: pass}
	elsewhere := false // an operand's prisms are stated in another frame than ref
	for i, operand := range operands {
		if err := budget.Step(); err != nil {
			return gathered{}, err
		}
		src, joined, err := sourcePrismsOf(budget, operand, ref)
		if err == nil && src == nil && displaced {
			var round bool
			if src, round, err = displacedRound(budget, operand); !round {
				return gathered{}, err
			}
		}
		if err != nil || src == nil || narrow && src.wide {
			return gathered{}, err
		}
		out.remembered = out.remembered || joined
		at := operand.Payload.Transform()
		if i > 0 && out.all.count+src.count > maxSourcePrisms {
			return gathered{}, nil
		}
		if i > 0 && at != out.xform {
			if narrow {
				return gathered{}, nil
			}
			changes := frameChanges{ref: ref, xform: out.xform, own: at, pass: pass}
			if src, err = src.restated(budget, &changes); !restate || err != nil || src == nil {
				return gathered{}, err
			}
		}
		if src.frame != ref {
			if !restate {
				return gathered{}, nil
			}
			elsewhere = true
		}
		if i == 0 {
			out.all, out.xform = src, at
			continue
		}
		out.all = combined(ref, out.all, src, mark)
	}
	if elsewhere {
		list, ok, err := out.all.list(budget, ref, out.xform, pass)
		if err != nil || !ok {
			return gathered{}, err
		}
		out.stated = &list
	}
	return out, nil
}

// joinedOrTurned reports whether body can stand for more prisms than itself.
func joinedOrTurned(body *topo.Body) bool {
	_, turned := body.Payload.(revolveplan.Payload)
	return turned || body.UnionSources != nil
}

// roundedSection reports whether a Boolean's record rounds the section it denotes: a line met a circle at a point that
// is no float. The operands it came from can still be exact.
func roundedSection(p topo.Payload) bool {
	switch p := p.(type) {
	case prismrecord.Payload:
		return p.SectionDelta != 0
	case stackedrecord.Payload:
		return p.SectionDelta != 0
	case breprecord.Payload:
		return p.SectionDelta() != 0
	}
	return false
}

// trimsCircle reports whether an operand's whole circle is an open arc of the result p. No pair route reads such an arc,
// even where both its ends are exact.
func trimsCircle(p topo.Payload, operands []*topo.Body) bool {
	for _, operand := range operands {
		if _, ok := operand.Payload.(prismrecord.Payload); !ok {
			return false
		}
	}
	// whole reports whether an operand has a whole circle about center.
	whole := func(center momentinput.Point2) bool {
		is := func(loop momentinput.LoopRecord) bool {
			c, ok := loop.Segments[0].(momentinput.CircleSeg)
			return ok && len(loop.Segments) == 1 && c.Center == center
		}
		return slices.ContainsFunc(operands, func(operand *topo.Body) bool {
			prism, _ := operand.Payload.(prismrecord.Payload)
			return is(prism.Profile.Outer) || slices.ContainsFunc(prism.Profile.Holes, is)
		})
	}
	trimmed := func(seg momentinput.CurveSegment) bool {
		switch s := seg.(type) {
		case momentinput.ArcSeg:
			return whole(s.Center)
		case momentinput.CircleSeg:
			return math.Abs(s.TEnd-s.TStart) != 1 && whole(s.Center)
		}
		return false
	}
	inLoop := func(loop momentinput.LoopRecord) bool { return slices.ContainsFunc(loop.Segments, trimmed) }
	inRegion := func(region momentinput.Profile) bool {
		return inLoop(region.Outer) || slices.ContainsFunc(region.Holes, inLoop)
	}
	switch p := p.(type) {
	case prismrecord.Payload:
		return inRegion(p.Profile)
	case stackedrecord.Payload:
		return slices.ContainsFunc(p.Slabs, func(slab stackedrecord.Slab) bool { return slices.ContainsFunc(slab.Regions, inRegion) })
	case breprecord.Payload:
		return slices.ContainsFunc(p.Faces, func(f breprecord.Face) bool { return !f.Planar() && trimmed(f.Wall) })
	}
	return false
}

// RememberSources records on an analytic result of op the prisms it was built
// from, when every operand has them, on planes and under placements that one
// frame can state exactly. A displaced round prism is among them too. A Cut or an
// Intersect records them when an operand remembers its own, or when its result is a
// BRep, which no route of a parallel tool that crosses its walls reads, has a rounded
// section or trims a circle (roundedSection, trimsCircle); two plain prisms then count
// only when neither is displaced. A result that is an admitted prism itself stands for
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
	plain := op != meshbool.OpUnion && !slices.ContainsFunc(operands, joinedOrTurned)
	notch := false
	if plain && !roundedSection(result.Payload) && !trimsCircle(result.Payload, operands) {
		if _, notch = result.Payload.(breprecord.Payload); !notch {
			return nil
		}
	}
	err := func() error {
		budget := proofbound.NewWorkBudget(ctx)
		if p, ok := result.Payload.(prismrecord.Payload); ok && len(p.Profile.Holes) == 0 {
			if own, _, err := sourcePrismsOf(budget, result, r3.Frame{}); err != nil || own != nil {
				return err
			}
		}
		from, err := gatherSources(budget, operands, mark, false, false, true, turnedPassOf(ctx))
		if err != nil {
			return err
		}
		if from.all != nil && plain {
			from.all.wide = true // the mesh recipe of RebuildWide stays beside a result that rounds its section
			from.all.notch = notch
		}
		if from.all == nil {
			if from, err = gatherSources(budget, operands, mark, true, !plain, false, turnedPassOf(ctx)); err != nil {
				return err
			}
			if from.all != nil {
				from.all.wide, from.all.notch = true, notch
			}
		}
		if from.all != nil && (from.remembered || op == meshbool.OpUnion || plain) && result.Payload.Transform() == from.xform {
			result.UnionSources = from.all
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
