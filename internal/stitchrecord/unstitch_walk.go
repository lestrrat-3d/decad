package stitchrecord

import (
	"context"
	"slices"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// This file settles which way the loops of a prism's cap run in its Unstitch
// sheet (agent-docs/surface-design.md §6.5). Every fact comes from the prism
// record: the cap's side, the recorded loop's sense and its corners.

const (
	// maxWalkUses is the most coedge uses of one face that the pass reads; a
	// face holding more keeps its walk.
	maxWalkUses = 1 << 20
	// walkPollUses is how many uses the pass reads or turns between two polls.
	walkPollUses = 256
)

// walkPoll asks ctx at every walkPollUses-th use it is told of.
type walkPoll struct{ uses int }

func (p *walkPoll) use(ctx context.Context) error {
	p.uses++
	if p.uses%walkPollUses != 0 {
		return nil
	}
	return ctx.Err()
}

// loopsAgainstNormal returns the loops of face f that run against its outward
// normal, which its sheet runs back. It answers only for a cap of a native
// prism record: f carries the cap token of a prism build, pp has no section
// displacement and no carrier record, and both of its levels are denoted.
// Every other face, and a nil pp, keeps its walk.
func loopsAgainstNormal(ctx context.Context, pp *prismrecord.Payload, f *topo.Face) ([]int, error) {
	if !nativeSection(pp) {
		return nil, nil
	}
	token, ok := f.PrismConstruction()
	if !ok {
		return nil, nil
	}
	start := token.Matches(f, f.Body, f.Body.Origin.Producer, topo.PrismFaceCapStart, -1, -1)
	end := token.Matches(f, f.Body, f.Body.Origin.Producer, topo.PrismFaceCapEnd, -1, -1)
	if start == end {
		return nil, nil
	}
	if _, plane := f.Surface.(surfacegeom.Plane); !plane || len(f.Loops) == 0 || len(f.Loops[0].CoEdges) == 0 {
		return nil, nil
	}
	first := topobuild.CoEdgeStart(f.Loops[0].CoEdges[0])
	if first == nil || !proofbound.FiniteVec(first.Position) {
		return nil, nil
	}
	normal, err := topobuild.NormalAt(f, first.Position)
	if err != nil {
		return nil, nil //nolint:nilerr // a face with no normal here keeps its walk.
	}
	return capLoopsAgainst(ctx, *pp, f.Loops, end, normal.Value, maxWalkUses)
}

// nativeSection reports whether pp is a prism record whose section and levels
// are the ones it denotes: no section displacement, no carrier record, and two
// denoted levels in order.
func nativeSection(pp *prismrecord.Payload) bool {
	return pp != nil && pp.SectionDelta == 0 && pp.Carriers == nil && pp.ExactCarriers == nil &&
		pp.DenotedZ0() != nil && pp.DenotedZ1() != nil && pp.Z0 < pp.Z1
}

// capLoopsAgainst returns the loops of a cap that run against its outward
// normal: an outer loop clockwise seen from outside, or a hole
// counter-clockwise. end names the cap, held is the normal the face states, and
// limit is the most uses it reads. It decides every loop or none: it returns
// no loop when held is not in the open half space of the true outward normal,
// or when any loop is not a whole-line loop of the record whose corners the
// face's loop visits in order.
func capLoopsAgainst(ctx context.Context, pp prismrecord.Payload, loops []*topo.Loop, end bool, held r3.Vec,
	limit int) ([]int, error) {
	records := append([]sectionrecord.LoopRecord{pp.Profile.Outer}, pp.Profile.Holes...)
	if len(loops) != len(records) {
		return nil, nil
	}
	total := 0
	for i, l := range loops {
		if len(l.CoEdges) != len(records[i].Segments) || len(l.CoEdges) < 3 || len(l.CoEdges) > limit-total {
			return nil, nil
		}
		total += len(l.CoEdges)
	}
	if err := ctx.Err(); err != nil {
		return nil, err
	}
	// The true outward normal is the placed image of ∓U×V, a direction carried
	// by the placement's linear part, a reflection's included.
	minus := proofarith.MustDyOf(-1)
	section := proofarith.DvCross(proofarith.DyVec(pp.Frame.U()), proofarith.DyVec(pp.Frame.V()))
	if !end {
		section = proofarith.DvScale(section, minus)
	}
	outward := proofarith.DvSub(proofarith.DvTransform(pp.Xform, section), proofarith.DyVec(pp.Xform.Translation()))
	if !proofbound.FiniteVec(held) || proofarith.DvDot(proofarith.DyVec(held), outward).Sign() <= 0 {
		return nil, nil
	}
	// A counter-clockwise loop of the section runs counter-clockwise seen from
	// outside on the end cap, and the other way on the start cap or under a
	// reflection.
	seen := 1
	if !end {
		seen = -seen
	}
	if pp.Reflected() {
		seen = -seen
	}
	level := pp.Z0
	if end {
		level = pp.Z1
	}
	poll := &walkPoll{}
	var against []int
	for i, l := range loops {
		sense, corners, err := recordedCorners(ctx, poll, pp, records[i], level)
		if err != nil {
			return nil, err
		}
		if sense == 0 || l.Outer != (i == 0) {
			return nil, nil
		}
		order, err := walkOrder(ctx, poll, l, corners)
		if err != nil {
			return nil, err
		}
		if order == 0 {
			return nil, nil
		}
		runs := sense*seen*order > 0
		if runs != l.Outer {
			against = append(against, i)
		}
	}
	return against, ctx.Err()
}

// recordedCorners returns the sense of a recorded loop of whole, exactly closed
// line segments, +1 counter-clockwise in the section and -1 clockwise, from its
// exact area, and the held position each corner takes on level. The sense is 0
// for any other loop.
func recordedCorners(ctx context.Context, poll *walkPoll, pp prismrecord.Payload, record sectionrecord.LoopRecord,
	level float64) (int, []r3.Vec, error) {
	n := len(record.Segments)
	from := make([]sectionrecord.Point2, n)
	to := make([]sectionrecord.Point2, n)
	for k, segment := range record.Segments {
		if err := poll.use(ctx); err != nil {
			return 0, nil, err
		}
		normalized, err := sectionrecord.NormalizeSegment(segment)
		line, ok := normalized.(sectionrecord.LineSeg)
		if err != nil || !ok {
			return 0, nil, nil //nolint:nilerr // a loop that is not all lines keeps its walk.
		}
		switch {
		case line.TStart == 0 && line.TEnd == 1:
			from[k], to[k] = line.Start, line.End
		case line.TStart == 1 && line.TEnd == 0:
			from[k], to[k] = line.End, line.Start
		default:
			return 0, nil, nil
		}
		for _, x := range [4]float64{from[k].U, from[k].V, to[k].U, to[k].V} {
			if proofbound.IsNonFinite(x) {
				return 0, nil, nil
			}
		}
	}
	var area proofarith.Dyadic
	corners := make([]r3.Vec, n)
	for k := range n {
		if err := poll.use(ctx); err != nil {
			return 0, nil, err
		}
		if to[k] != from[(k+1)%n] {
			return 0, nil, nil
		}
		area = proofarith.DyAdd(area, proofarith.DySubScalar(
			proofarith.DyMul(proofarith.MustDyOf(from[k].U), proofarith.MustDyOf(to[k].V)),
			proofarith.DyMul(proofarith.MustDyOf(to[k].U), proofarith.MustDyOf(from[k].V))))
		corners[k], _ = pp.LiftedVertex(from[k].U, from[k].V, level)
	}
	return area.Sign(), corners, nil
}

// walkOrder reports whether loop l visits corners in their order (+1) or the
// opposite one (-1), each use ending on the vertex the next starts on. It is 0
// when l does neither.
func walkOrder(ctx context.Context, poll *walkPoll, l *topo.Loop, corners []r3.Vec) (int, error) {
	n := len(corners)
	first := topobuild.CoEdgeStart(l.CoEdges[0])
	second := topobuild.CoEdgeStart(l.CoEdges[1])
	if first == nil || second == nil {
		return 0, nil
	}
	at := slices.Index(corners, first.Position)
	if at < 0 {
		return 0, nil
	}
	order := 0
	switch second.Position {
	case corners[(at+1)%n]:
		order = 1
	case corners[(at+n-1)%n]:
		order = -1
	default:
		return 0, nil
	}
	for i, ce := range l.CoEdges {
		if err := poll.use(ctx); err != nil {
			return 0, err
		}
		start := topobuild.CoEdgeStart(ce)
		if start == nil || start.Position != corners[((at+order*i)%n+n)%n] ||
			topobuild.CoEdgeEnd(ce) != topobuild.CoEdgeStart(l.CoEdges[(i+1)%n]) {
			return 0, nil
		}
	}
	return order, nil
}

// runBack reverses the loops of f that loops names, each from the same first
// use: the uses are taken in the opposite order and every one changes its
// direction. The face's surface, side, curves and vertices stay.
func runBack(ctx context.Context, f *topo.Face, loops []int) error {
	poll := &walkPoll{}
	for _, i := range loops {
		walk := f.Loops[i].CoEdges
		slices.Reverse(walk[1:])
		for j := range walk {
			if err := poll.use(ctx); err != nil {
				return err
			}
			walk[j].Forward = !walk[j].Forward
		}
	}
	return ctx.Err()
}
