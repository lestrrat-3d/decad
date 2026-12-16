package stitchrecord

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// This file settles which way the loops of a prism's flat faces run in its
// Unstitch sheets (agent-docs/surface-design.md §6.5). Every fact comes from
// the prism record. The section is proven once, and each face is then read
// against the proof.

const (
	// maxWalkUses is the most segments of a section the proof reads; a
	// record holding more proves nothing.
	maxWalkUses = 1 << 20
	// walkPollUses is how many loop headers, segments, corners or uses are
	// read, swapped or turned between two polls.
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

// SectionWalk is what a prism record proves about its section: every loop is
// a polygon of whole line segments, the outer one counter-clockwise and each
// hole clockwise, with the placed position of every corner on both levels.
//
// The turn of a loop says which side the material lies on only for a section
// whose loops are simple, apart from each other and the holes inside the outer
// one. The proof does not check that. It takes it from the maker: it reads only
// a section Extrude recorded from a sketch profile (prismrecord.Payload's
// SketchSection), which sketch arranges that way and Extrude refuses otherwise
// (ErrInvalidProfile).
type SectionWalk struct {
	pp    prismrecord.Payload
	loops []provenLoop
	poll  walkPoll
}

// provenLoop is one recorded loop: where each segment's walk starts, in the
// section and placed on each level.
type provenLoop struct {
	at          []sectionrecord.Point2
	bottom, top []r3.Vec
}

// nativeSection reports whether pp is a prism record whose section and levels
// are the ones it denotes: a section recorded from a sketch profile, no section
// displacement, no carrier record, and two levels in order, both as held and as
// denoted.
func nativeSection(pp *prismrecord.Payload) bool {
	if pp == nil || !pp.SketchSection || pp.SectionDelta != 0 || pp.Carriers != nil || pp.ExactCarriers != nil ||
		!(pp.Z0 < pp.Z1) {
		return false
	}
	z0, z1 := pp.DenotedZ0(), pp.DenotedZ1()
	return z0 != nil && z1 != nil && z0.Cmp(z1) < 0
}

// ProveSectionWalk proves pp's section, reading each segment a fixed number of
// times. It reports false, with a nil walk and no error, for a record that
// proves none.
func ProveSectionWalk(ctx context.Context, pp *prismrecord.Payload) (*SectionWalk, bool, error) {
	return proveSectionWalk(ctx, pp, maxWalkUses)
}

func proveSectionWalk(ctx context.Context, pp *prismrecord.Payload, limit int) (*SectionWalk, bool, error) {
	if !nativeSection(pp) {
		return nil, false, nil
	}
	// A loop holds three segments at least, so more loops than this are over
	// the limit before any of them is read.
	count := len(pp.Profile.Holes) + 1
	if count > limit/3 {
		return nil, false, nil
	}
	loop := func(i int) sectionrecord.LoopRecord {
		if i == 0 {
			return pp.Profile.Outer
		}
		return pp.Profile.Holes[i-1]
	}
	walk := &SectionWalk{pp: *pp}
	total := 0
	for i := range count {
		if err := walk.poll.use(ctx); err != nil {
			return nil, false, err
		}
		n := len(loop(i).Segments)
		if n < 3 || n > limit-total {
			return nil, false, nil
		}
		total += n
	}
	if err := ctx.Err(); err != nil {
		return nil, false, err
	}
	walk.loops = make([]provenLoop, count)
	for i := range count {
		role := -1
		if i == 0 {
			role = 1
		}
		proven, ok, err := walk.proveLoop(ctx, loop(i), role)
		if err != nil || !ok {
			return nil, false, err
		}
		walk.loops[i] = proven
	}
	if err := ctx.Err(); err != nil {
		return nil, false, err
	}
	return walk, true, nil
}

// proveLoop proves one recorded loop: whole line segments that close exactly,
// no two neighbours in one straight line, whether the second runs on or back,
// whose exact area has the sign role.
func (w *SectionWalk) proveLoop(ctx context.Context, record sectionrecord.LoopRecord, role int) (provenLoop, bool, error) {
	n := len(record.Segments)
	from := make([]sectionrecord.Point2, n)
	to := make([]sectionrecord.Point2, n)
	for k, segment := range record.Segments {
		if err := w.poll.use(ctx); err != nil {
			return provenLoop{}, false, err
		}
		normalized, err := sectionrecord.NormalizeSegment(segment)
		line, ok := normalized.(sectionrecord.LineSeg)
		if err != nil || !ok {
			return provenLoop{}, false, nil //nolint:nilerr // a loop that is not all lines proves nothing.
		}
		switch {
		case line.TStart == 0 && line.TEnd == 1:
			from[k], to[k] = line.Start, line.End
		case line.TStart == 1 && line.TEnd == 0:
			from[k], to[k] = line.End, line.Start
		default:
			return provenLoop{}, false, nil
		}
		for _, x := range [4]float64{from[k].U, from[k].V, to[k].U, to[k].V} {
			if proofbound.IsNonFinite(x) {
				return provenLoop{}, false, nil
			}
		}
	}
	var area proofarith.Dyadic
	proven := provenLoop{at: from, bottom: make([]r3.Vec, n), top: make([]r3.Vec, n)}
	for k := range n {
		if err := w.poll.use(ctx); err != nil {
			return provenLoop{}, false, err
		}
		next := (k + 1) % n
		if to[k] != from[next] {
			return provenLoop{}, false, nil
		}
		du, dv := direction(from[k], to[k])
		eu, ev := direction(from[next], to[next])
		turn := proofarith.DySubScalar(proofarith.DyMul(du, ev), proofarith.DyMul(dv, eu))
		if turn.Sign() == 0 {
			return provenLoop{}, false, nil
		}
		area = proofarith.DyAdd(area, proofarith.DySubScalar(
			proofarith.DyMul(proofarith.MustDyOf(from[k].U), proofarith.MustDyOf(to[k].V)),
			proofarith.DyMul(proofarith.MustDyOf(to[k].U), proofarith.MustDyOf(from[k].V))))
		proven.bottom[k], _ = w.pp.LiftedVertex(from[k].U, from[k].V, w.pp.Z0)
		proven.top[k], _ = w.pp.LiftedVertex(from[k].U, from[k].V, w.pp.Z1)
	}
	return proven, area.Sign() == role, nil
}

// direction is b − a, exactly.
func direction(a, b sectionrecord.Point2) (proofarith.Dyadic, proofarith.Dyadic) {
	return proofarith.DySubScalar(proofarith.MustDyOf(b.U), proofarith.MustDyOf(a.U)),
		proofarith.DySubScalar(proofarith.MustDyOf(b.V), proofarith.MustDyOf(a.V))
}

// Against returns the loops of face f that run against its outward normal,
// which its sheet runs back. It answers for a cap or a wall that carries the
// token of a prism build and whose loops visit the proven corners; every
// other face, and a nil w, keeps its walk. It reads f's own uses only.
func (w *SectionWalk) Against(ctx context.Context, f *topo.Face) ([]int, error) {
	if w == nil {
		return nil, nil
	}
	token, ok := f.PrismConstruction()
	if !ok {
		return nil, nil
	}
	kind, loop, segment := token.Place()
	if !token.Matches(f, f.Body, f.Body.Origin.Producer, kind, loop, segment) {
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
	switch kind {
	case topo.PrismFaceCapStart, topo.PrismFaceCapEnd:
		return w.capAgainst(ctx, f.Loops, kind == topo.PrismFaceCapEnd, normal.Value)
	case topo.PrismFaceWall:
		return w.wallAgainst(ctx, f.Loops, loop, segment, normal.Value)
	default:
		return nil, nil
	}
}

// holds reports whether held lies in the open half space of outward, the
// direction the record itself gives the face (prismrecord's ExactFaceNormal).
func holds(held r3.Vec, outward proofarith.DyV3) bool {
	return proofbound.FiniteVec(held) && proofarith.DvDot(proofarith.DyVec(held), outward).Sign() > 0
}

// capAgainst returns the loops of a cap that run against its outward normal.
// end names the cap and held is the normal the face states. It decides every
// loop or none. Seen from outside, the end cap's loops run with their normal
// in the record's order, the start cap's the other way, and a reflection turns
// both over.
func (w *SectionWalk) capAgainst(ctx context.Context, loops []*topo.Loop, end bool, held r3.Vec) ([]int, error) {
	kind, seen := topo.PrismFaceCapStart, -1
	if end {
		kind, seen = topo.PrismFaceCapEnd, 1
	}
	if w.pp.Reflected() {
		seen = -seen
	}
	outward, ok := w.pp.ExactFaceNormal(kind, 0, 0)
	if !ok || len(loops) != len(w.loops) || !holds(held, outward) {
		return nil, nil
	}
	var against []int
	for i, l := range loops {
		corners := w.loops[i].bottom
		if end {
			corners = w.loops[i].top
		}
		if len(l.CoEdges) != len(corners) || l.Outer != (i == 0) {
			return nil, nil
		}
		order, err := walkOrder(ctx, &w.poll, l, corners)
		if err != nil {
			return nil, err
		}
		if order == 0 {
			return nil, nil
		}
		if seen*order < 0 {
			against = append(against, i)
		}
	}
	return against, ctx.Err()
}

// wallAgainst returns the one loop of the wall swept from a recorded segment
// where it runs against the wall's outward normal. The builder walks a wall
// along the segment, up, back and down, which runs with that normal unless
// the placement reflects.
func (w *SectionWalk) wallAgainst(ctx context.Context, loops []*topo.Loop, loop, segment int, held r3.Vec) ([]int, error) {
	if len(loops) != 1 || loop < 0 || loop >= len(w.loops) {
		return nil, nil
	}
	proven := w.loops[loop]
	n := len(proven.at)
	if segment < 0 || segment >= n || len(loops[0].CoEdges) != 4 {
		return nil, nil
	}
	next := (segment + 1) % n
	// The outer loop runs counter-clockwise and a hole clockwise, so the
	// recorded line crossed with the frame's held N, which the section is swept
	// along, points out of the material.
	outward, ok := w.pp.ExactFaceNormal(topo.PrismFaceWall, loop, segment)
	if !ok || !holds(held, outward) {
		return nil, nil
	}
	corners := []r3.Vec{proven.bottom[segment], proven.bottom[next], proven.top[next], proven.top[segment]}
	order, err := walkOrder(ctx, &w.poll, loops[0], corners)
	if err != nil || order == 0 {
		return nil, err
	}
	if w.pp.Reflected() {
		order = -order
	}
	if order > 0 {
		return nil, ctx.Err()
	}
	return []int{0}, ctx.Err()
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
	at := -1
	for i, c := range corners {
		if err := poll.use(ctx); err != nil {
			return 0, err
		}
		if c == first.Position {
			at = i
			break
		}
	}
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
//
// It polls at every walkPollUses-th swap or turn. The last poll covers the ones
// since; where loops is empty it is the one poll of the call.
func runBack(ctx context.Context, f *topo.Face, loops []int) error {
	poll := &walkPoll{}
	for _, i := range loops {
		walk := f.Loops[i].CoEdges
		for a, b := 1, len(walk)-1; a < b; a, b = a+1, b-1 {
			if err := poll.use(ctx); err != nil {
				return err
			}
			walk[a], walk[b] = walk[b], walk[a]
		}
		for j := range walk {
			if err := poll.use(ctx); err != nil {
				return err
			}
			walk[j].Forward = !walk[j].Forward
		}
	}
	return ctx.Err()
}
