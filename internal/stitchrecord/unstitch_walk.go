package stitchrecord

import (
	"context"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/boundarywalk"
	"github.com/lestrrat-3d/decad/internal/capband"
	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/freeform"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/survey2d"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// This file settles which way the loops of a solid's flat faces, and of a mirrored
// sheet's faces, run in the Unstitch sheets
// (agent-docs/surface-design.md §6.5).
//
// For a solid, the body's builder gives the premise of the proof: each vertex node
// stands for one point of the denoted body, within its Bound of the held position;
// each straight edge is the segment between its own two points; each face is the
// flat polygon of its loops; and the faces are the body's boundary once. Under it
// the proof reads no face normal. Each edge is used once each way, which leaves two directions for
// all the loops of one connected surface, and the sign of the volume that
// surface encloses picks the outward one.

const (
	// maxWalkUses is the most loop uses, and the most pairs of surfaces, one
	// proof reads; a body that needs more proves nothing.
	maxWalkUses = 1 << 20
	// walkPollUses is how many charged steps, or uses runBack swaps or turns,
	// pass between two polls.
	walkPollUses = 256
	// walkSlack bounds, as a share of the sum of its terms' magnitudes, what a
	// float sum of at most maxWalkUses areas or volumes loses to rounding.
	walkSlack = 1e-9
	// walkTiny is the smallest six-volume read exactly that still compares.
	walkTiny = 0x1p-900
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

// admit reports whether the body's record comes from a builder whose topology
// meets the premise above and states corners and levels that meet it too
// (agent-docs/surface-design.md §6.5). It reads at most w.limit slabs, regions,
// loops and segments.
func (w *walkProof) admit(ctx context.Context, payload topo.Payload) (bool, error) {
	switch p := payload.(type) {
	case prismrecord.Payload:
		if !w.lifts(p.Frame, p.Xform) {
			return false, nil
		}
		return w.cornersHold(ctx, p.Profile)
	case stackedrecord.Payload:
		if !w.lifts(p.Frame, p.Xform) {
			return false, nil
		}
		for k, slab := range p.Slabs {
			if ok, err := w.record(ctx); err != nil || !ok {
				return false, err
			}
			// Walls on both sides of a joined level share its corners, so both
			// sides must denote one level.
			if k > 0 {
				below, above := p.Slabs[k-1].DenotedZ1(), slab.DenotedZ0()
				if below == nil || above == nil || below.Cmp(above) != 0 {
					return false, nil
				}
			}
			for _, region := range slab.Regions {
				if ok, err := w.record(ctx); err != nil || !ok {
					return false, err
				}
				ok, err := w.cornersHold(ctx, region)
				if err != nil || !ok {
					return false, err
				}
			}
		}
		return true, nil
	case capblend.Payload:
		// A loft section's cap blend charges the loft's departure to the body's
		// readings and not to its corners, so only a source that states none is
		// read. A draft or fillet view is no body's chamfer.
		if departs(p.LoftSource) || p.Draft || p.Fillet || !w.lifts(p.Frame, p.Xform) {
			return false, nil
		}
		ok, err := w.cornersHold(ctx, p.Profile)
		if err != nil || !ok {
			return false, err
		}
		return w.bevelsFlat(ctx, p)
	}
	return false, nil
}

// departs reports whether a cap blend's loft source states a departure: any of
// its three proven allowances other than an exact zero. A blend with no loft
// source departs from nothing.
func departs(source *capblend.LoftSource) bool {
	return source != nil && (source.Proof.FacetDeparture != 0 || source.Proof.AreaSlack != 0 || source.Proof.VolSymDiff != 0)
}

// lifts keeps how far the record's held frame and placement stretch a
// plane-local displacement, and reports false where that has no bound.
func (w *walkProof) lifts(frame r3.Frame, xform r3.Transform) bool {
	w.stretch = prismrecord.Payload{Frame: frame, Xform: xform}.LiftFactor()
	return !proofbound.IsNonFinite(w.stretch)
}

// bevelsFlat asks that each cap side of a chamfered loop stay parallel to its
// wall, which keeps each straight bevel flat. The builder offsets one carrier
// per coalesced walk, so every segment there must be a whole line record and
// run in the walk's one exact direction: the carrier then is the recorded line.
// The corners are asked of the builder's own joins at the builder's own
// setback: a miter lies on both offset lines, and a G1 join lies on the leaving
// one alone, so its two walls must run in one exact direction.
func (w *walkProof) bevelsFlat(ctx context.Context, p capblend.Payload) (bool, error) {
	// The builder's steps are charged and polled as the proof's own.
	budget := &proofbound.WorkBudget{StepFn: func() error { return w.spend(ctx) }, ErrFn: ctx.Err}
	work := freeform.NewFreeformWork()
	for li := range 1 + len(p.Profile.Holes) {
		if !p.StartLoops[li] && !p.EndLoops[li] {
			continue
		}
		loop := p.Profile.Outer
		if li > 0 {
			loop = p.Profile.Holes[li-1]
		}
		walks, err := capband.LoopWalks(budget, loop, work)
		if err != nil {
			return false, err
		}
		for _, side := range walks {
			if err := w.spend(ctx); err != nil {
				return false, err
			}
			if !side.IsLine() {
				return false, nil
			}
			for _, s := range side.Segs {
				if err := w.spend(ctx); err != nil {
					return false, err
				}
				if !wholeLine(loop.Segments[s]) || !sameDirection(loop.Segments[side.Segs[0]], loop.Segments[s]) {
					return false, nil
				}
			}
		}
		for _, end := range [...]struct {
			chamfered bool
			setback   float64
		}{{p.StartLoops[li], p.Start.Dc}, {p.EndLoops[li], p.End.Dc}} {
			if !end.chamfered {
				continue
			}
			joins, err := p.OffsetJoins(budget, li, survey2d.CornerLoop{Walks: walks}, end.setback)
			if err != nil {
				return false, err
			}
			for i, join := range joins {
				if err := w.spend(ctx); err != nil {
					return false, err
				}
				if join.Arc {
					return false, nil
				}
				arriving := walks[(i+len(walks)-1)%len(walks)].Segs
				if join.G1 && !sameDirection(loop.Segments[arriving[len(arriving)-1]], loop.Segments[walks[i].Segs[0]]) {
					return false, nil
				}
			}
		}
	}
	return true, nil
}

// wholeLine reports whether seg is a line record walked from one of its recorded
// ends to the other.
func wholeLine(seg sectionrecord.CurveSegment) bool {
	line, ok := seg.(sectionrecord.LineSeg)
	return ok && (line.TStart == 0 && line.TEnd == 1 || line.TStart == 1 && line.TEnd == 0)
}

// sameDirection reports whether two recorded line segments are walked in one
// exact direction.
func sameDirection(a, b sectionrecord.CurveSegment) bool {
	walked := func(seg sectionrecord.CurveSegment) (u, v *big.Rat) {
		line, ok := seg.(sectionrecord.LineSeg)
		if !ok {
			return nil, nil
		}
		su, sv := proofarith.FloatRat(line.Start.U), proofarith.FloatRat(line.Start.V)
		eu, ev := proofarith.FloatRat(line.End.U), proofarith.FloatRat(line.End.V)
		if su == nil || sv == nil || eu == nil || ev == nil {
			return nil, nil
		}
		u, v = eu.Sub(eu, su), ev.Sub(ev, sv)
		if line.TEnd < line.TStart {
			u.Neg(u)
			v.Neg(v)
		}
		return u, v
	}
	au, av := walked(a)
	bu, bv := walked(b)
	if au == nil || bu == nil {
		return false
	}
	cross := new(big.Rat).Sub(new(big.Rat).Mul(au, bv), new(big.Rat).Mul(av, bu))
	dot := new(big.Rat).Add(new(big.Rat).Mul(au, bu), new(big.Rat).Mul(av, bv))
	return cross.Sign() == 0 && dot.Sign() > 0
}

// record charges one read of the body's record and reports whether the record
// still fits the limit.
func (w *walkProof) record(ctx context.Context) (bool, error) {
	if w.records >= w.limit {
		return false, nil
	}
	w.records++
	return true, w.spend(ctx)
}

// cornersHold asks, at every junction of the section's loops, for the one point
// both recorded sides run to, and keeps how far the furthest one lies from the
// corner the builder holds there.
func (w *walkProof) cornersHold(ctx context.Context, section momentinput.Profile) (bool, error) {
	for i := -1; i < len(section.Holes); i++ {
		loop := section.Outer.Segments
		if i >= 0 {
			loop = section.Holes[i].Segments
		}
		if ok, err := w.record(ctx); err != nil || !ok {
			return false, err
		}
		for k, seg := range loop {
			if ok, err := w.record(ctx); err != nil || !ok {
				return false, err
			}
			gap, ok := cornerGap(loop[(k+len(loop)-1)%len(loop)], seg)
			if !ok {
				return false, nil
			}
			w.gap = max(w.gap, gap)
		}
		if ok, err := w.mergedStraight(ctx, sectionrecord.LoopRecord{Segments: loop}); err != nil || !ok {
			return false, err
		}
	}
	return true, nil
}

// mergedStraight asks that every side the builder merges into one flat wall
// record one line. The builder keeps no corner where two such sides join, so a
// junction off the wall's line would leave a strip whose volume no charge
// covers. Every corner cornersHold takes lies on the recorded lines of both its
// sides, a closing chord's included, so the wall's own two corners lie on that
// line too. Sides that run back over each other stay on it and enclose nothing.
func (w *walkProof) mergedStraight(ctx context.Context, loop sectionrecord.LoopRecord) (bool, error) {
	steps := &proofbound.WorkBudget{StepFn: func() error { return w.spend(ctx) }, ErrFn: ctx.Err}
	walks, err := capband.LoopWalks(steps, loop, freeform.NewFreeformWork())
	if err != nil {
		return false, err
	}
	for _, side := range walks {
		if err := w.spend(ctx); err != nil {
			return false, err
		}
		if len(side.Segs) < 2 {
			continue
		}
		first, ok := loop.Segments[side.Segs[0]].(sectionrecord.LineSeg)
		if !ok {
			return false, nil
		}
		for _, s := range side.Segs[1:] {
			if err := w.spend(ctx); err != nil {
				return false, err
			}
			line, ok := loop.Segments[s].(sectionrecord.LineSeg)
			if !ok || !momentinput.OneLine(first, line) {
				return false, nil
			}
		}
	}
	return true, nil
}

// cornerGap is how far the point both sides of a junction of two lines run to
// (momentinput.LineJunction) lies from the point the builder lifts there
// (boundarywalk.JunctionVertex), in the section's plane. It reports false where
// there is no such point.
func cornerGap(prevSeg, nextSeg sectionrecord.CurveSegment) (float64, bool) {
	a, okA := prevSeg.(sectionrecord.LineSeg)
	b, okB := nextSeg.(sectionrecord.LineSeg)
	if !okA || !okB || a.Start == a.End || b.Start == b.End {
		return 0, false
	}
	// Two sides recorded from one point, the second from its start: the builder
	// holds that very point.
	if b.TStart == 0 && (a.TEnd == 1 && a.End == b.Start || a.TEnd == 0 && a.Start == b.Start) &&
		!proofbound.IsNonFinite(b.Start.U) && !proofbound.IsNonFinite(b.Start.V) {
		return 0, true
	}
	corner, ok := momentinput.LineJunction(a, b)
	if !ok {
		return 0, false
	}
	prev, errPrev := boundarywalk.WalkOf(a, nil)
	next, errNext := boundarywalk.WalkOf(b, nil)
	if errPrev != nil || errNext != nil {
		return 0, false
	}
	u, v, _ := boundarywalk.JunctionVertex(a, prev, b, next)
	held := freeform.RatPoint{U: proofarith.FloatRat(u), V: proofarith.FloatRat(v)}
	if held.U == nil || held.V == nil {
		return 0, false
	}
	du, dv := new(big.Rat).Sub(corner.U, held.U), new(big.Rat).Sub(corner.V, held.V)
	gap := proofbound.RatSqrtUp(new(big.Rat).Add(du.Mul(du, du), dv.Mul(dv, dv)))
	return gap, !proofbound.IsNonFinite(gap)
}

// walkLoop is one loop: its corners, its face, and its place in the groups of
// loops whose directions are tied together. flip says that the loop's direction
// is turned relative to the loop up names; a loop that names itself heads its
// group, and rank bounds the height of the group under it. surface numbers the
// loop's connected surface and next names the surface's following loop, or -1.
type walkLoop struct {
	from, to      int
	face          int
	up            int
	surface, next int
	rank          uint8
	flip          bool
	outer         bool
}

// walkSurface is one connected surface: the sum of six times the volume of its
// fans, the sum of the terms' magnitudes, a bound on the fans' area, its first
// corner, the box of its corners and its first loop. rough says that a term's
// product may leave the floats' normal range, so no float sum decides.
type walkSurface struct {
	sum, size, area float64
	anchor, lo, hi  r3.Vec
	first           int
	rough, flip     bool
}

// walkProof is one proof under way. records counts the reads of the body's
// record, stretch is the most the record's lift stretches a plane-local
// displacement, gap is the furthest a denoted corner lies from the held one in
// the section's plane and delta bounds how far any corner of the body may move.
type walkProof struct {
	poll    walkPoll
	limit   int
	records int
	stretch float64
	gap     float64
	delta   float64
	corners []r3.Vec
	loops   []walkLoop
}

// spend charges one step.
func (w *walkProof) spend(ctx context.Context) error { return w.poll.use(ctx) }

// MirroredWalls returns the loops that run against their face's normal where body
// is a mirrored sheet whose builder fixes the answer: every loop of every face
// (topo.RunsAgainst). Each Unstitch sheet runs them back. face
// answers each of the body's count faces and is asked only for such a body. Any
// other body reports false.
func MirroredWalls(ctx context.Context, body *topo.Body, count int, face func(int) *topo.Face) (map[*topo.Face][]int, bool, error) {
	if !topo.RunsAgainst(body) {
		return nil, false, nil
	}
	poll := &walkPoll{}
	turns := make(map[*topo.Face][]int, count)
	for i := range count {
		f := face(i)
		loops := make([]int, len(f.Loops))
		for k := range loops {
			if err := poll.use(ctx); err != nil {
				return nil, false, err
			}
			loops[k] = k
		}
		turns[f] = loops
	}
	return turns, true, ctx.Err()
}

// ProveBodyWalk returns, for each face of one solid, the loops that run against
// the body's outside, which its sheet runs back. face answers each of the
// body's count faces and is asked only for an admitted body. It answers only
// where the body's builder is admitted, every face is flat with straight edges
// and every sign is proven; otherwise it reports false, with no error, and
// every face keeps its walk.
func ProveBodyWalk(ctx context.Context, body *topo.Body, count int, face func(int) *topo.Face) (map[*topo.Face][]int, bool, error) {
	return proveBodyWalk(ctx, body, count, face, maxWalkUses)
}

func proveBodyWalk(ctx context.Context, body *topo.Body, count int, face func(int) *topo.Face, limit int) (map[*topo.Face][]int, bool, error) {
	if err := ctx.Err(); err != nil {
		return nil, false, err
	}
	if body == nil || !body.Solid {
		return nil, false, nil
	}
	w := &walkProof{limit: limit}
	return w.prove(ctx, body, count, face)
}

// prove is the proof of one solid body.
func (w *walkProof) prove(ctx context.Context, body *topo.Body, count int, face func(int) *topo.Face) (map[*topo.Face][]int, bool, error) {
	ok, err := w.admit(ctx, body.ReadPayload())
	if err != nil || !ok {
		return nil, false, err
	}
	if count < 0 || count > w.limit {
		return nil, false, nil
	}
	faces := make([]*topo.Face, count)
	for i := range faces {
		if err := w.spend(ctx); err != nil {
			return nil, false, err
		}
		faces[i] = face(i)
	}
	ok, err = w.read(ctx, faces)
	if err != nil || !ok {
		return nil, false, err
	}
	// A builder's corner bound sums displacements stated in the section's plane
	// and levels with the rounding of the lifted point. The terms are
	// nonnegative, so stretching the whole sum covers each displacement's image.
	if w.stretch > 1 {
		w.delta = proofbound.ProductUpper(w.stretch, w.delta)
	}
	// The held corner's distance from the region's corner is in the plane too:
	// it lifts to at most its length times stretch, which is below two.
	if w.gap > 0 {
		w.delta = proofbound.AbsSumUpper(w.delta, proofbound.ProductUpper(2, w.gap))
	}
	ok, err = w.linkHoles(ctx, faces)
	if err != nil || !ok {
		return nil, false, err
	}
	surfaces, err := w.fans(ctx)
	if err != nil {
		return nil, false, err
	}
	ok, err = w.orient(ctx, surfaces, body.Volume.Value.Base(), body.Volume.Bound.Base())
	if err != nil || !ok {
		return nil, false, err
	}
	turns, err := w.turns(ctx, faces, surfaces)
	if err != nil {
		return nil, false, err
	}
	if err := ctx.Err(); err != nil {
		return nil, false, err
	}
	return turns, true, nil
}

// read admits every face, gathers the corners and ties the two loops of each
// edge: after turning, their two uses of it run opposite ways.
func (w *walkProof) read(ctx context.Context, faces []*topo.Face) (bool, error) {
	uses, loops := 0, 0
	for _, f := range faces {
		if err := w.spend(ctx); err != nil {
			return false, err
		}
		if f == nil || len(f.Loops) == 0 {
			return false, nil
		}
		if _, flat := f.Surface.(surfacegeom.Plane); !flat {
			return false, nil
		}
		outers := 0
		for _, l := range f.Loops {
			if err := w.spend(ctx); err != nil {
				return false, err
			}
			if l == nil || len(l.CoEdges) < 3 || len(l.CoEdges) > w.limit-uses {
				return false, nil
			}
			uses += len(l.CoEdges)
			loops++
			if l.Outer {
				outers++
			}
		}
		if outers != 1 {
			return false, nil
		}
	}
	w.corners = make([]r3.Vec, 0, uses)
	w.loops = make([]walkLoop, 0, loops)
	type first struct {
		loop            int
		forward, paired bool
	}
	edges := make(map[*topo.Edge]first, uses/2)
	open := 0
	for i, f := range faces {
		for _, l := range f.Loops {
			li := len(w.loops)
			w.loops = append(w.loops, walkLoop{from: len(w.corners), face: i, up: li, outer: l.Outer})
			for k, ce := range l.CoEdges {
				if err := w.spend(ctx); err != nil {
					return false, err
				}
				e := ce.Edge
				if e == nil || len(e.Faces) != 2 || e.Start == nil || e.End == nil || e.Start.Position == e.End.Position {
					return false, nil
				}
				if _, straight := e.Curve.(surfacegeom.Line3); !straight {
					return false, nil
				}
				next := l.CoEdges[(k+1)%len(l.CoEdges)]
				if next.Edge == nil || next.Edge.Start == nil || next.Edge.End == nil {
					return false, nil
				}
				start := topobuild.CoEdgeStart(ce)
				if topobuild.CoEdgeEnd(ce) != topobuild.CoEdgeStart(next) || !proofbound.FiniteVec(start.Position) {
					return false, nil
				}
				bound := start.Bound.Base()
				if proofbound.IsNonFinite(bound) || bound < 0 {
					return false, nil
				}
				w.delta = max(w.delta, bound)
				w.corners = append(w.corners, start.Position)
				u, seen := edges[e]
				if !seen {
					edges[e] = first{loop: li, forward: ce.Forward}
					open++
					continue
				}
				if u.paired || w.loops[u.loop].face == i {
					return false, nil
				}
				tied, err := w.tie(ctx, u.loop, li, u.forward == ce.Forward)
				if err != nil || !tied {
					return false, err
				}
				u.paired = true
				edges[e] = u
				open--
			}
			w.loops[li].to = len(w.corners)
		}
	}
	return open == 0, nil
}

// head returns the loop heading i's group and whether i is turned relative to
// it, shortening the path it climbs. Each hop is charged.
func (w *walkProof) head(ctx context.Context, i int) (int, bool, error) {
	turned := false
	for w.loops[i].up != i {
		if err := w.spend(ctx); err != nil {
			return 0, false, err
		}
		up := w.loops[i].up
		if above := w.loops[up].up; above != up {
			w.loops[i].flip = w.loops[i].flip != w.loops[up].flip
			w.loops[i].up = above
		}
		turned = turned != w.loops[i].flip
		i = w.loops[i].up
	}
	return i, turned, nil
}

// tie records that exactly one of the loops a and b is turned where differ is
// true, and both or neither where it is false. It reports false where that
// contradicts what the two groups already hold.
func (w *walkProof) tie(ctx context.Context, a, b int, differ bool) (bool, error) {
	ha, ta, err := w.head(ctx, a)
	if err != nil {
		return false, err
	}
	hb, tb, err := w.head(ctx, b)
	if err != nil {
		return false, err
	}
	if ha == hb {
		return (ta != tb) == differ, nil
	}
	// The lower group goes under the higher one, which keeps every path short.
	if w.loops[ha].rank < w.loops[hb].rank {
		ha, hb = hb, ha
	}
	if w.loops[ha].rank == w.loops[hb].rank {
		w.loops[ha].rank++
	}
	w.loops[hb].up = ha
	w.loops[hb].flip = (ta != tb) != differ
	return true, nil
}

// walkArea is twice a loop's area vector as a float sum, the sums of its terms'
// magnitudes, and half the most any component of the vector can change when its
// corners move by up to delta.
type walkArea struct {
	sum, size [3]float64
	allow     float64
	rough     bool
}

// walkOrdinary reports whether every component of v is zero or of a size whose
// products of two and of three stay in the floats' normal range, so that a
// rounding share of a sum bounds what its float terms lose.
func walkOrdinary(v r3.Vec) bool {
	for _, c := range [...]float64{v.X, v.Y, v.Z} {
		if a := math.Abs(c); a != 0 && !(a >= 0x1p-300 && a <= 0x1p300) {
			return false
		}
	}
	return true
}

func (w *walkProof) loopArea(ctx context.Context, l walkLoop) (walkArea, error) {
	var out walkArea
	a := w.corners[l.from]
	for k := l.from + 1; k+1 < l.to; k++ {
		if err := w.spend(ctx); err != nil {
			return out, err
		}
		u, v := w.corners[k].Sub(a), w.corners[k+1].Sub(a)
		cross := u.Cross(v)
		out.rough = out.rough || !walkOrdinary(u) || !walkOrdinary(v)
		out.sum[0] += cross.X
		out.sum[1] += cross.Y
		out.sum[2] += cross.Z
		out.size[0] += math.Abs(u.Y*v.Z) + math.Abs(u.Z*v.Y)
		out.size[1] += math.Abs(u.Z*v.X) + math.Abs(u.X*v.Z)
		out.size[2] += math.Abs(u.X*v.Y) + math.Abs(u.Y*v.X)
		out.allow = proofbound.AbsSumUpper(out.allow,
			proofbound.PerturbedTriangleAreaAllow(a, w.corners[k], w.corners[k+1], w.delta))
	}
	return out, nil
}

// areaSign is the proven sign of the denoted loop's area about one axis, or 0.
// A float sum decides where it clears its own rounding and the corners' motion,
// else exact arithmetic.
func (w *walkProof) areaSign(ctx context.Context, l walkLoop, area walkArea, axis int) (int, error) {
	need := proofbound.ProductUpper(2, area.allow)
	if proofbound.IsNonFinite(need) {
		return 0, nil
	}
	sum, size := area.sum[axis], area.size[axis]
	if !area.rough && walkClears(sum, size, need) {
		if sum > 0 {
			return 1, nil
		}
		return -1, nil
	}
	var exact proofarith.Dyadic
	a := proofarith.DyVec(w.corners[l.from])
	for k := l.from + 1; k+1 < l.to; k++ {
		if err := w.spend(ctx); err != nil {
			return 0, err
		}
		cross := proofarith.DvCross(proofarith.DvSub(proofarith.DyVec(w.corners[k]), a),
			proofarith.DvSub(proofarith.DyVec(w.corners[k+1]), a))
		exact = proofarith.DyAdd(exact, cross[axis])
	}
	if proofarith.DyCmp(proofarith.DyAbs(exact), proofarith.DyOfFinite(need)) <= 0 {
		return 0, nil
	}
	return exact.Sign(), nil
}

// walkClears reports whether a float sum of terms of total magnitude size is
// further from zero than its rounding and need together.
func walkClears(sum, size, need float64) bool {
	return size > 1e-200 && !math.IsInf(size, 0) && math.Abs(sum) > proofbound.AbsSumUpper(walkSlack*size, need)
}

// linkHoles ties each hole to its face's outer loop: after turning, the two run
// opposite ways about the axis the outer loop's area is largest on.
func (w *walkProof) linkHoles(ctx context.Context, faces []*topo.Face) (bool, error) {
	from := 0
	for _, f := range faces {
		n := len(f.Loops)
		group := w.loops[from : from+n]
		base := from
		from += n
		if n == 1 {
			continue
		}
		outer := 0
		for i, l := range group {
			if err := w.spend(ctx); err != nil {
				return false, err
			}
			if l.outer {
				outer = i
			}
		}
		area, err := w.loopArea(ctx, group[outer])
		if err != nil {
			return false, err
		}
		axis := 0
		for k := 1; k < 3; k++ {
			if math.Abs(area.sum[k]) > math.Abs(area.sum[axis]) {
				axis = k
			}
		}
		sign, err := w.areaSign(ctx, group[outer], area, axis)
		if err != nil || sign == 0 {
			return false, err
		}
		for i, l := range group {
			if i == outer {
				continue
			}
			hole, err := w.loopArea(ctx, l)
			if err != nil {
				return false, err
			}
			own, err := w.areaSign(ctx, l, hole, axis)
			if err != nil || own == 0 {
				return false, err
			}
			tied, err := w.tie(ctx, base+outer, base+i, own == sign)
			if err != nil || !tied {
				return false, err
			}
		}
	}
	return true, nil
}

// fans groups the loops into surfaces and adds up, for each, the volume of one
// fixed triangulation, a fan from each loop's first corner, its turned loops
// turned. It leaves every loop naming its group's head, its surface and the
// surface's next loop.
func (w *walkProof) fans(ctx context.Context) ([]walkSurface, error) {
	count := 0
	for i := range w.loops {
		h, turned, err := w.head(ctx, i)
		if err != nil {
			return nil, err
		}
		w.loops[i].up, w.loops[i].flip = h, turned
		if h == i {
			w.loops[i].surface = count
			count++
		}
	}
	surfaces := make([]walkSurface, count)
	for i := range surfaces {
		surfaces[i].first = -1
	}
	for i := len(w.loops) - 1; i >= 0; i-- {
		if err := w.spend(ctx); err != nil {
			return nil, err
		}
		l := &w.loops[i]
		l.surface = w.loops[l.up].surface
		s := &surfaces[l.surface]
		l.next, s.first = s.first, i
	}
	for i, l := range w.loops {
		s := &surfaces[l.surface]
		if s.first == i {
			s.anchor, s.lo, s.hi = w.corners[l.from], w.corners[l.from], w.corners[l.from]
		}
		turned := l.flip
		sign := 1.0
		if turned {
			sign = -1
		}
		for k := l.from; k < l.to; k++ {
			if err := w.spend(ctx); err != nil {
				return nil, err
			}
			c := w.corners[k]
			s.lo = r3.NewVec(math.Min(s.lo.X, c.X), math.Min(s.lo.Y, c.Y), math.Min(s.lo.Z, c.Z))
			s.hi = r3.NewVec(math.Max(s.hi.X, c.X), math.Max(s.hi.Y, c.Y), math.Max(s.hi.Z, c.Z))
		}
		a := w.corners[l.from]
		x := a.Sub(s.anchor)
		for k := l.from + 1; k+1 < l.to; k++ {
			if err := w.spend(ctx); err != nil {
				return nil, err
			}
			b, c := w.corners[k], w.corners[k+1]
			y, z := b.Sub(s.anchor), c.Sub(s.anchor)
			s.rough = s.rough || !walkOrdinary(x) || !walkOrdinary(y) || !walkOrdinary(z)
			s.sum += sign * x.Dot(y.Cross(z))
			s.size += math.Abs(x.X)*(math.Abs(y.Y*z.Z)+math.Abs(y.Z*z.Y)) +
				math.Abs(x.Y)*(math.Abs(y.Z*z.X)+math.Abs(y.X*z.Z)) +
				math.Abs(x.Z)*(math.Abs(y.X*z.Y)+math.Abs(y.Y*z.X))
			if w.delta > 0 {
				// The product of the two sides' L1 lengths is at least twice the
				// held triangle's area.
				u, v := b.Sub(a), c.Sub(a)
				s.area = proofbound.AbsSumUpper(s.area,
					proofbound.ProductUpper(math.Abs(u.X)+math.Abs(u.Y)+math.Abs(u.Z), math.Abs(v.X)+math.Abs(v.Y)+math.Abs(v.Z)),
					proofbound.PerturbedTriangleAreaAllow(a, b, c, w.delta))
			}
		}
	}
	return surfaces, nil
}

// orient picks each surface's outward direction by the sign of its volume,
// charged for the corners' motion, proves the surfaces apart, and refuses where
// their volumes cannot add up to the body's own.
func (w *walkProof) orient(ctx context.Context, surfaces []walkSurface, volume, volumeBound float64) (bool, error) {
	// The pairs are counted before any surface is read exactly.
	if n := int64(len(surfaces)); n*(n-1)/2 > int64(w.limit) {
		return false, nil
	}
	total, slack := 0.0, 0.0
	for i := range surfaces {
		s := &surfaces[i]
		charge := 0.0
		if w.delta > 0 {
			charge = proofbound.SweptVolumeAllow(w.delta, s.area)
		}
		need := proofbound.ProductUpper(6, charge)
		if proofbound.IsNonFinite(need) {
			return false, nil
		}
		if !s.rough && walkClears(s.sum, s.size, need) {
			s.flip = s.sum < 0
			total += math.Abs(s.sum) / 6
			slack = proofbound.AbsSumUpper(slack, charge, walkSlack*s.size/6)
			continue
		}
		exact, err := w.exactVolume(ctx, *s)
		if err != nil {
			return false, err
		}
		size := proofarith.DyAbs(exact)
		if proofarith.DyCmp(size, proofarith.DyOfFinite(need)) <= 0 {
			return false, nil
		}
		s.flip = exact.Sign() < 0
		low, high := proofarith.DyFloatDown(size), proofarith.DyFloatUp(size)
		// Above this the sixths below stay in the floats' normal range, where the
		// comparison's slack covers their rounding. Nearer zero a sixth rounds
		// by a subnormal step, which it does not.
		if low < walkTiny {
			return false, nil
		}
		total += high / 6
		slack = proofbound.AbsSumUpper(slack, charge, (high-low)/6)
	}
	// Reject only: the outward volumes must be able to add up to the volume the
	// builder published.
	off, allow := math.Abs(total-volume), proofbound.AbsSumUpper(slack, volumeBound, walkSlack*total)
	if proofbound.IsNonFinite(off) || proofbound.IsNonFinite(allow) || off > allow {
		return false, nil
	}
	for i := range surfaces {
		for j := range i {
			if err := w.spend(ctx); err != nil {
				return false, err
			}
			if !w.apart(surfaces[i], surfaces[j]) {
				return false, nil
			}
		}
	}
	return true, nil
}

// apart reports whether the two surfaces' boxes, each widened by delta, are
// strictly apart on one axis.
func (w *walkProof) apart(a, b walkSurface) bool {
	below := func(hi, lo float64) bool {
		return math.Nextafter(hi+w.delta, math.Inf(1)) < math.Nextafter(lo-w.delta, math.Inf(-1))
	}
	return below(a.hi.X, b.lo.X) || below(b.hi.X, a.lo.X) ||
		below(a.hi.Y, b.lo.Y) || below(b.hi.Y, a.lo.Y) ||
		below(a.hi.Z, b.lo.Z) || below(b.hi.Z, a.lo.Z)
}

// exactVolume is six times the signed volume of the surface's fans, exactly.
func (w *walkProof) exactVolume(ctx context.Context, s walkSurface) (proofarith.Dyadic, error) {
	var sum proofarith.Dyadic
	o := proofarith.DyVec(s.anchor)
	for i := s.first; i >= 0; i = w.loops[i].next {
		if err := w.spend(ctx); err != nil {
			return sum, err
		}
		l := w.loops[i]
		x := proofarith.DvSub(proofarith.DyVec(w.corners[l.from]), o)
		for k := l.from + 1; k+1 < l.to; k++ {
			if err := w.spend(ctx); err != nil {
				return sum, err
			}
			term := proofarith.DvDot(x, proofarith.DvCross(
				proofarith.DvSub(proofarith.DyVec(w.corners[k]), o),
				proofarith.DvSub(proofarith.DyVec(w.corners[k+1]), o)))
			if l.flip {
				sum = proofarith.DySubScalar(sum, term)
			} else {
				sum = proofarith.DyAdd(sum, term)
			}
		}
	}
	return sum, nil
}

// turns lists each face's loops that the proof turns, in one block.
func (w *walkProof) turns(ctx context.Context, faces []*topo.Face, surfaces []walkSurface) (map[*topo.Face][]int, error) {
	out := make(map[*topo.Face][]int)
	block := make([]int, 0, len(w.loops))
	i := 0
	for _, f := range faces {
		from := len(block)
		for l := range f.Loops {
			if err := w.spend(ctx); err != nil {
				return nil, err
			}
			if w.loops[i].flip != surfaces[w.loops[i].surface].flip {
				block = append(block, l)
			}
			i++
		}
		if len(block) > from {
			out[f] = block[from:len(block):len(block)]
		}
	}
	return out, nil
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
