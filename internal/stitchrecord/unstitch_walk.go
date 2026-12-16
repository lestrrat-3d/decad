package stitchrecord

import (
	"context"
	"math"

	"github.com/lestrrat-3d/decad/internal/capblend"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/surfacegeom"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/decad/internal/topobuild"
	"github.com/lestrrat-3d/r3"
)

// This file settles which way the loops of a solid's flat faces run in its
// Unstitch sheets (agent-docs/surface-design.md §6.5).
//
// The body's builder gives the premise: each vertex node stands for one point of
// the denoted body, within its Bound of the held position; each straight edge is
// the segment between its own two points; each face is the flat polygon of its
// loops; and the faces are the body's boundary once. Under it the proof reads no
// face normal. Each edge is used once each way, which leaves two directions for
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

// walkAdmits reports whether the body's record comes from a builder whose
// topology meets the premise above (agent-docs/surface-design.md §6.5).
func walkAdmits(p topo.Payload) bool {
	switch p := p.(type) {
	case prismrecord.Payload, stackedrecord.Payload:
		return true
	case capblend.Payload:
		// A loft section's cap blend charges the loft's departure to the body's
		// readings and not to its corners.
		return p.LoftSource == nil
	}
	return false
}

// walkLoop is one loop: its corners, its face, and its place in the groups of
// loops whose directions are tied together. flip says that the loop's direction
// is turned relative to the loop up names; a loop that names itself heads its
// group.
type walkLoop struct {
	from, to int
	face     int
	up       int
	flip     bool
	outer    bool
}

// walkSurface is one connected surface: the sum of six times the volume of its
// fans, the sum of the terms' magnitudes, a bound on the fans' area, its first
// corner and the box of its corners.
type walkSurface struct {
	sum, size, area float64
	anchor, lo, hi  r3.Vec
	flip            bool
}

// walkProof is one proof under way. delta is the largest corner bound.
type walkProof struct {
	poll    walkPoll
	limit   int
	delta   float64
	corners []r3.Vec
	loops   []walkLoop
}

// spend charges one step.
func (w *walkProof) spend(ctx context.Context) error { return w.poll.use(ctx) }

// ProveBodyWalk returns, for each face of one solid, the loops that run against
// the body's outside, which its sheet runs back. faces are all of the body's
// faces. It answers only where the body's builder is admitted, every face is
// flat with straight edges and every sign is proven; otherwise it reports
// false, with no error, and every face keeps its walk.
func ProveBodyWalk(ctx context.Context, body *topo.Body, faces []*topo.Face) (map[*topo.Face][]int, bool, error) {
	return proveBodyWalk(ctx, body, faces, maxWalkUses)
}

func proveBodyWalk(ctx context.Context, body *topo.Body, faces []*topo.Face, limit int) (map[*topo.Face][]int, bool, error) {
	if err := ctx.Err(); err != nil {
		return nil, false, err
	}
	if body == nil || !body.Solid || !walkAdmits(body.ReadPayload()) {
		return nil, false, nil
	}
	w := &walkProof{limit: limit}
	ok, err := w.read(ctx, faces)
	if err != nil || !ok {
		return nil, false, err
	}
	ok, err = w.linkHoles(ctx, faces)
	if err != nil || !ok {
		return nil, false, err
	}
	of, surfaces, err := w.fans(ctx)
	if err != nil {
		return nil, false, err
	}
	ok, err = w.orient(ctx, of, surfaces, body.Volume.Value.Base(), body.Volume.Bound.Base())
	if err != nil || !ok {
		return nil, false, err
	}
	turns, err := w.turns(ctx, faces, of, surfaces)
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
				if u.paired || w.loops[u.loop].face == i || !w.tie(u.loop, li, u.forward == ce.Forward) {
					return false, nil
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
// it.
func (w *walkProof) head(i int) (int, bool) {
	turned := false
	for w.loops[i].up != i {
		up := w.loops[i].up
		if above := w.loops[up].up; above != up {
			w.loops[i].flip = w.loops[i].flip != w.loops[up].flip
			w.loops[i].up = above
		}
		turned = turned != w.loops[i].flip
		i = w.loops[i].up
	}
	return i, turned
}

// tie records that exactly one of the loops a and b is turned where differ is
// true, and both or neither where it is false. It reports false where that
// contradicts what the two groups already hold.
func (w *walkProof) tie(a, b int, differ bool) bool {
	ha, ta := w.head(a)
	hb, tb := w.head(b)
	if ha == hb {
		return (ta != tb) == differ
	}
	w.loops[hb].up = ha
	w.loops[hb].flip = (ta != tb) != differ
	return true
}

// walkArea is twice a loop's area vector as a float sum, the sums of its terms'
// magnitudes, and half the most any component of the vector can change when its
// corners move by up to delta.
type walkArea struct {
	sum, size [3]float64
	allow     float64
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
	if walkClears(sum, size, need) {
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
			if !w.tie(base+outer, base+i, own == sign) {
				return false, nil
			}
		}
	}
	return true, nil
}

// fans groups the loops into surfaces and adds up, for each, the volume of one
// fixed triangulation, a fan from each loop's first corner, its turned loops
// turned. It returns each loop's surface.
func (w *walkProof) fans(ctx context.Context) ([]int, []walkSurface, error) {
	of := make([]int, len(w.loops))
	count := 0
	for i := range w.loops {
		if err := w.spend(ctx); err != nil {
			return nil, nil, err
		}
		if h, _ := w.head(i); h == i {
			of[i] = count
			count++
		}
	}
	surfaces := make([]walkSurface, count)
	started := make([]bool, count)
	for i, l := range w.loops {
		h, turned := w.head(i)
		of[i] = of[h]
		s := &surfaces[of[i]]
		if !started[of[i]] {
			started[of[i]] = true
			s.anchor, s.lo, s.hi = w.corners[l.from], w.corners[l.from], w.corners[l.from]
		}
		sign := 1.0
		if turned {
			sign = -1
		}
		for k := l.from; k < l.to; k++ {
			if err := w.spend(ctx); err != nil {
				return nil, nil, err
			}
			c := w.corners[k]
			s.lo = r3.NewVec(math.Min(s.lo.X, c.X), math.Min(s.lo.Y, c.Y), math.Min(s.lo.Z, c.Z))
			s.hi = r3.NewVec(math.Max(s.hi.X, c.X), math.Max(s.hi.Y, c.Y), math.Max(s.hi.Z, c.Z))
		}
		a := w.corners[l.from]
		x := a.Sub(s.anchor)
		for k := l.from + 1; k+1 < l.to; k++ {
			if err := w.spend(ctx); err != nil {
				return nil, nil, err
			}
			b, c := w.corners[k], w.corners[k+1]
			y, z := b.Sub(s.anchor), c.Sub(s.anchor)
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
	return of, surfaces, nil
}

// orient picks each surface's outward direction by the sign of its volume,
// charged for the corners' motion, proves the surfaces apart, and refuses where
// their volumes cannot add up to the body's own.
func (w *walkProof) orient(ctx context.Context, of []int, surfaces []walkSurface, volume, volumeBound float64) (bool, error) {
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
		if walkClears(s.sum, s.size, need) {
			s.flip = s.sum < 0
		} else {
			exact, err := w.exactVolume(ctx, of, i, s.anchor)
			if err != nil {
				return false, err
			}
			if proofarith.DyCmp(proofarith.DyAbs(exact), proofarith.DyOfFinite(need)) <= 0 {
				return false, nil
			}
			s.flip = exact.Sign() < 0
		}
		total += math.Abs(s.sum) / 6
		slack = proofbound.AbsSumUpper(slack, charge, walkSlack*s.size/6)
	}
	// Reject only: the outward volumes must be able to add up to the volume the
	// builder published.
	if !(math.Abs(total-volume) <= proofbound.AbsSumUpper(slack, volumeBound, walkSlack*total)) {
		return false, nil
	}
	pairs := w.limit
	for i := range surfaces {
		for j := range i {
			if pairs == 0 {
				return false, nil
			}
			pairs--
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

// exactVolume is six times the signed volume of surface want's fans, exactly.
func (w *walkProof) exactVolume(ctx context.Context, of []int, want int, anchor r3.Vec) (proofarith.Dyadic, error) {
	var sum proofarith.Dyadic
	o := proofarith.DyVec(anchor)
	for i, l := range w.loops {
		if err := w.spend(ctx); err != nil {
			return sum, err
		}
		if of[i] != want {
			continue
		}
		_, turned := w.head(i)
		x := proofarith.DvSub(proofarith.DyVec(w.corners[l.from]), o)
		for k := l.from + 1; k+1 < l.to; k++ {
			if err := w.spend(ctx); err != nil {
				return sum, err
			}
			term := proofarith.DvDot(x, proofarith.DvCross(
				proofarith.DvSub(proofarith.DyVec(w.corners[k]), o),
				proofarith.DvSub(proofarith.DyVec(w.corners[k+1]), o)))
			if turned {
				sum = proofarith.DySubScalar(sum, term)
			} else {
				sum = proofarith.DyAdd(sum, term)
			}
		}
	}
	return sum, nil
}

// turns lists each face's loops that the proof turns, in one block.
func (w *walkProof) turns(ctx context.Context, faces []*topo.Face, of []int, surfaces []walkSurface) (map[*topo.Face][]int, error) {
	out := make(map[*topo.Face][]int)
	block := make([]int, 0, len(w.loops))
	i := 0
	for _, f := range faces {
		from := len(block)
		for l := range f.Loops {
			if err := w.spend(ctx); err != nil {
				return nil, err
			}
			if _, turned := w.head(i); turned != surfaces[of[i]].flip {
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
