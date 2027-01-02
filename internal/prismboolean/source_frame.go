package prismboolean

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismplacement"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

// This file states source prisms drawn on different planes in one frame
// (agent-docs/prism-boolean-design.md Part G §3 "Sources on different planes").
// It moves nothing: a record whose image is not a float exactly has no
// statement in the other frame.

// frameChange is the exact map of a plane's records into a parallel plane whose
// axes are the first one's up to order and sign, each under its own placement. Its offset need not be a float:
// only the image of each record must be one. A turned map takes only a circle about the source origin, and rounds
// its levels with that rounding charged.
type frameChange struct {
	same bool
	prismplacement.AxisMap
	// stretch is set for a turned map (prismplacement.TurnedMap), whose U and V are zero.
	stretch *big.Rat
	// defect is a turned map's prismplacement.TurnedMap.Defect, and nil for every other map. A caller of a change that
	// has one charges radiusCharge to its result.
	defect *big.Rat
}

// frameInto is the change from frame from to frame ref, both under xform.
// ok is false where the frames are not parallel or turned by another angle.
func frameInto(ref, from r3.Frame, xform r3.Transform) (frameChange, bool) {
	return placedInto(prismplacement.Operand{Frame: ref, Xform: xform}, prismplacement.Operand{Frame: from, Xform: xform})
}

// placedInto is frameInto for two frames that need not be placed alike: the change from the placed frame from to the
// placed frame into.
func placedInto(into, from prismplacement.Operand) (frameChange, bool) {
	if into == from {
		return frameChange{same: true}, true
	}
	if m, ok := prismplacement.AxisMapOf(into, from); ok {
		return frameChange{AxisMap: m}, true
	}
	m, ok := prismplacement.TurnedMapOf(into, from)
	if !ok {
		return frameChange{}, false
	}
	return frameChange{At: m.At, Flip: m.Flip, stretch: m.Stretch, defect: m.Defect}, true
}

// movedInto is placedInto from frame from under own to frame ref under xform. A placement
// that mirrors one frame against the other has none, since a loop's walk would
// turn round without the sweep.
func movedInto(ref, from r3.Frame, xform, own r3.Transform) (frameChange, bool) {
	c, ok := placedInto(prismplacement.Operand{Frame: ref, Xform: xform}, prismplacement.Operand{Frame: from, Xform: own})
	return c, ok && (c.same || c.mirrors() == c.Flip)
}

// exactFloatSum is at plus each term, and whether the sum is a float exactly.
func exactFloatSum(at *big.Rat, terms ...float64) (float64, bool) {
	sum := new(big.Rat).Set(at)
	for _, term := range terms {
		r := proof.FloatRat(term)
		if r == nil {
			return 0, false
		}
		sum.Add(sum, r)
	}
	return sum.Float64()
}

// point is the image of p. One of its two terms on each axis is zero.
func (c frameChange) point(p momentinput.Point2) (momentinput.Point2, bool) {
	if c.same {
		return p, true
	}
	if c.stretch != nil && p != (momentinput.Point2{}) {
		return p, false
	}
	u, okU := exactFloatSum(c.At[0], c.U.X*p.U, c.V.X*p.V)
	v, okV := exactFloatSum(c.At[1], c.U.Y*p.U, c.V.Y*p.V)
	return momentinput.Point2{U: u, V: v}, okU && okV
}

// mirrors reports whether the map turns a loop's walk around within the plane: the determinant of its in-plane part is
// -1. That is not what Flip says, for two placements that mirror differently give either one without the other.
func (c frameChange) mirrors() bool {
	return c.U.X*c.V.Y-c.V.X*c.U.Y < 0
}

// loop is the image of a loop of whole lines, circles and arcs. A map that
// mirrors the plane turns a loop's walk around, so there the image lists the
// segments from last to first and swaps the ends of each. An arc still runs
// counter-clockwise from its start to its end then, and a circle's record does
// not see the change. An arc whose ends are not exactly as far from its centre
// has no image there: the swap would change its radius. Each segment charges
// budget one step.
func (c frameChange) loop(budget *proofbound.WorkBudget, in momentinput.LoopRecord) (momentinput.LoopRecord, bool, error) {
	if c.same {
		return in, true, nil
	}
	out := momentinput.LoopRecord{Segments: make([]momentinput.CurveSegment, len(in.Segments))}
	mirrored := c.mirrors()
	for i, segment := range in.Segments {
		if err := budget.Step(); err != nil {
			return out, false, err
		}
		at := i
		if mirrored {
			at = len(in.Segments) - 1 - i
		}
		var a, b, m bool
		if _, circle := segment.(momentinput.CircleSeg); !circle && c.stretch != nil {
			return out, false, nil
		}
		switch s := segment.(type) {
		case momentinput.CircleSeg:
			s.Center, m = c.point(s.Center)
			a, b, out.Segments[at] = true, true, s
		case momentinput.LineSeg:
			s.Start, a = c.point(s.Start)
			s.End, b = c.point(s.End)
			if mirrored {
				s.Start, s.End = s.End, s.Start
			}
			m, out.Segments[at] = true, s
		case momentinput.ArcSeg:
			s.Start, a = c.point(s.Start)
			s.End, b = c.point(s.End)
			s.Center, m = c.point(s.Center)
			if mirrored {
				// An arc's radius is its start's distance from the centre, so the
				// swap keeps the circle only where the end stands as far.
				if !sameRadius(s.Center, s.Start, s.End) {
					return out, false, nil
				}
				s.Start, s.End = s.End, s.Start
			}
			out.Segments[at] = s
		}
		if !a || !b || !m {
			return out, false, nil
		}
	}
	return out, true, nil
}

// radiusCharge is how far the circles of region may lie from the ones the map's placement denotes
// (prismplacement.TurnedMap.Defect), rounded up.
func (c frameChange) radiusCharge(region momentinput.Profile) float64 {
	if c.defect == nil || c.defect.Sign() == 0 {
		return 0
	}
	charge := 0.0
	for _, loop := range append([]momentinput.LoopRecord{region.Outer}, region.Holes...) {
		for _, segment := range loop.Segments {
			circle, ok := segment.(momentinput.CircleSeg)
			if !ok {
				continue
			}
			radius := proof.FloatRat(circle.Radius.Base())
			if radius == nil {
				return math.Inf(1)
			}
			charge = max(charge, proofbound.RatFloatUp(radius.Mul(radius, c.defect)))
		}
	}
	return charge
}

// sameRadius reports whether p and q stand exactly as far from center.
func sameRadius(center, p, q momentinput.Point2) bool {
	square := func(at momentinput.Point2) *big.Rat {
		cu, cv, u, v := proof.FloatRat(center.U), proof.FloatRat(center.V), proof.FloatRat(at.U), proof.FloatRat(at.V)
		if cu == nil || cv == nil || u == nil || v == nil {
			return nil
		}
		u.Sub(u, cu)
		v.Sub(v, cv)
		return u.Add(u.Mul(u, u), v.Mul(v, v))
	}
	a, b := square(p), square(q)
	return a != nil && b != nil && a.Cmp(b) == 0
}

// plainLevel reports whether a level denotes its held float and no other value.
func plainLevel(held, delta float64, d prismplacement.LevelDenotation) bool {
	exact, own := prismplacement.DenotedLevel(held, delta, d), proof.FloatRat(held)
	return delta == 0 && exact != nil && own != nil && exact.Cmp(own) == 0
}

// slab is the image of a leaf's slab. A level that carries a displacement or
// denotes another value than its float keeps both only where it does not move.
// The first region's outer loop and holes are restated.
func (c frameChange) slab(budget *proofbound.WorkBudget, in stackedrecord.Slab) (stackedrecord.Slab, bool, error) {
	if c.same {
		return in, true, nil
	}
	loop, ok, err := c.loop(budget, in.Regions[0].Outer)
	if err != nil || !ok {
		return in, false, err
	}
	region := momentinput.Profile{Outer: loop}
	for _, hole := range in.Regions[0].Holes {
		moved, ok, err := c.loop(budget, hole)
		if err != nil || !ok {
			return in, false, err
		}
		region.Holes = append(region.Holes, moved)
	}
	in.Regions = []momentinput.Profile{region}
	if c.stretch != nil {
		if !plainLevel(in.Z0, in.Z0Delta, in.Z0Denoted) || !plainLevel(in.Z1, in.Z1Delta, in.Z1Denoted) {
			return in, false, nil
		}
		low, high := c.level(in.Z0), c.level(in.Z1)
		if c.Flip {
			low, high = high, low
		}
		if low == nil || high == nil {
			return in, false, nil
		}
		var okLow, okHigh bool
		in.Z0, in.Z0Delta, in.Z0Denoted, okLow = roundedLevel(low)
		in.Z1, in.Z1Delta, in.Z1Denoted, okHigh = roundedLevel(high)
		return in, okLow && okHigh, nil
	}
	// A moved level's record is stated for the leaf's own placement.
	in.Z0Denoted, in.Z1Denoted = in.Z0Denoted.Unshared(), in.Z1Denoted.Unshared()
	if c.At[2].Sign() == 0 && !c.Flip {
		return in, true, nil
	}
	if !plainLevel(in.Z0, in.Z0Delta, in.Z0Denoted) || !plainLevel(in.Z1, in.Z1Delta, in.Z1Denoted) {
		return in, false, nil
	}
	in.Z0Denoted, in.Z1Denoted = prismplacement.LevelDenotation{}, prismplacement.LevelDenotation{}
	low, high := in.Z0, in.Z1
	if c.Flip {
		low, high = -high, -low
	}
	var okLow, okHigh bool
	in.Z0, okLow = exactFloatSum(c.At[2], low)
	in.Z1, okHigh = exactFloatSum(c.At[2], high)
	return in, okLow && okHigh, nil
}

// level is the exact image of a level of a turned map.
func (c frameChange) level(z float64) *big.Rat {
	r := proof.FloatRat(z)
	if r == nil {
		return nil
	}
	r.Mul(r, c.stretch)
	if c.Flip {
		r.Neg(r)
	}
	return r.Add(r, c.At[2])
}

// roundedLevel holds an exact level as its nearest float, with that rounding charged and the level denoted.
func roundedLevel(exact *big.Rat) (float64, float64, prismplacement.LevelDenotation, bool) {
	held, _ := exact.Float64()
	if math.IsInf(held, 0) {
		return 0, 0, prismplacement.LevelDenotation{}, false
	}
	delta := proof.RationalFloatError(exact, held)
	return held, delta, prismplacement.DenoteLevel(exact, held, delta), true
}

// through is slab for a tool that a cut takes out of a target between the levels low and high, where the tool reaches past
// both of them. The cut reads nothing of the tool's own levels then, so they need no exact image: the slab takes whole
// numbers past the target's levels instead.
func (c frameChange) through(budget *proofbound.WorkBudget, in stackedrecord.Slab, low, high float64) (stackedrecord.Slab, bool, error) {
	if c.same || c.stretch != nil || !plainLevel(in.Z0, in.Z0Delta, in.Z0Denoted) || !plainLevel(in.Z1, in.Z1Delta, in.Z1Denoted) {
		return in, false, nil
	}
	from, to := in.Z0, in.Z1
	if c.Flip {
		from, to = -to, -from
	}
	bottom, top, z0, z1 := proof.FloatRat(from), proof.FloatRat(to), proof.FloatRat(low), proof.FloatRat(high)
	if bottom == nil || top == nil || z0 == nil || z1 == nil ||
		bottom.Add(bottom, c.At[2]).Cmp(z0) >= 0 || top.Add(top, c.At[2]).Cmp(z1) <= 0 {
		return in, false, nil
	}
	loop, ok, err := c.loop(budget, in.Regions[0].Outer)
	if err != nil || !ok {
		return in, false, err
	}
	return stackedrecord.Slab{Regions: []momentinput.Profile{{Outer: loop}}, Z0: math.Floor(low) - 1, Z1: math.Ceil(high) + 1}, true, nil
}

// frameChanges holds the change into frame ref under xform from every frame met
// so far under own.
type frameChanges struct {
	ref   r3.Frame
	xform r3.Transform
	own   r3.Transform
	pass  *TurnedPass
	known map[r3.Frame]statedChange
}

type statedChange struct {
	frameChange
	ok bool
}

// from is the change from frame own, worked out once for one step.
func (c *frameChanges) from(budget *proofbound.WorkBudget, own r3.Frame) (statedChange, error) {
	if own == c.ref && c.own == c.xform {
		return statedChange{same: true, ok: true}, nil
	}
	if have, ok := c.known[own]; ok {
		return have, nil
	}
	if err := budget.Step(); err != nil {
		return statedChange{}, err
	}
	var out statedChange
	out.frameChange, out.ok = movedInto(c.ref, own, c.xform, c.own)
	out.ok = out.ok && c.pass.admits(out.frameChange)
	if c.known == nil {
		c.known = map[r3.Frame]statedChange{}
	}
	c.known[own] = out
	return out, nil
}

// sourceFrames lists the frames to try for the operands' source prisms, and
// whether prisms held in another frame may be stated there. The first is that of
// the first operand that states one. The second keeps its axes and has its origin
// at the world's: a position given to a plane's own origin is a world coordinate,
// so it is a float there and seldom one from another tool's origin.
//
// Operands that hold a turned solid are stated anew. The mesh of a turned
// solid chords every rim, so the exact build is the tighter one. A set of plain
// prisms is stated anew only with planes, which a caller sets where no pair of
// them joins without a mesh; elsewhere it keeps the route it has. Each operand
// read charges budget one step. More operands than maxSourcePrisms have no
// frame, since each states a prism.
func sourceFrames(budget *proofbound.WorkBudget, operands []*topo.Body, planes bool) (frames []r3.Frame, restate bool, err error) {
	if len(operands) > maxSourcePrisms {
		return nil, false, nil
	}
	restate = planes
	for _, operand := range operands {
		if err := budget.Step(); err != nil {
			return nil, false, err
		}
		own, stated := sourceFrame(operand)
		if stated && len(frames) == 0 {
			frames = append(frames, own)
		}
		_, turned := operand.Payload.(revolveplan.Payload)
		if src, ok := operand.UnionSources.(*SourcePrisms); ok {
			turned = src.turned
		}
		restate = restate || turned
	}
	if len(frames) == 0 || !restate {
		return frames, false, nil
	}
	first := frames[0]
	world, err := r3.NewFrame(r3.Vec{}, first.U(), first.V())
	if err == nil && world != first && world.U() == first.U() && world.V() == first.V() && world.N() == first.N() {
		frames = append(frames, world)
	}
	return frames, true, nil
}
