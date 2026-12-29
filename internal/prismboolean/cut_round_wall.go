package prismboolean

import (
	"context"
	"math/big"
	"slices"

	"github.com/lestrrat-3d/decad/internal/breprecord"
	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/stackedrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
)

// CutRoundWall is target less tool, two prisms along one axis, where target is
// a plain round one and tool opens its wall over a part of its height, as a
// keyway does (agent-docs/prism-boolean-design.md Part G §3 "Keyway in a plain
// round prism"). The tool's outline is four lines; the result's round wall is
// one face. matched=false with a nil
// error is a silent miss, and only cancellation returns an error. It is the last
// exact route, so no pair another one takes comes here.
func CutRoundWall(ctx context.Context, env topo.Env, target, tool *topo.Body) (*topo.Body, bool, error) {
	pa, okA := target.Payload.(prismrecord.Payload)
	pb, okB := tool.Payload.(prismrecord.Payload)
	if !okA || !okB || pa.Xform != pb.Xform || len(pa.Profile.Holes) != 0 || len(pb.Profile.Holes) != 0 ||
		len(pa.Profile.Outer.Segments) != 1 || len(pb.Profile.Outer.Segments) != 4 {
		return nil, false, nil
	}
	return stackedUnion(ctx, env, []*topo.Body{target, tool}, exprCut, setRule{roundWall: true, byLevel: true})
}

// opensRoundWall reports whether prisms are a round prism and a tool as
// CutRoundWall takes them, both in one frame.
func opensRoundWall(prisms []stackedrecord.Slab) bool {
	if len(prisms) != 2 {
		return false
	}
	target, tool := prisms[0], prisms[1]
	over := tool.Z0 < target.Z1 && target.Z0 < tool.Z1
	through := tool.Z0 <= target.Z0 && target.Z1 <= tool.Z1
	circle, ok := target.Regions[0].Outer.Segments[0].(momentinput.CircleSeg)
	return ok && over && !through && crossesTwice(circle, tool.Regions[0].Outer)
}

// crossesTwice reports whether a loop of whole lines crosses circle in exactly two
// points, each from one side to the other. Every corner must lie off the circle.
// The disk is convex, so a line from inside to outside crosses its rim once, a
// line inside never meets it, and a line between two outer corners must stay
// clear. Both the part of the disk inside the loop and the part outside it are then
// one region each. The test is exact, and it only turns pairs away: the regions
// themselves come from sketch.
func crossesTwice(circle momentinput.CircleSeg, loop momentinput.LoopRecord) bool {
	cu, cv := proofarith.FloatRat(circle.Center.U), proofarith.FloatRat(circle.Center.V)
	r := proofarith.FloatRat(circle.Radius.Base())
	if cu == nil || cv == nil || r == nil {
		return false
	}
	rr := new(big.Rat).Mul(r, r)
	dot := func(a, b [2]*big.Rat) *big.Rat {
		x := new(big.Rat).Mul(a[0], b[0])
		return x.Add(x, new(big.Rat).Mul(a[1], b[1]))
	}
	corners := make([][2]*big.Rat, len(loop.Segments)) // from the centre
	outside := make([]bool, len(corners))
	for i, segment := range loop.Segments {
		line, ok := segment.(momentinput.LineSeg)
		if !ok || !wholeAnalytic(line) {
			return false
		}
		at := line.Start
		if line.TStart > line.TEnd {
			at = line.End
		}
		u, v := proofarith.FloatRat(at.U), proofarith.FloatRat(at.V)
		if u == nil || v == nil {
			return false
		}
		corners[i] = [2]*big.Rat{u.Sub(u, cu), v.Sub(v, cv)}
		side := dot(corners[i], corners[i]).Cmp(rr)
		if side == 0 {
			return false
		}
		outside[i] = side > 0
	}
	crossings := 0
	for i, a := range corners {
		next := (i + 1) % len(corners)
		b := corners[next]
		if outside[i] != outside[next] {
			crossings++
			continue
		}
		if !outside[i] {
			continue
		}
		// The nearest point of the line to the centre is an end, or the foot at
		// a + t·d with 0 < t < 1, whose distance squared is |a|² − (a·d)²/|d|².
		d := [2]*big.Rat{new(big.Rat).Sub(b[0], a[0]), new(big.Rat).Sub(b[1], a[1])}
		along, dd := dot(a, d), dot(d, d)
		if along.Sign() >= 0 || new(big.Rat).Neg(along).Cmp(dd) >= 0 {
			continue
		}
		gap := new(big.Rat).Sub(dot(a, a), rr)
		if gap.Mul(gap, dd).Cmp(along.Mul(along, along)) <= 0 {
			return false
		}
	}
	return crossings == 2
}

// joinRoundWall marks every round wall of payload as one face's part. The tool
// is all lines, so each of them lies on the target's one circle. ok is false for
// a payload that is no BRep.
func joinRoundWall(payload topo.Payload) (topo.Payload, bool) {
	bp, ok := payload.(breprecord.Payload)
	if !ok {
		return nil, false
	}
	bp.Faces = slices.Clone(bp.Faces)
	for i, f := range bp.Faces {
		switch f.Wall.(type) {
		case sectionrecord.ArcSeg, sectionrecord.CircleSeg:
			bp.Faces[i].Joined = 1
		}
	}
	return bp, true
}
