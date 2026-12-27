package verifyrun

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/boolchain"
	"github.com/lestrrat-3d/decad/internal/boundaryaudit"
	"github.com/lestrrat-3d/decad/internal/clearance/pairkernel"
	"github.com/lestrrat-3d/decad/internal/contactbox"
	"github.com/lestrrat-3d/decad/internal/contactround"
	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/pair"
	"github.com/lestrrat-3d/decad/internal/pair/box"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/revolveplan"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
)

func roundCutGap(stock, tool, other *topo.Body) (pairkernel.Result, bool) {
	if gap, ok := rimGap(stock, tool, other); ok {
		return gap, true
	}
	return ballSeatGap(stock, tool, other)
}

// ballSeatGap reads a concentric ball against the exact cut of a box by a
// larger ball. A cardinal point of the tool strictly inside the stock proves
// the spherical boundary that realizes the lower bound.
func ballSeatGap(stock, tool, other *topo.Body) (pairkernel.Result, bool) {
	seat, ok := gapBall(tool)
	if !ok {
		return pairkernel.Result{}, false
	}
	ball, ok := gapBall(other)
	if !ok || !proof.DvEqual(seat.Center, ball.Center) {
		return pairkernel.Result{}, false
	}
	gap := proof.DySubScalar(seat.Radius, ball.Radius)
	if gap.Sign() < 0 {
		return pairkernel.Result{}, false
	}
	host, ok := contactbox.SourceBoxAtPose(stock, r3.Identity())
	if !ok || !seatPointInside(seat, host) {
		return pairkernel.Result{}, false
	}
	if gap.Sign() == 0 {
		return pairkernel.Result{Verdict: boundaryaudit.PairTouching, Exact: true}, true
	}
	lo, hi := proof.DyFloatDown(gap), proof.DyFloatUp(gap)
	if lo <= 0 || proofbound.IsNonFinite(hi) {
		return pairkernel.Result{}, false
	}
	return pairkernel.Result{Verdict: boundaryaudit.PairDisjoint, Lo: lo, Hi: hi, Exact: lo == hi}, true
}

func seatPointInside(seat contactround.SphereProof, host contactbox.SourceBox) bool {
	for axis := range 3 {
		for _, step := range [2]proof.Dyadic{seat.Radius, proof.DyNeg(seat.Radius)} {
			point := seat.Center
			point[axis] = proof.DyAdd(point[axis], step)
			inside := true
			for i := range 3 {
				inside = inside && proof.DyCmp(point[i], host.Lo[i]) > 0 && proof.DyCmp(point[i], host.Hi[i]) < 0
			}
			if inside {
				return true
			}
		}
	}
	return false
}

// joinedBallPairGap reads the union only after the carrier kernel has had its
// chance. The occupied union is as close as its closer constituent.
func joinedBallPairGap(ctx context.Context, history boolchain.Source, a, b *topo.Body) (pairkernel.Result, bool, error) {
	source, ok := history.(boolchain.RecordedSource)
	if !ok {
		return pairkernel.Result{}, false, nil
	}
	for _, order := range [2][2]*topo.Body{{a, b}, {b, a}} {
		target := order[1]
		placed, ok := contactbox.SourceBoxAtPose(target, r3.Identity())
		if !ok {
			continue
		}
		kind, operands, ok, err := boolchain.RecordedOperands(proofbound.NewWorkBudget(ctx), source, order[0])
		if err != nil {
			return pairkernel.Result{}, false, err
		}
		if !ok || kind != meshbool.OpUnion || len(operands) != 2 {
			continue
		}
		if result, ok := boxBallUnionGap(operands[0], operands[1], placed.AxisBox()); ok {
			return withProvenanceGapDiameter(ctx, result, a, b)
		}
	}
	return pairkernel.Result{}, false, nil
}

func boxBallUnionGap(a, b *topo.Body, target box.AxisBox) (pairkernel.Result, bool) {
	ball, ok := gapBall(b)
	if !ok {
		ball, ok = gapBall(a)
		a = b
	}
	if !ok {
		return pairkernel.Result{}, false
	}
	host, ok := contactbox.SourceBoxAtPose(a, r3.Identity())
	if !ok {
		return pairkernel.Result{}, false
	}

	boxRead := box.ClassifyAxisBoxes(host.AxisBox(), target, box.AxisBoxRequest{})
	ballRead := box.ClassifyAxisSphere(box.AxisSphere{Center: ball.Center, Radius: ball.Radius}, target, 0)
	if boxRead.Gap == nil || ballRead.Gap == nil {
		return pairkernel.Result{}, false
	}
	if boxRead.Relation == pair.Touching || ballRead.Relation == pair.Touching {
		return pairkernel.Result{Verdict: boundaryaudit.PairTouching, Exact: true}, true
	}

	awayBox, okBox := pairkernel.DisjointResult(boxRead.Gap, proof.DyZero().Rat(), 0)
	awayBall, okBall := pairkernel.DisjointResult(ballRead.Gap, proof.DyZero().Rat(), 0)
	if !okBox || !okBall {
		return pairkernel.Result{}, false
	}
	lo, hi := min(awayBox.Lo, awayBall.Lo), min(awayBox.Hi, awayBall.Hi)
	return pairkernel.Result{Verdict: boundaryaudit.PairDisjoint, Lo: lo, Hi: hi, Exact: lo == hi}, true
}

// gapBall reads the whole source ball in world coordinates. A restated
// meridian with an origin residual needs that residual in its center.
func gapBall(b *topo.Body) (contactround.SphereProof, bool) {
	if p, ok := b.Payload.(revolveplan.Payload); !ok || p.OriginRest != (r3.Vec{}) {
		return contactround.SphereProof{}, false
	}
	return contactround.SphereAtPose(b, r3.Identity())
}
