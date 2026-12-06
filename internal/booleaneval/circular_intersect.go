package booleaneval

import (
	"context"

	"github.com/lestrrat-3d/decad/internal/meshbool"
	"github.com/lestrrat-3d/decad/internal/prismrecord"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/decad/internal/topo"
	"github.com/lestrrat-3d/r3"
	"github.com/lestrrat-3d/units"
)

type circleWallMesher struct {
	OperandMesher
	trial *meshbool.CircleWallTrial
}

// retryCircularIntersect is reached only after the first mesh pass reports
// actual coplanar contact. A finer chord reduces the bound on the crossing
// of the prism walls that continue off the supported plane.
func retryCircularIntersect(ctx context.Context, a, b *topo.Body, mesher OperandMesher, scale float64,
	twins *operandTwins,
) (Evaluation, bool, error) {
	stocks := [2]wallStock{}
	for i, body := range [2]*topo.Body{a, b} {
		stock, ok := readWallStock(body)
		if !ok || stock.chamfer {
			return Evaluation{}, false, nil
		}
		stocks[i] = stock
	}
	if observe, ok := ctx.Value(wallContactObserverKey{}).(func()); ok {
		observe()
	}
	budget := proofbound.NewWorkBudget(ctx)
	trial := &meshbool.CircleWallTrial{}
	for i, stock := range stocks {
		center, radii := circularCap(stock.prism)
		if len(radii) == 0 {
			continue
		}
		other := stocks[1-i]
		for _, capSide := range capSides(stock.owner) {
			support, ok := sectionSupport(other.prism, capSide)
			if !ok {
				continue
			}
			support.u.Neg(support.u)
			support.v.Neg(support.v)
			support.d.Neg(support.d)
			indexes, err := supportedSection(other.prism.Profile, support, budget, true)
			if err != nil {
				return Evaluation{}, false, err
			}
			if len(indexes) != 1 {
				continue
			}
			walls, err := other.sides(ctx, capSide, indexes, budget)
			if err != nil {
				return Evaluation{}, false, err
			}
			if len(walls) == 1 {
				trial.Pairs = append(trial.Pairs, meshbool.CircleWallPair{
					CapOperand: i, Cap: capSide, Wall: walls[0], Center: center, Radii: radii,
				})
			}
		}
	}
	if len(trial.Pairs) == 0 {
		return Evaluation{}, false, nil
	}
	ev, err := evaluate(ctx, meshbool.OpIntersect,
		a, b, &circleWallMesher{mesher, trial}, scale/4, nil, nil, twins, nil, nil, nil, nil, 0)
	return ev, err == nil && len(trial.Accepted) != 0, ctx.Err()
}

// circularCap reads one exact disk or concentric annulus in a coordinate
// plane. The center's normal coordinate is immaterial to planar predicates.
func circularCap(p prismrecord.Payload) (r3.Vec, []float64) {
	u, v := p.Frame.U(), p.Frame.V()
	if p.Xform != r3.Identity() || !coordinateUnit(u) || !coordinateUnit(v) || u.Dot(v) != 0 || len(p.Profile.Holes) > 1 {
		return r3.Vec{}, nil
	}
	loops := []sectionrecord.LoopRecord{p.Profile.Outer}
	loops = append(loops, p.Profile.Holes...)
	var center sectionrecord.Point2
	radii := make([]float64, 0, len(loops))
	for i, loop := range loops {
		if len(loop.Segments) != 1 {
			return r3.Vec{}, nil
		}
		c, ok := loop.Segments[0].(sectionrecord.CircleSeg)
		if !ok || !wholeRange(c.TStart, c.TEnd) || c.Radius != units.Millimeters(c.Radius.Base()) ||
			i != 0 && (c.Center != center || c.Radius.Base() >= radii[0]) {
			return r3.Vec{}, nil
		}
		center = c.Center
		radii = append(radii, c.Radius.Base())
	}
	exact := proof.DvAdd(proof.DyVec(p.Frame.Origin()),
		proof.DvAdd(proof.DvScale(proof.DyVec(u), proof.DyOfFinite(center.U)),
			proof.DvScale(proof.DyVec(v), proof.DyOfFinite(center.V))))
	held := p.Frame.ToWorldUV(center.U, center.V)
	if !proofbound.FiniteVec(held) || !proof.DvEqual(exact, proof.DyVec(held)) {
		return r3.Vec{}, nil
	}
	return held, radii
}

func coordinateUnit(v r3.Vec) bool {
	switch v {
	case r3.Vec{X: 1}, r3.Vec{X: -1}, r3.Vec{Y: 1}, r3.Vec{Y: -1}, r3.Vec{Z: 1}, r3.Vec{Z: -1}:
		return true
	default:
		return false
	}
}
