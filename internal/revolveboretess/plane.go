package revolveboretess

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/prismrecord"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// onHeldCap proves that every held vertex lies in the exact plane denoted
// by the mapped tool frame and the given cap level.
func onHeldCap(tool prismrecord.Payload, level float64, points []r3.Vec) bool {
	bound, _, ok := capProjectionBound(tool, level, points)
	return ok && bound == 0
}

// capProjectionBound bounds the displacement of an exact projection onto the
// denoted cap plane along its largest normal component.
func capProjectionBound(tool prismrecord.Payload, level float64, points []r3.Vec) (float64, int, bool) {
	if proofbound.IsNonFinite(level) || !proofbound.FiniteVec(tool.Frame.Origin()) ||
		!proofbound.FiniteVec(tool.Frame.U()) || !proofbound.FiniteVec(tool.Frame.V()) {
		return 0, 0, false
	}
	u, v := proofarith.DyVec(tool.Frame.U()), proofarith.DyVec(tool.Frame.V())
	n := proofarith.DvCross(u, v)
	local := proofarith.DvAdd(proofarith.DyVec(tool.Frame.Origin()), proofarith.DvScale(n, proofarith.MustDyOf(level)))
	anchor := proofarith.DvTransform(tool.Xform, local)
	translation := proofarith.DyVec(tool.Xform.Translation())
	worldU := proofarith.DvSub(proofarith.DvTransform(tool.Xform, u), translation)
	worldV := proofarith.DvSub(proofarith.DvTransform(tool.Xform, v), translation)
	normal := proofarith.DvCross(worldU, worldV)
	if proofarith.DvIsZero(normal) {
		return 0, 0, false
	}
	axis := 0
	for i := 1; i < 3; i++ {
		if proofarith.DyCmp(proofarith.DyAbs(normal[i]), proofarith.DyAbs(normal[axis])) > 0 {
			axis = i
		}
	}
	// Every gap is a residual over the one normal component, so the largest residual gives the largest gap.
	var most proofarith.Dyadic
	for _, point := range points {
		if !proofbound.FiniteVec(point) {
			return 0, 0, false
		}
		residual := proofarith.DyAbs(proofarith.DvDot(normal, proofarith.DvSub(proofarith.DyVec(point), anchor)))
		if proofarith.DyCmp(residual, most) > 0 {
			most = residual
		}
	}
	bound := proofbound.RatFloatUp(new(big.Rat).Quo(most.Rat(), proofarith.DyAbs(normal[axis]).Rat()))
	return bound, axis, !math.IsInf(bound, 0) && !math.IsNaN(bound)
}

// sweepNormal is the rounded direction of a prism's sweep in its placed frame.
func sweepNormal(p prismrecord.Payload) r3.Vec { return p.Xform.ApplyDir(p.Frame.N()) }
