package spine

import (
	"math"
	"slices"

	"github.com/lestrrat-3d/decad/internal/clearance"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// ParallelSegmentCircleCrits is the closed form of LineCircleBracketCrits for
// the segment a b, of unit direction u, in a plane exactly parallel to the
// circle's. With h the height between the planes and delta the in-plane signed
// distance from the centre to the line, the squared distance from the circle
// point at θ is h² + (delta + R·cos(θ−phi))². Its critical azimuths are phi,
// phi+π and, where the line crosses the circle, the two crossing ones.
//
// The values at phi and phi+π are returned. A crossing azimuth's foot is a line
// point at in-plane distance R from the centre, so it is left out only where the
// whole segment stays farther than a margin from that radius, and the trim
// would discard it.
//
// ok is false, and the caller takes LineCircleBracketCrits, unless refU and
// refV are exactly orthonormal, b−a lies exactly in their plane, and the segment
// stays that far from the radius.
func (e *Engine) ParallelSegmentCircleCrits(cp CircleParam, center, refU, refV, a, b, u r3.Vec) ([]clearance.SpineCrit, bool) {
	if e.Context.Err() != nil || !proofbound.AllFinite([]r3.Vec{center, refU, refV, a, b, u}) {
		return nil, false
	}
	du, dv := proofarith.DyVec(refU), proofarith.DyVec(refV)
	one, zero := proofarith.DyOfFinite(1), proofarith.DyZero()
	along := proofarith.DvSub(proofarith.DyVec(b), proofarith.DyVec(a))
	if proofarith.DyCmp(proofarith.DvDot(du, du), one) != 0 || proofarith.DyCmp(proofarith.DvDot(dv, dv), one) != 0 ||
		proofarith.DyCmp(proofarith.DvDot(du, dv), zero) != 0 ||
		proofarith.DyCmp(proofarith.DvDot(along, proofarith.DvCross(du, dv)), zero) != 0 {
		return nil, false
	}
	// The segment in the circle's plane, from the centre.
	ra, rb := a.Sub(center), b.Sub(center)
	ax, ay := ra.Dot(refU), ra.Dot(refV)
	bx, by := rb.Dot(refU), rb.Dot(refV)
	dx, dy := bx-ax, by-ay
	square, toCentre := dx*dx+dy*dy, -(ax*dx + ay*dy)
	t := math.Max(0, math.Min(1, toCentre/square))
	nearest := math.Hypot(ax+t*dx, ay+t*dy)
	farthest := math.Max(math.Hypot(ax, ay), math.Hypot(bx, by))
	margin := e.Tolerance + 1000*e.Slack + clearance.EnvelopeCharge([]r3.Vec{center, a, b}, cp.R)
	// An overflowed step can read as a clear segment, so it takes the root search.
	if slices.ContainsFunc([]float64{square, toCentre, nearest, farthest, margin}, proofbound.IsNonFinite) ||
		!(nearest-cp.R > margin || cp.R-farthest > margin) {
		return nil, false
	}
	g := lineCircleDist(cp, [3]float64{a.X, a.Y, a.Z}, [3]float64{u.X, u.Y, u.Z})
	phi := math.Atan2(u.Dot(refU), -u.Dot(refV))
	var crits []clearance.SpineCrit
	for _, th := range []float64{phi, phi + math.Pi} {
		v := g(th)
		if proofbound.IsNonFinite(v) {
			return nil, false
		}
		sin, cos := math.Sincos(th)
		q := center.Add(refU.Scale(cp.R * cos)).Add(refV.Scale(cp.R * sin))
		crits = append(crits, clearance.SpineCrit{Lo: v - e.Slack, Hi: v + e.Slack, Fa: clearance.LinePoint(a, u, q), Fb: q})
	}
	return crits, true
}
