package spine

import (
	"math"

	"github.com/lestrrat-3d/decad/internal/clearance"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// parallelOrthoLimit is how far a float frame may be from orthonormal and
// still be read in closed form. A frame further off takes the root search.
const parallelOrthoLimit = 1e-12

// ParallelLineCircleCrits is the closed form of LineCircleBracketCrits for a
// line whose direction lies exactly in the circle's plane. With h the height of
// the line over that plane and delta the signed distance from the circle's
// centre to the line within it, the squared distance from the circle point at θ
// is h² + (delta + R·cos(θ−phi))². Its critical azimuths are phi and phi+π,
// and, where the line crosses the circle, the two with cos(θ−phi) = −delta/R.
//
// crits holds the values at phi and phi+π. cross holds the line feet of the two
// crossing azimuths, and is empty when the line misses the circle. The values at
// the crossing azimuths are not returned: the caller may use crits only when it
// rejects every foot in cross.
//
// ok is false, and the caller takes LineCircleBracketCrits, when the direction
// is not exactly in the plane, when the line is within 1000 slacks of tangent,
// when the frame is off orthonormal, or when an input or a squared distance is
// not finite.
func (e *Engine) ParallelLineCircleCrits(cp CircleParam, center, refU, refV, la, ld r3.Vec) (crits []clearance.SpineCrit, cross []r3.Vec, ok bool) {
	if e.Context.Err() != nil || !proofbound.AllFinite([]r3.Vec{center, refU, refV, la, ld}) {
		return nil, nil, false
	}
	if !(math.Abs(refU.Dot(refU)-1) <= parallelOrthoLimit && math.Abs(refV.Dot(refV)-1) <= parallelOrthoLimit &&
		math.Abs(refU.Dot(refV)) <= parallelOrthoLimit && math.Abs(ld.Dot(ld)-1) <= parallelOrthoLimit) {
		return nil, nil, false
	}
	normal := proofarith.DvCross(proofarith.DyVec(refU), proofarith.DyVec(refV))
	if proofarith.DyCmp(proofarith.DvDot(proofarith.DyVec(ld), normal), proofarith.DyZero()) != 0 {
		return nil, nil, false
	}
	m := center.Sub(la)
	mu, mv := m.Dot(refU), m.Dot(refV)
	if proofbound.IsNonFinite(m.Dot(m)+cp.R*cp.R) || proofbound.IsNonFinite(2*cp.R*mu) ||
		proofbound.IsNonFinite(2*cp.R*mv) {
		return nil, nil, false
	}
	alpha, beta := ld.Dot(refU), ld.Dot(refV)
	delta := (alpha*mv - beta*mu) / math.Hypot(alpha, beta)
	phi := math.Atan2(alpha, -beta)
	margin := 1000 * e.Slack
	// at is the circle point at th and its foot on the line.
	at := func(th float64) (r3.Vec, r3.Vec) {
		sin, cos := math.Sincos(th)
		q := center.Add(refU.Scale(cp.R * cos)).Add(refV.Scale(cp.R * sin))
		return q, clearance.LinePoint(la, ld, q)
	}
	switch {
	case margin > 0 && math.Abs(delta)-cp.R > margin:
	case margin > 0 && cp.R-math.Abs(delta) > margin:
		turn := math.Acos(-delta / cp.R)
		_, low := at(phi - turn)
		_, high := at(phi + turn)
		cross = []r3.Vec{low, high}
	default:
		return nil, nil, false
	}
	g := lineCircleDist(cp, [3]float64{la.X, la.Y, la.Z}, [3]float64{ld.X, ld.Y, ld.Z})
	for _, th := range []float64{phi, phi + math.Pi} {
		v := g(th)
		if proofbound.IsNonFinite(v) {
			return nil, nil, false
		}
		q, foot := at(th)
		crits = append(crits, clearance.SpineCrit{Lo: v - e.Slack, Hi: v + e.Slack, Fa: foot, Fb: q})
	}
	return crits, cross, true
}
