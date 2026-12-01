package stepbrep

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// distance encloses |a − b|.
func distance(a, b ivec) (proofbound.RatInterval, error) {
	d := a.sub(b)
	squared := proofbound.IntervalAdd(proofbound.IntervalAdd(proofbound.IntervalSquare(d[0]), proofbound.IntervalSquare(d[1])),
		proofbound.IntervalSquare(d[2]))
	root, ok := proofbound.IntervalSqrt(squared)
	if !ok {
		return proofbound.RatInterval{}, fmt.Errorf("%w: a distance has no finite enclosure", decaderr.ErrUnsupported)
	}
	return root, nil
}

// edgeLength encloses an EDGE_CURVE's length in file units: |q − p| for a LINE (D1), and |p − c(p)| + r·|Δ| + |e − q|
// for a CIRCLE (D2).
func (g *measureGeometry) edgeLength(edge int) (proofbound.RatInterval, error) {
	if !g.isCircle(edge) {
		p, q, err := g.lineEnds(edge)
		if err != nil {
			return proofbound.RatInterval{}, err
		}
		d := subRat(q, p)
		return sqrtInterval(dotRat(d, d))
	}
	a, err := g.arc(edge)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	lead, err := distance(pointVec(a.p), a.start)
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	tail, err := distance(a.end, pointVec(a.q))
	if err != nil {
		return proofbound.RatInterval{}, err
	}
	along := proofbound.IntervalScale(intervalAbs(a.sweep), a.circle.r)
	return proofbound.IntervalAdd(proofbound.IntervalAdd(lead, along), tail), nil
}
