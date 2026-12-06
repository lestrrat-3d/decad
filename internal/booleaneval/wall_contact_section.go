package booleaneval

import (
	"math/big"

	"github.com/lestrrat-3d/decad/internal/momentinput"
	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/sectionrecord"
	"github.com/lestrrat-3d/units"
)

// supportedSection proves that the section meets its supporting line in
// whole recorded lines only. An arc can end at a support line's endpoint.
func supportedSection(profile momentinput.Profile, support wallSupport, budget *proofbound.WorkBudget,
	allowTangentPins bool,
) ([]int, error) {
	points := make(map[sectionrecord.Point2]struct{})
	var walls []int
	segs := profile.Outer.Segments
	for i, seg := range segs {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		line, ok := seg.(sectionrecord.LineSeg)
		if !ok {
			continue
		}
		a, b, whole := wholeLineEnds(line)
		p, q := support.at(a), support.at(b)
		if !whole || a == b || p == nil || q == nil || p.Sign() < 0 || q.Sign() < 0 {
			return nil, nil
		}
		if next, ok := segs[(i+1)%len(segs)].(sectionrecord.LineSeg); ok {
			start, _, whole := wholeLineEnds(next)
			if !whole || b != start {
				return nil, nil
			}
		}
		if p.Sign() == 0 && q.Sign() == 0 {
			walls = append(walls, i)
			points[a], points[b] = struct{}{}, struct{}{}
		}
	}
	if len(walls) == 0 {
		return nil, nil
	}
	for i, seg := range segs {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		var end sectionrecord.Point2
		switch s := seg.(type) {
		case sectionrecord.LineSeg:
			if !support.supportedEndpoint(s.Start, points) || !support.supportedEndpoint(s.End, points) {
				return nil, nil
			}
			_, end, _ = wholeLineEnds(s)
		case sectionrecord.ArcSeg:
			if !wholeRange(s.TStart, s.TEnd) || !support.supportedArc(s, points, allowTangentPins) {
				return nil, nil
			}
			end = s.End
			if s.TEnd == 0 {
				end = s.Start
			}
		default:
			return nil, nil
		}
		if _, on := points[end]; on && onDifferentWallEnd(end, segs[(i+1)%len(segs)], points) {
			return nil, nil
		}
	}
	for _, hole := range profile.Holes {
		if err := budget.Step(); err != nil {
			return nil, err
		}
		if len(hole.Segments) != 1 {
			return nil, nil
		}
		c, ok := hole.Segments[0].(sectionrecord.CircleSeg)
		if !ok || !wholeRange(c.TStart, c.TEnd) || c.Radius != units.Millimeters(c.Radius.Base()) {
			return nil, nil
		}
		d, r := support.at(c.Center), proof.FloatRat(c.Radius.Base())
		if d == nil || r == nil || d.Sign() <= 0 ||
			proof.CmpRat(proofbound.RatMul(d, d), proofbound.RatMul(r, r, support.normSquared())) <= 0 {
			return nil, nil
		}
	}
	return walls, nil
}

// onDifferentWallEnd detects a closing chord lying in the support line.
func onDifferentWallEnd(end sectionrecord.Point2, next sectionrecord.CurveSegment,
	points map[sectionrecord.Point2]struct{},
) bool {
	var start sectionrecord.Point2
	switch s := next.(type) {
	case sectionrecord.LineSeg:
		start, _, _ = wholeLineEnds(s)
	case sectionrecord.ArcSeg:
		start = s.Start
		if s.TStart == 1 {
			start = s.End
		}
	default:
		return false
	}
	_, on := points[start]
	return on && end != start
}

func (s wallSupport) normSquared() *big.Rat {
	return proofbound.RatAdd(proofbound.RatMul(s.u, s.u), proofbound.RatMul(s.v, s.v))
}

func (s wallSupport) supportedEndpoint(p sectionrecord.Point2, ends map[sectionrecord.Point2]struct{}) bool {
	d := s.at(p)
	_, joined := ends[p]
	return d != nil && (d.Sign() > 0 || d.Sign() == 0 && joined)
}

func (s wallSupport) supportedArc(arc sectionrecord.ArcSeg, ends map[sectionrecord.Point2]struct{},
	allowTangentPins bool,
) bool {
	if s.clearsArc(arc) {
		return true
	}
	if !s.supportedEndpoint(arc.Start, ends) || !s.supportedEndpoint(arc.End, ends) {
		return false
	}
	a, b := wallRadial(arc.Center, arc.Start), wallRadial(arc.Center, arc.End)
	if a[0] == nil || b[0] == nil {
		return false
	}
	r2a, r2b := wallDot(a, a), wallDot(b, b)
	if r2a.Sign() == 0 || r2b.Sign() == 0 {
		return false
	}
	minimum := [2]*big.Rat{new(big.Rat).Neg(s.u), new(big.Rat).Neg(s.v)}
	if proof.CmpRat(r2a, r2b) == 0 {
		// The endpoints were checked separately. The minimizing direction
		// must miss the arc's interior.
		return !insideArcSpan(a, b, minimum)
	}
	if !allowTangentPins {
		return false
	}
	// Both radii must fit in the support half-plane. At equality, a
	// contact can occur only at a pinned endpoint that joins the wall.
	d := s.at(arc.Center)
	if d == nil || d.Sign() <= 0 || insideArcSpan(a, b, minimum) {
		return false
	}
	d2, norm2 := proofbound.RatMul(d, d), s.normSquared()
	for i, ray := range [2][2]*big.Rat{a, b} {
		r2 := [2]*big.Rat{r2a, r2b}[i]
		if proof.CmpRat(d2, proofbound.RatMul(r2, norm2)) < 0 {
			return false
		}
		if wallCross(ray, minimum) == 0 && wallDot(ray, minimum).Sign() > 0 {
			p := [2]sectionrecord.Point2{arc.Start, arc.End}[i]
			if _, joined := ends[p]; !joined {
				return false
			}
		}
	}
	return true
}

func wallRadial(origin, p sectionrecord.Point2) [2]*big.Rat {
	x, y := proof.FloatRat(p.U), proof.FloatRat(p.V)
	u, v := proof.FloatRat(origin.U), proof.FloatRat(origin.V)
	if x == nil || y == nil || u == nil || v == nil {
		return [2]*big.Rat{}
	}
	return [2]*big.Rat{proof.SubRat(x, x, u), proof.SubRat(y, y, v)}
}

func wallDot(a, b [2]*big.Rat) *big.Rat {
	return proofbound.RatAdd(proofbound.RatMul(a[0], b[0]), proofbound.RatMul(a[1], b[1]))
}

func wallCross(a, b [2]*big.Rat) int {
	return proof.CmpRat(proofbound.RatMul(a[0], b[1]), proofbound.RatMul(a[1], b[0]))
}

// insideArcSpan tests a ray against the open CCW arc from a to b.
// The sign of a×b distinguishes sweeps short of and past a half turn.
func insideArcSpan(a, b, ray [2]*big.Rat) bool {
	ab, ar, rb := wallCross(a, b), wallCross(a, ray), wallCross(ray, b)
	if ab == 0 && wallDot(a, b).Sign() > 0 {
		return true // Coincident rays cannot certify a short span.
	}
	if ar == 0 && wallDot(a, ray).Sign() > 0 || rb == 0 && wallDot(ray, b).Sign() > 0 {
		return false
	}
	if ab < 0 {
		return ar > 0 || rb > 0
	}
	return ar > 0 && rb > 0
}
