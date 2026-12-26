package spherepipe

import (
	"context"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/intervaljet"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

// The pipe's area over a station range and the whole row range, integrated along each station's arc in closed form
// (agent-docs/modify-design.md §4.11, "Pipe area").
//
// At a fixed u, evalBase's normalised blends of a1, the bisector and a2 all lie in span(a1, a2), so n = F − c over r
// runs along the great-circle arc from â1 to â2, through the angle α = ∠(a1, a2) < π (checkPhi), with θ, its angle
// from â1, rising in t. With ê1 = â1, ê2 the unit of â2 − cos α·ê1, N3 = ê1 × ê2 and P = c′ + r·n_u at fixed θ, the
// area element is r·|P × n_θ| dθ du, and |P × n_θ|² = (P·N3)² + (c′·n)². So
//
//	r·|P·N3| ≤ density ≤ r·(|P·N3| + |c′·ê1| + |c′·ê2|),   P·N3 = C0 + r·(C1·cos θ + C2·sin θ),
//
// with C0 = c′·N3, C1 = ê1′·N3 and C2 = ê2′·N3 independent of θ. det[F_u, F_t, ŵ] = −r·θ_t·(P·N3), so the cell tests'
// strict Jacobian sign over every cell makes P·N3 one-signed over the strip, and
//
//	∫₀^α r·|P·N3| dθ = r·|C0·α + r·(C1·sin α + C2·(1 − cos α))| = I(u).
//
// The area over [u_a, u_b] × [0, 1] lies in [∫I, ∫I + ∫r·α·(|c′·ê1| + |c′·ê2|)].

// arcTerms are a base's arc quantities, each a value with its u-derivative in A: C0, C1, C2, cos α, sin α, c′·ê1 and
// c′·ê2.
type arcTerms struct {
	c0, c1, c2, cos, sin, d1, d2 intervaljet.Grad
}

// arcTermsOf reads b's arc quantities from its u-jets: a jet's DA is its u-derivative's value and slope.
func arcTermsOf(b pipeBase) (arcTerms, bool) {
	e1, ok1 := unitJets(b.a1)
	a2, ok2 := unitJets(b.a2)
	if !ok1 || !ok2 {
		return arcTerms{}, false
	}
	c := e1.Dot(a2)
	var perp intervaljet.JVec
	for i := range 3 {
		perp[i] = a2[i].Sub(e1[i].Mul(c))
	}
	e2, ok := unitJets(perp)
	if !ok {
		return arcTerms{}, false
	}
	var e1v, e2v, cp, e1p, e2p [3]intervaljet.Grad
	for i := range 3 {
		e1v[i], e2v[i] = e1[i].Grad(), e2[i].Grad()
		cp[i], e1p[i], e2p[i] = b.centre[i].DA(), e1[i].DA(), e2[i].DA()
	}
	n3 := intervaljet.Cross3(e1v, e2v)
	return arcTerms{
		c0: intervaljet.Dot3(cp, n3), c1: intervaljet.Dot3(e1p, n3), c2: intervaljet.Dot3(e2p, n3),
		cos: c.Grad(), sin: e2.Dot(a2).Grad(),
		d1: intervaljet.Dot3(cp, e1v), d2: intervaljet.Dot3(cp, e2v),
	}, true
}

// arcAngle encloses atan2(s, c) over the box s × c, s > 0. There atan2 falls as c rises, and rises with s where c > 0
// and falls with s where c < 0, so its least value is at c.Hi with the s end its sign picks, and its greatest at c.Lo
// likewise. Each corner is a certified rational enclosure (proofbound.Atan2Interval) of the corner's exact floats,
// rounded outward. ok is false unless both are finite and ordered and s.Lo > 0.
func arcAngle(c, s intervaljet.Interval) (intervaljet.Interval, bool) {
	if !c.FiniteOrdered() || !s.FiniteOrdered() || !(s.Lo > 0) {
		return intervaljet.Interval{}, false
	}
	loS, hiS := s.Lo, s.Hi
	if c.Hi < 0 {
		loS = s.Hi
	}
	if c.Lo < 0 {
		hiS = s.Lo
	}
	rat := func(f float64) *big.Rat { return new(big.Rat).SetFloat64(f) }
	lo := proofbound.Atan2Interval(rat(loS), rat(c.Hi), false)
	hi := proofbound.Atan2Interval(rat(hiS), rat(c.Lo), false)
	return intervaljet.Interval{Lo: proofbound.RatFloatDown(lo.Lo), Hi: proofbound.RatFloatUp(hi.Hi)}, true
}

// arcIntegrand is J = C0·α + r·(C1·sin α + C2·(1 − cos α)) with its u-derivative; I = r·|J|.
func (m Member) arcIntegrand(q arcTerms, alpha intervaljet.Grad) intervaljet.Grad {
	one := intervaljet.GradConst(intervaljet.Point(1))
	r := intervaljet.GradConst(m.r)
	return q.c0.Mul(alpha).Add(r.Mul(q.c1.Mul(q.sin).Add(q.c2.Mul(one.Sub(q.cos)))))
}

// arcArea encloses the pipe area over [sb.lo, sb.hi] × [0, 1]: ∫I by cellArea in u alone, from I's value at the
// float midpoint and its slope over the range, and the upper end plus the width times r·α·(|c′·ê1| + |c′·ê2|), each
// of c′·ê1 and c′·ê2 read as its midpoint value plus its slope times the offset. ok is false when a unit vector, the
// angle or J's sign is not decided.
func (m Member) arcArea(sb subBase) (float64, float64, bool) {
	if !sb.ok {
		return 0, 0, false
	}
	at, ok := m.makeBase(intervaljet.Point(sb.mid))
	if !ok {
		return 0, 0, false
	}
	qm, ok1 := arcTermsOf(at)
	qc, ok2 := arcTermsOf(sb.cell)
	if !ok1 || !ok2 {
		return 0, 0, false
	}
	am, ok := arcAngle(qm.cos.V, qm.sin.V)
	if !ok {
		return 0, 0, false
	}
	// α′ = (cos α·(sin α)′ − sin α·(cos α)′)/(cos²α + sin²α) over the range.
	c, s := qc.cos, qc.sin
	slope, ok := c.V.Mul(s.A).Sub(s.V.Mul(c.A)).Div(c.V.Mul(c.V).Add(s.V.Mul(s.V)))
	if !ok {
		return 0, 0, false
	}
	dU := intervaljet.Interval{Lo: intervaljet.Down(sb.lo - sb.mid), Hi: intervaljet.Up(sb.hi - sb.mid)}
	alpha := am.Add(slope.Mul(dU))
	jm := m.arcIntegrand(qm, intervaljet.Grad{V: am})
	jc := m.arcIntegrand(qc, intervaljet.Grad{V: alpha, A: slope, B: intervaljet.Point(0)})
	switch {
	case jc.V.Lo > 0:
	case jc.V.Hi < 0:
		zero := intervaljet.GradConst(intervaljet.Point(0))
		jm, jc = zero.Sub(jm), zero.Sub(jc)
	default:
		return 0, 0, false
	}
	mid := intervaljet.Grad{V: jm.V.Mul(m.r)}
	cell := intervaljet.Grad{V: jc.V.Mul(m.r), A: jc.A.Mul(m.r), B: intervaljet.Point(0)}
	lo, hi := cellArea(mid, cell, sb.lo, sb.hi, sb.mid, 0, 1, 0.5)
	off := intervaljet.Up(qm.d1.V.Add(qc.d1.A.Mul(dU)).Abs() + qm.d2.V.Add(qc.d2.A.Mul(dU)).Abs())
	e := intervaljet.Up(intervaljet.Up(m.r.Hi*alpha.Hi) * off)
	hi = intervaljet.Up(hi + intervaljet.Up(e*intervaljet.Up(sb.hi-sb.lo)))
	return lo, hi, true
}

// arcRange is arcArea summed over a station range's sub-bases.
func (m Member) arcRange(sbs []subBase) (float64, float64, bool) {
	lo, hi := 0.0, 0.0
	for _, sb := range sbs {
		l, h, ok := m.arcArea(sb)
		if !ok {
			return 0, 0, false
		}
		lo, hi = intervaljet.Down(lo+l), intervaljet.Up(hi+h)
	}
	return lo, hi, true
}

// ArcAreaCheck is one station cell's area read both ways: Arc from the closed form over every row, Rows from
// areaOn's row-by-row enclosure, which the closed form replaces. RowsOK is false when the row reading refuses.
type ArcAreaCheck struct {
	Member, Station int
	ArcLo, ArcHi    float64
	RowsLo, RowsHi  float64
	RowsOK          bool
}

type arcAreaObserverKey struct{}

type arcAreaObserver struct {
	members func(int) bool
	observe func(ArcAreaCheck)
}

// ObserveArcAreas returns ctx carrying observe: every station cell whose area the closed form reads under a proof
// run with that context also reads its row-by-row enclosure and reports both to observe. members selects the members
// to read, by index; nil selects all. observe may be called from several goroutines at once. It exists so a test can
// require the closed form inside the row-by-row enclosure on its fixtures, alongside other tests; it never changes a
// proof.
func ObserveArcAreas(ctx context.Context, members func(int) bool, observe func(ArcAreaCheck)) context.Context {
	return context.WithValue(ctx, arcAreaObserverKey{}, arcAreaObserver{members: members, observe: observe})
}

// arcAreaObserverOf is ctx's ObserveArcAreas observer for the member of the given index, or nil.
func arcAreaObserverOf(ctx context.Context, member int) func(ArcAreaCheck) {
	o, _ := ctx.Value(arcAreaObserverKey{}).(arcAreaObserver)
	if o.members != nil && !o.members(member) {
		return nil
	}
	return o.observe
}
