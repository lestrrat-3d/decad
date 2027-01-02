package cornerfamily

import (
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/decad/internal/survey2d"
)

// Reading is every section reading a body needs, over the amounts from 0 to d:
// the area integrated (volume), the area times t (axial moment), the two section
// moments integrated, the area and section moments at d (far cap), and each
// wall's length integrated, by loop and walk.
type Reading struct {
	Area, AreaT, Mu, Mv, FarArea, FarMu, FarMv IV
	Lengths                                    [][]IV
}

// angleIntegral is ∫ t^q r^p·δ dt from 0 to d over one parabolic corner of arc
// w. W is the antiderivative of t^q r^p in t that r² divides, and δ' in s is
// (a − s·a')/r².
func angleIntegral(c *Corner, w *Walk, q, p int, d IV) (IV, error) {
	if c.Kind == Affine {
		return Q(0, 1), nil
	}
	x1, err := c.Param(d)
	if err != nil {
		return IV{}, err
	}
	sigma := Q(w.Sigma, 1)
	r := w.RadiusPoly(c.T)
	rD := w.RadiusPoly(P(Q(0, 1), Q(1, 1))).Eval(d)
	var weight Poly // W/r², in x
	var atD IV      // W at t = d
	switch {
	case q == 0 && p == 1:
		weight = P(Mul(Neg(sigma), Q(1, 2)))
		atD = Mul(weight.C[0], Square(rD))
	case q == 0 && p == 2:
		weight = r.Scale(Mul(Neg(sigma), Q(1, 3)))
		atD = Mul(Mul(Neg(sigma), Q(1, 3)), Mul(rD, Square(rD)))
	default: // q == 1, p == 2
		weight = r.Scale(Mul(w.Rad, Q(-1, 3))).Add(r.Mul(r).Scale(Q(1, 4)))
		atD = Mul(Square(rD), Add(Mul(Mul(w.Rad, Q(-1, 3)), rD), Mul(Square(rD), Q(1, 4))))
	}
	delta, err := c.Swung(d)
	if err != nil {
		return IV{}, err
	}
	// turn is (a·s' − s·a')·dx, whose quotient by r² is the angle's own step.
	var turn Poly
	if c.Kind == Parabolic {
		a := P(c.a0).Add(c.T)
		turn = a.Add(P(Q(0, 1), Q(1, 1)).Mul(a.Derivative()).Scale(Q(-1, 1)))
	} else {
		turn = c.alongS().Derivative().Scale(c.a0)
	}
	return Sub(Mul(atD, delta), weight.Mul(turn).integral(c.X0, x1, c.logarithm)), nil
}

// Read integrates the section readings from 0 to d. With farOnly it reads only
// the area and section moments at d.
func (f *Family) Read(budget *proofbound.WorkBudget, d IV, farOnly bool) (Reading, error) {
	zero := Q(0, 1)
	loops := f.Loops
	out := Reading{Area: zero, AreaT: zero, Mu: zero, Mv: zero, FarArea: zero, FarMu: zero, FarMv: zero, Lengths: make([][]IV, len(loops))}
	half := Q(1, 2)
	third := Q(1, 3)
	for li := range loops {
		cl := &loops[li]
		out.Lengths[li] = make([]IV, len(cl.Walks))
		for i := range cl.Walks {
			if err := survey2d.WallBudgetStep(budget); err != nil {
				return out, err
			}
			w := &cl.Walks[i]
			length := zero
			// end adds corner c's polynomial part, sign +1 at the walk's end
			// and −1 at its start.
			end := func(c *Corner, sign int64) error {
				x1, err := c.Param(d)
				if err != nil {
					return err
				}
				x0 := zero
				if c.Curved() {
					x0 = c.X0
				}
				k := Q(sign, 1)
				dt := c.T.Derivative()
				over := func(p Poly) IV { return Mul(k, p.Mul(dt).integral(x0, x1, c.logarithm)) }
				var area, mu, mv Poly
				if w.IsCircular() {
					wu, wv := c.U.Add(P(Neg(w.C[0]))), c.V.Add(P(Neg(w.C[1])))
					swept := wv.Scale(w.C[0]).Add(wu.Scale(Neg(w.C[1])))
					r2 := w.RadiusPoly(c.T)
					r2 = r2.Mul(r2)
					area = swept.Scale(half)
					mu = swept.Scale(w.C[0]).Add(wu.Mul(swept).Scale(half)).Add(r2.Mul(wv)).Scale(third)
					mv = swept.Scale(w.C[1]).Add(wv.Mul(swept).Scale(half)).Add(r2.Mul(wu).Scale(Q(-1, 1))).Scale(third)
				} else {
					beta := c.U.Scale(w.E[0]).Add(c.V.Scale(w.E[1]))
					h := w.OffsetPoly(c.T)
					area = h.Mul(beta).Scale(Neg(half))
					moment := func(j int) Poly {
						return h.Mul(beta.Mul(beta).Scale(Mul(w.E[j], half)).Add(h.Mul(beta).Scale(w.N[j]))).Scale(Neg(third))
					}
					mu, mv = moment(0), moment(1)
					if !farOnly {
						length = Add(length, over(beta))
					}
				}
				out.FarArea = Add(out.FarArea, Mul(k, area.Eval(x1)))
				out.FarMu = Add(out.FarMu, Mul(k, mu.Eval(x1)))
				out.FarMv = Add(out.FarMv, Mul(k, mv.Eval(x1)))
				if farOnly {
					return nil
				}
				out.Area = Add(out.Area, over(area))
				out.AreaT = Add(out.AreaT, over(area.Mul(c.T)))
				out.Mu = Add(out.Mu, over(mu))
				out.Mv = Add(out.Mv, over(mv))
				return nil
			}
			if w.From >= 0 {
				if err := end(&cl.Corners[w.To], 1); err != nil {
					return out, err
				}
				if err := end(&cl.Corners[w.From], -1); err != nil {
					return out, err
				}
			}
			if w.IsCircular() {
				rt := w.RadiusPoly(P(zero, Q(1, 1)))
				r2 := rt.Mul(rt)
				if farOnly {
					farAngle := w.Sweep0
					if w.From >= 0 {
						a, err := cl.Sweep(w, d)
						if err != nil {
							return out, err
						}
						farAngle = a
					}
					sector := Mul(Mul(r2.Eval(d), farAngle), half)
					out.FarArea = Add(out.FarArea, sector)
					out.FarMu = Add(out.FarMu, Mul(sector, w.C[0]))
					out.FarMv = Add(out.FarMv, Mul(sector, w.C[1]))
					continue
				}
				// The angle terms: the starting sweep's and each corner's.
				i1 := Mul(w.Sweep0, rt.Integral(zero, d))
				i2 := Mul(w.Sweep0, r2.Integral(zero, d))
				i3 := Mul(w.Sweep0, r2.Mul(P(zero, Q(1, 1))).Integral(zero, d))
				farAngle := w.Sweep0
				if w.From >= 0 {
					for _, e := range []struct {
						c    int
						sign int64
					}{{w.To, 1}, {w.From, -1}} {
						c := &cl.Corners[e.c]
						for _, term := range []struct {
							q, p int
							into *IV
						}{{0, 1, &i1}, {0, 2, &i2}, {1, 2, &i3}} {
							v, err := angleIntegral(c, w, term.q, term.p, d)
							if err != nil {
								return out, err
							}
							*term.into = Add(*term.into, Mul(Q(e.sign, 1), v))
						}
						swung, err := c.Swung(d)
						if err != nil {
							return out, err
						}
						farAngle = Add(farAngle, Mul(Q(e.sign, 1), swung))
					}
				}
				length = Mul(i1, Q(w.Sigma, 1))
				out.Area = Add(out.Area, Mul(i2, half))
				out.AreaT = Add(out.AreaT, Mul(i3, half))
				out.Mu = Add(out.Mu, Mul(i2, Mul(w.C[0], half)))
				out.Mv = Add(out.Mv, Mul(i2, Mul(w.C[1], half)))
				sector := Mul(Mul(r2.Eval(d), farAngle), half)
				out.FarArea = Add(out.FarArea, sector)
				out.FarMu = Add(out.FarMu, Mul(sector, w.C[0]))
				out.FarMv = Add(out.FarMv, Mul(sector, w.C[1]))
			}
			out.Lengths[li][i] = length
		}
	}
	return out, nil
}
