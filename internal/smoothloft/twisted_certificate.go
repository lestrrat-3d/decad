package smoothloft

import "math/big"

// twistCertificates are the exact certificates of a station table (§13.3,
// §13.4): the mesh distance bound, the swept volume, the area slack and the
// largest control point radius.
type twistCertificates struct {
	meshBound, volume, area, radius *big.Rat
}

// twistCertificatesOf sums every patch's terms. Each patch's terms are
// integers over its bounds' common denominator, so no GCD reduces them one at
// a time. rho, the largest station rounding, enters every term and has a wide
// denominator, so volume and area are summed as coefficients of its powers and
// it is applied once, after the sums. The results are exact.
func twistCertificatesOf(bounds [][]twistBounds, nu, nt []int, zs []*big.Rat, rho *big.Rat) twistCertificates {
	steps := make([]*big.Rat, len(zs)-1)
	for i := range steps {
		steps[i] = sub(zs[i+1], zs[i])
	}
	var volume [4]twistSum
	var area [3]twistSum
	var dist, distOver, radius, station twistTerm
	for k := range bounds {
		u := int64(nu[k])
		for i, b := range bounds[k] {
			t := int64(nt[i])
			d, buN, btN, muuN, mttN, mutN := b.overCommon()
			// across is bt + step over d·sd, sd the level step's denominator.
			sd := new(big.Int).Set(steps[i].Denom())
			across := new(big.Int).Mul(btN, sd)
			across.Add(across, new(big.Int).Mul(steps[i].Num(), d))
			// Over n·d with n = 24·u²·t², the interpolation terms muu/(8u²) and
			// mtt/(8t²) are 3t²·muu and 3u²·mtt, and the twist term mut/(4ut)
			// is 6ut·mut.
			n := 24 * u * u * t * t
			uu, tt, ut := scaled(muuN, t*t), scaled(mttN, u*u), scaled(mutN, u*t)
			linear := new(big.Int).Add(uu, tt)
			linear.Mul(linear, big.NewInt(3))
			distOver.num.Add(linear, scaled(ut, 6))
			distOver.den.Mul(d, big.NewInt(n))
			dist.keepMax(&distOver)
			station.num.Set(b.radius.Num())
			station.den.Set(b.radius.Denom())
			radius.keepMax(&station)
			// The sweep integrates the pointwise distance, whose mean over
			// a cell is 2/3 of the sup for a linear-interpolation term and
			// 1/3 of it for the twist term (§13.4): mean is over n·d.
			mean := new(big.Int).Add(uu, tt)
			mean.Add(mean, ut)
			mean.Lsh(mean, 1)
			// A cell's speeds are bu + 2·rho·u and across + 2·rho·t. speed
			// is over d²·sd and cross over d·sd.
			speed := new(big.Int).Mul(buN, across)
			cross := scaled(new(big.Int).Mul(buN, sd), 2*t)
			cross.Add(cross, scaled(across, 2*u))
			square := big.NewInt(4 * u * t)
			dsd := new(big.Int).Mul(d, sd)
			d2sd := new(big.Int).Mul(dsd, d)
			volume[0].add(new(big.Int).Mul(mean, speed), scaled(new(big.Int).Mul(d2sd, d), n))
			c1 := new(big.Int).Mul(mean, cross)
			volume[1].add(c1.Add(c1, scaled(speed, n)), scaled(d2sd, n))
			c2 := new(big.Int).Mul(mean, new(big.Int).Mul(square, sd))
			volume[2].add(c2.Add(c2, scaled(cross, n)), scaled(dsd, n))
			volume[3].add(square, big.NewInt(1))
			// Mean derivative deviation over a cell: 1/3 of the sup along
			// the edge being averaged, 1/2 across it (§13.4). Each also
			// carries the rounding, 2·rho·u and 2·rho·t. devU and devT are
			// over m·d with m = 6·u·t.
			m := 6 * u * t
			devU := scaled(muuN, 2*t)
			devU.Add(devU, scaled(mutN, 3*u))
			devT := scaled(mutN, 3*t)
			devT.Add(devT, scaled(mttN, 2*u))
			a0 := new(big.Int).Mul(devU, across)
			a0.Add(a0, new(big.Int).Mul(new(big.Int).Mul(buN, devT), sd))
			area[0].add(a0, scaled(d2sd, m))
			a1 := new(big.Int).Mul(devT, sd)
			a1.Add(a1, scaled(across, m))
			a1 = scaled(a1, 2*u)
			a1.Add(a1, scaled(new(big.Int).Mul(buN, sd), 2*t*m))
			area[1].add(a1, scaled(dsd, m))
			area[2].add(square, big.NewInt(1))
		}
		// Each cap differs from its ring polygon by the area swept between
		// the true ring and the polygon: the sagitta muu/(8u²) + rho times
		// the ring speed bu + 2·rho·u.
		for _, i := range [...]int{0, len(bounds[k]) - 1} {
			d, buN, _, muuN, _, _ := bounds[k][i].overCommon()
			area[0].add(new(big.Int).Mul(muuN, buN), scaled(new(big.Int).Mul(d, d), 8*u*u))
			a1 := scaled(muuN, 2*u)
			area[1].add(a1.Add(a1, scaled(buN, 8*u*u)), scaled(d, 8*u*u))
			area[2].add(big.NewInt(2*u), big.NewInt(1))
		}
	}
	return twistCertificates{meshBound: add(dist.rat(), rho), volume: twistPolynomial(volume[:], rho),
		area: twistPolynomial(area[:], rho), radius: radius.rat()}
}

func scaled(x *big.Int, factor int64) *big.Int { return new(big.Int).Mul(x, big.NewInt(factor)) }

// overCommon gives the derivative bounds as numerators over d, the least
// common multiple of their denominators.
func (b twistBounds) overCommon() (d, bu, bt, muu, mtt, mut *big.Int) {
	values := [...]*big.Rat{b.bu, b.bt, b.muu, b.mtt, b.mut}
	d = new(big.Int).Set(values[0].Denom())
	var r, g big.Int
	for _, v := range values[1:] {
		if r.Rem(d, v.Denom()); r.Sign() == 0 {
			continue
		}
		g.GCD(nil, nil, d, v.Denom())
		d.Mul(d, r.Quo(v.Denom(), &g))
	}
	var out [5]*big.Int
	for i, v := range values {
		out[i] = new(big.Int).Quo(d, v.Denom())
		out[i].Mul(out[i], v.Num())
	}
	return d, out[0], out[1], out[2], out[3], out[4]
}

// twistPolynomial is Σ terms[k]·x^k.
func twistPolynomial(terms []twistSum, x *big.Rat) *big.Rat {
	out := new(big.Rat)
	for k := len(terms) - 1; k >= 0; k-- {
		out = add(mul(out, x), terms[k].rat())
	}
	return out
}

// twistTerm is a fraction with a positive denominator, not reduced. Its zero
// value holds zero.
type twistTerm struct{ num, den big.Int }

// keepMax keeps the larger of the term and x, comparing by cross
// multiplication.
func (s *twistTerm) keepMax(x *twistTerm) {
	if s.den.Sign() != 0 {
		var l, r big.Int
		if l.Mul(&x.num, &s.den).Cmp(r.Mul(&s.num, &x.den)) <= 0 {
			return
		}
	}
	s.num.Set(&x.num)
	s.den.Set(&x.den)
}

func (s *twistTerm) rat() *big.Rat {
	if s.den.Sign() == 0 {
		return new(big.Rat)
	}
	return new(big.Rat).SetFrac(&s.num, &s.den)
}

// twistSum adds fractions over one common denominator, so terms whose
// denominators divide it take no GCD. Its zero value holds zero.
type twistSum struct {
	twistTerm
	q, r, tmp big.Int
}

// add adds num/den, den positive.
func (s *twistSum) add(num, den *big.Int) {
	if s.den.Sign() == 0 {
		s.num.Set(num)
		s.den.Set(den)
		return
	}
	if s.q.QuoRem(&s.den, den, &s.r); s.r.Sign() == 0 {
		s.num.Add(&s.num, s.tmp.Mul(num, &s.q))
		return
	}
	// Widen the denominator to the least common multiple of the two.
	s.r.GCD(nil, nil, &s.den, den)
	s.tmp.Quo(den, &s.r)
	s.q.Quo(&s.den, &s.r)
	s.num.Mul(&s.num, &s.tmp)
	s.den.Mul(&s.den, &s.tmp)
	s.num.Add(&s.num, s.tmp.Mul(num, &s.q))
}
