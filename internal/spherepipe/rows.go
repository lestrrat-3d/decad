package spherepipe

import (
	"fmt"
	"math"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/intervaljet"
)

// arcStep is the largest angle step of a row of the strip: the sagitta of an
// arc of radius r over it is 2⁻¹⁰·r (saddlecanal's rule).
var arcStep = 2 * math.Acos(1-0x1p-10)

// maxRows and maxStations cap a chain's rows and a member's stations (D7 row 19).
const (
	maxRows     = 1024
	maxStations = 4096
)

// Rows returns the chain's rows t_0 = 0 < … < t_m = 1 for a widest section angle phiMax (saddlecanal.Rows'
// rule with φ* = phiMax).
//
// Each half of the arc, from a1 to the bisector and from the bisector to a2,
// is the normalised blend of its ends over its own half of t. The rows split
// φ*/2 into h equal angles no larger than arcStep: the normalised blend of
// two unit vectors at angle β reaches angle s·β at
// τ = sin(sβ)/(sin(sβ) + sin((1 − s)β)). Every member shares the rows.
func Rows(phiMax float64) ([]float64, error) {
	if !(phiMax > 0) || !(phiMax <= math.Pi) {
		return nil, fmt.Errorf("%w: the sphere chain's section angle %g has no row plan", decaderr.ErrUnsupported, phiMax)
	}
	half := phiMax / 2
	h := int(math.Ceil(half / arcStep))
	if h < 1 || 2*h > maxRows {
		return nil, fmt.Errorf("%w: the sphere chain needs more than %d rows", decaderr.ErrUnsupported, maxRows)
	}
	m := 2 * h
	rows := make([]float64, m+1)
	for j := 1; j < h; j++ {
		s := float64(j) / float64(h)
		a, b := math.Sin(s*half), math.Sin((1-s)*half)
		tau := a / (a + b)
		rows[j] = tau / 2
		rows[h+j] = 0.5 + tau/2
	}
	rows[h], rows[m] = 0.5, 1
	for j := 1; j <= m; j++ {
		if !(rows[j] > rows[j-1]) {
			return nil, fmt.Errorf("%w: the sphere chain's rows are not increasing", decaderr.ErrUnsupported)
		}
	}
	return rows, nil
}

// phiUpper is an upper bound of acos over the enclosure c of a cosine:
// acos falls, so its largest value is at c.Lo, plus 4 ulps for math.Acos's
// own error (D4.4). ok is false when c reaches −1 or is not ordered.
func phiUpper(c intervaljet.Interval) (float64, bool) {
	if !(c.Lo > -1) || !(c.Lo <= c.Hi) {
		return 0, false
	}
	p := intervaljet.Up(math.Acos(intervaljet.Down(c.Lo)))
	for range 4 {
		p = intervaljet.Up(p)
	}
	return p, true
}

// maxPhiPieces is the finest split of a member's parameter range PhiMax tries.
const maxPhiPieces = 4096

// PhiMax is an upper bound of φ over the member's parameter range [u0, u1].
//
// It reads a1·a2 by the natural interval extension over the whole range
// first, so that every cell Prove reads lies inside the range read and its
// enclosure inside this one (interval arithmetic is inclusion-isotone). Only
// when that enclosure fails, or reaches −1, does it split the range into 2, 4,
// … equal pieces and take the largest bound. It refuses D7 row 17
// "has no enclosure" when no split up to maxPhiPieces encloses φ.
func (m Member) PhiMax(u0, u1 intervaljet.Interval) (float64, error) {
	r := u0.Hull(u1)
	if !r.FiniteOrdered() {
		return 0, refuseHalfTurn()
	}
	for n := 1; n <= maxPhiPieces; n *= 2 {
		best, ok := 0.0, true
		for i := range n {
			lo := r.Lo + (r.Hi-r.Lo)*float64(i)/float64(n)
			hi := r.Lo + (r.Hi-r.Lo)*float64(i+1)/float64(n)
			piece := intervaljet.Interval{Lo: max(r.Lo, intervaljet.Down(lo)), Hi: min(r.Hi, intervaljet.Up(hi))}
			if i == 0 {
				piece.Lo = r.Lo
			}
			if i == n-1 {
				piece.Hi = r.Hi
			}
			c, ok1 := m.cosPhi(piece)
			p, ok2 := phiUpper(c)
			if !ok1 || !ok2 {
				ok = false
				break
			}
			best = max(best, p)
		}
		if ok {
			return min(best, math.Pi), nil
		}
	}
	return 0, fmt.Errorf("%w: the sphere chain's member %d cell at station %d has no enclosure",
		decaderr.ErrUnsupported, m.index, 0)
}

// rhoHi is an upper bound of the strip's distance from the member's axis:
// ρc + r for a ring, R_c′ + r for a canal.
func (m Member) rhoHi() float64 {
	if m.kind == CylinderWall {
		return m.rcp.Add(m.r).Hi
	}
	return m.rhoC.Add(m.r).Hi
}

// stationCount is D3's starting station count over the stations m0 < m1:
// N = max(4, ⌈Δθ/arcStep_ρ⌉) with arcStep_ρ = 2·acos(1 − τ/ρ_hi). It is a
// float so that a caller can test it against a cap before converting it.
func (m Member) stationCount(m0, m1, tau float64) float64 {
	span := 2 * (math.Atan(m1) - math.Atan(m0))
	n := 4.0
	if ratio := tau / m.rhoHi(); ratio < 2 {
		n = max(n, math.Ceil(span/(2*math.Acos(1-ratio))))
	}
	return n
}

// Stations returns the member's grid stations over [u0, u1] for tolerance tau (D4.1).
// doubling multiplies the starting station count by 2^doubling (D3). It refuses D7 rows 11 and 19.
//
// The ends are u0 and u1 themselves; the N − 1 interior stations are the floats
// u_k = mid(u0) + k·(mid(u1) − mid(u0))/N, N = max(4, ⌈Δθ/arcStep_ρ⌉)·2^doubling
// with arcStep_ρ = 2·acos(1 − τ/ρ_hi). The interior stations must lie strictly
// between the two end enclosures, else the member vanishes (D7 row 13).
func (m Member) Stations(u0, u1 intervaljet.Interval, tau float64, doubling int) ([]intervaljet.Interval, error) {
	for _, u := range []intervaljet.Interval{u0, u1} {
		if !u.FiniteOrdered() || !(u.Lo > -1) || !(u.Hi < 1) {
			return nil, refuseHalfTurn()
		}
	}
	if !(tau > 0) || math.IsInf(tau, 0) || doubling < 0 {
		return nil, fmt.Errorf("%w: the sphere chain's member %d has no station tolerance", decaderr.ErrUnsupported,
			m.index)
	}
	tooMany := fmt.Errorf("%w: the sphere chain needs more than %d stations in member %d",
		decaderr.ErrUnsupported, maxStations, m.index)
	m0, m1 := midpoint(u0), midpoint(u1)
	n := math.Ldexp(m.stationCount(m0, m1, tau), doubling)
	if !(n <= maxStations) {
		return nil, tooMany
	}
	count := int(n)
	out := make([]intervaljet.Interval, count+1)
	out[0], out[count] = u0, u1
	d := m1 - m0
	for k := 1; k < count; k++ {
		out[k] = intervaljet.Point(m0 + float64(k)*d/float64(count))
	}
	if !(out[1].Lo > u0.Hi) || !(out[count-1].Hi < u1.Lo) || !(u0.Hi < u1.Lo) {
		return nil, fmt.Errorf("%w: member %d of the sphere chain vanishes at radius %g: the ball rolls past its wall "+
			"onto a face no selected edge borders", decaderr.ErrUnsupported, m.index, m.rho)
	}
	return out, nil
}
