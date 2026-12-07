package retainedblend

import (
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
)

type rootStation struct {
	height, distance, sin, cos *big.Rat
	heldHeight, heldDistance   float64
	heldSin, heldCos           float64
}

// Rational quarter-circle stations keep the ideal mesh and sectional
// integrals on the same exact geometry. The angle step is at most 2/rootSteps.
func rootStations(radius float64) [rootSteps + 1]rootStation {
	var stations [rootSteps + 1]rootStation
	r := new(big.Rat).SetFloat64(radius)
	for i := range stations {
		n, j := int64(rootSteps), int64(i)
		denom := n*n + j*j
		sin, cos := big.NewRat(2*n*j, denom), big.NewRat(n*n-j*j, denom)
		h := proof.SubRat(new(big.Rat), big.NewRat(1, 1), cos)
		d := proof.SubRat(new(big.Rat), big.NewRat(1, 1), sin)
		proof.MulRat(h, h, r)
		proof.MulRat(d, d, r)
		s := &stations[i]
		s.height, s.distance, s.sin, s.cos = h, d, sin, cos
		s.heldHeight, _ = h.Float64()
		s.heldDistance, _ = d.Float64()
		s.heldSin, _ = sin.Float64()
		s.heldCos, _ = cos.Float64()
	}
	return stations
}

func (q *rootRewrite) rootBounds(trims [5]rootTrim, ranges [10][2]int) (float64, float64, error) {
	r := new(big.Rat).SetFloat64(q.spec.r)
	r2 := proof.MulRat(new(big.Rat), r, r)
	r3 := proof.MulRat(new(big.Rat), r2, r)
	quarter := proofbound.QuarterPiInterval()
	half := proofbound.HalfPiInterval()
	unit := proofbound.PointInterval(big.NewRat(1, 1))
	f := proofbound.IntervalScale(proofbound.IntervalSub(unit, quarter), r2)
	g := proofbound.IntervalScale(proofbound.IntervalSub(proofbound.PointInterval(big.NewRat(5, 3)), half), r3)
	fHeld, gHeld, sector := q.chordSections()

	var lengths [3]*big.Rat
	totalLength := new(big.Rat)
	for i := range lengths {
		a, b := q.verts[q.ids[i]], q.verts[q.ids[i+1]]
		axis := rootAxis(b.Sub(a))
		lengths[i] = proof.SubRat(new(big.Rat), new(big.Rat).SetFloat64(b.Dot(axis)), new(big.Rat).SetFloat64(a.Dot(axis)))
		proof.AddRat(totalLength, totalLength, lengths[i])
	}
	volume := rootVolumeError(f, g, fHeld, gHeld, sector, totalLength, half)
	// The fixed planes and unaffected facets have zero rounding motion.
	// For the changed facets, integrate the swept triangles along the
	// linear path from ideal to held vertices. At any point outside that
	// swept set their oriented boundary has an unchanged winding number.
	areaCover := proofbound.PerturbedAreaUpper(q.verts, q.out, q.round)
	volume = proofbound.AbsSumUpper(volume, proofbound.SweptVolumeAllow(q.round, areaCover))

	var deltas [10]proofbound.RatInterval
	for i, length := range lengths {
		rL := proof.MulRat(new(big.Rat), r, length)
		deltas[i] = proofbound.PointInterval(new(big.Rat).Neg(rL))
		deltas[i+5] = proofbound.IntervalScale(half, rL)
	}
	deltas[rootBase] = proofbound.IntervalNeg(proofbound.IntervalAdd(
		proofbound.PointInterval(proof.MulRat(new(big.Rat), r, totalLength)), proofbound.IntervalScale(half, r2)))
	deltas[rootCap] = proofbound.IntervalScale(f, big.NewRat(2, 1))
	corner := proofbound.IntervalScale(proofbound.IntervalMul(half, proofbound.IntervalSub(half, unit)), r2)
	deltas[8], deltas[9] = corner, corner
	var areaTerms [10]float64
	for i, span := range ranges {
		held, heldError := heldArea(q.verts, q.out[span[0]:span[1]])
		var old, oldError float64
		if i < len(trims) {
			oldFacets := make([][3]int, len(trims[i].facets))
			for j, id := range trims[i].facets {
				oldFacets[j] = q.fp.Tris[id]
			}
			old, oldError = heldArea(q.fp.Verts, oldFacets)
		}
		if math.IsInf(held, 0) || math.IsInf(old, 0) || math.IsNaN(held) || math.IsNaN(old) {
			return 0, 0, rootRefusal("cannot bound the trim area")
		}
		value := proof.SubRat(new(big.Rat), new(big.Rat).SetFloat64(held), new(big.Rat).SetFloat64(old))
		discrepancy := proofbound.IntervalSub(proofbound.PointInterval(value), deltas[i])
		areaTerms[i] = proofbound.AbsSumUpper(rootIntervalMagnitude(discrepancy), heldError, oldError)
	}
	return proofbound.AbsSumUpper(areaTerms[:]...), volume, nil
}

// chordSections integrates the offset and its square when the offset is
// linear between rows. Each sector chord and its corresponding next-row
// chord form a planar trapezoid, so triangulating it preserves those slices.
func (q *rootRewrite) chordSections() (*big.Rat, *big.Rat, *big.Rat) {
	offset, square, sector := new(big.Rat), new(big.Rat), new(big.Rat)
	for i := range rootSteps {
		a, b := q.grid[i], q.grid[i+1]
		h := proof.SubRat(new(big.Rat), b.height, a.height)
		sum := proof.AddRat(new(big.Rat), a.distance, b.distance)
		integral := proof.MulRat(new(big.Rat), h, sum)
		proof.AddRat(offset, offset, proof.QuoRat(integral, integral, big.NewRat(2, 1)))
		second := proof.MulRat(new(big.Rat), a.distance, a.distance)
		proof.AddRat(second, second, proof.MulRat(new(big.Rat), a.distance, b.distance))
		proof.AddRat(second, second, proof.MulRat(new(big.Rat), b.distance, b.distance))
		proof.MulRat(integral, h, second)
		proof.AddRat(square, square, proof.QuoRat(integral, integral, big.NewRat(3, 1)))
		cross := proof.SubRat(new(big.Rat), proof.MulRat(new(big.Rat), a.cos, b.sin), proof.MulRat(new(big.Rat), a.sin, b.cos))
		proof.AddRat(sector, sector, cross) // the two quarter sectors each contribute half the cross
	}
	return offset, square, sector
}

// Separate the azimuth deficit from the meridian excess. A signed comparison
// against the ideal fill could cancel the errors.
func rootVolumeError(f, g proofbound.RatInterval, fHeld, gHeld, sector, length *big.Rat,
	fullSector proofbound.RatInterval) float64 {
	missing := proofbound.IntervalSub(fullSector, proofbound.PointInterval(sector))
	azimuth := proofbound.IntervalMul(missing, g)
	strips := proofbound.IntervalScale(proofbound.IntervalSub(proofbound.PointInterval(fHeld), f), length)
	corners := proofbound.IntervalScale(proofbound.IntervalSub(proofbound.PointInterval(gHeld), g), sector)
	return proofbound.AbsSumUpper(rootIntervalMagnitude(azimuth), rootIntervalMagnitude(strips), rootIntervalMagnitude(corners))
}

func rootIntervalMagnitude(s proofbound.RatInterval) float64 {
	q := proofbound.IntervalAbsUpper(s)
	return proof.FracFloatUp(q.Num(), q.Denom())
}
