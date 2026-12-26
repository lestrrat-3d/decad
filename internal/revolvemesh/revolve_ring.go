package revolvemesh

import (
	"fmt"
	"math"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/r3"
)

// EmitRings builds each meridian sample's placed vertices and assigns its ring
// indices. It measures construction and placement rounding separately.
func EmitRings(loops [][]RevMeridian, angular RevolveAngular, basis RevolveBasis,
	idealBasis RevolveBasis3Iv, xform r3.Transform, full bool,
	budget *proofbound.WorkBudget) ([]r3.Vec, float64, float64, error) {
	vertices, _, deltaC, deltaR, err := emitRings(loops, angular, basis, idealBasis, xform, full, false, budget)
	return vertices, deltaC, deltaR, err
}

// EmitPlacedRings is EmitRings with the unplaced vertices as its second result.
func EmitPlacedRings(loops [][]RevMeridian, angular RevolveAngular, basis RevolveBasis,
	idealBasis RevolveBasis3Iv, xform r3.Transform, full bool,
	budget *proofbound.WorkBudget) (placed, unplaced []r3.Vec, deltaC, deltaR float64, err error) {
	return emitRings(loops, angular, basis, idealBasis, xform, full, true, budget)
}

func emitRings(loops [][]RevMeridian, angular RevolveAngular, basis RevolveBasis,
	idealBasis RevolveBasis3Iv, xform r3.Transform, full, keep bool,
	budget *proofbound.WorkBudget) ([]r3.Vec, []r3.Vec, float64, float64, error) {
	var vertices, unplaced []r3.Vec
	deltaC, deltaR := 0.0, 0.0
	identityPlacement := xform == r3.Identity()
	var fixed [3]bool
	for i := range fixed {
		a, b := idealBasis.E0[i], idealBasis.E1[i]
		fixed[i] = a.Lo.Sign() == 0 && a.Hi.Sign() == 0 && b.Lo.Sign() == 0 && b.Hi.Sign() == 0 &&
			VecComponent(basis.E0, i) == 0 && VecComponent(basis.E1, i) == 0
	}
	// The ideal sample is X(z, ρ, φ) = a3 + z·w + ρ·e(φ). radials[l] is e at
	// angular index l, which every ring shares; the pole's covers every angle
	// at once.
	radials := make([]proofbound.IvVec3, angular.Samples)
	for l := range angular.Samples {
		radials[l] = proofbound.IvVec3Add(proofbound.IvVec3Mul(idealBasis.E0, angular.CosIv[l]), proofbound.IvVec3Mul(idealBasis.E1, angular.SinIv[l]))
	}
	poleIv := proofbound.Interval(minusOneRat(), oneRat())
	poleRadial := proofbound.IvVec3Add(proofbound.IvVec3Mul(idealBasis.E0, poleIv), proofbound.IvVec3Mul(idealBasis.E1, poleIv))
	// Only the largest gap is published, so a component proven no larger than
	// one already read (ringGapWithin) needs no exact reading of its own.
	var radialTerms [][3]ringTerm
	if meridianSamples(loops) >= ringGapMinSamples {
		radialTerms = make([][3]ringTerm, angular.Samples)
		for l, radial := range radials {
			radialTerms[l] = ringTermsOf(radial)
		}
	}
	largest := 0.0
	size := ringVertices(loops, angular.Samples)
	vertices = make([]r3.Vec, 0, size)
	if keep {
		unplaced = make([]r3.Vec, 0, size)
	}
	for li := range loops {
		for si := range loops[li] {
			s := &loops[li][si]
			count := ringSize(s, angular.Samples)
			s.Ring = make([]int, count)
			axial := proofbound.IvVec3Add(idealBasis.A3, proofbound.IvVec3Mul(idealBasis.W, s.ZIv))
			localAxial := basis.A3.Add(basis.W.Scale(s.Z))
			var axisGap [3]float64
			var zeroAxial [3]bool
			for i, stationary := range fixed {
				if stationary {
					axisGap[i] = proofbound.IntervalFloatError(axial[i], VecComponent(localAxial, i))
				} else {
					zeroAxial[i] = axial[i].Lo.Sign() == 0 && axial[i].Hi.Sign() == 0
				}
			}
			filtered := radialTerms != nil && !s.OnAxis
			var axialTerms [3]ringTerm
			var rhoTerm ringTerm
			if filtered {
				axialTerms, rhoTerm = ringTermsOf(axial), ringTermOf(s.RhoIv)
			}
			// agent-docs/tessellation-design.md §9's ring-collapse detection, run
			// BEFORE and AFTER placement: a sample with ρ > 0 whose angular
			// vertices coincide is not an axis sample, and §12 forbids merging
			// it into a pole. Both stages are compared because either can
			// collapse a ring the other keeps apart.
			var prevLocal, prevPlaced r3.Vec
			var firstLocal, firstPlaced r3.Vec
			for l := range count {
				if err := budget.Step(); err != nil {
					return nil, nil, 0, 0, err
				}
				cos, sin := angular.Cos[l], angular.Sin[l]
				local := localAxial.Add(basis.E0.Scale(cos).Add(basis.E1.Scale(sin)).Scale(s.Rho))
				placed := xform.Apply(local)
				if !proofbound.FiniteVec(local) || !proofbound.FiniteVec(placed) {
					return nil, nil, 0, 0, fmt.Errorf(`%w: a revolve mesh vertex is not finite`, decaderr.ErrUnsupported)
				}
				radial := radials[l]
				if s.OnAxis {
					// A pole's single vertex stands for the ideal sample at
					// EVERY angle, so its enclosure must cover them all.
					radial = poleRadial
				}
				gaps := axisGap
				for i, stationary := range fixed {
					if !stationary {
						if filtered && ringGapWithin(axialTerms[i], radialTerms[l][i], rhoTerm, VecComponent(local, i), largest) {
							continue
						}
						product := proofbound.IntervalMul(radial[i], s.RhoIv)
						ideal := ringAxialSum(axial[i], product, zeroAxial[i])
						gaps[i] = proofbound.IntervalFloatError(ideal, VecComponent(local, i))
						if gaps[i] > largest {
							largest = gaps[i]
						}
					}
				}
				gapC := proofbound.Radius3D(max(gaps[0], gaps[1], gaps[2]))
				gapR := 0.0
				if !identityPlacement || local != placed {
					gapR = ExactRigidPointRound(xform, local, placed)
				}
				if proofbound.IsNonFinite(gapC) || proofbound.IsNonFinite(gapR) {
					return nil, nil, 0, 0, fmt.Errorf(`%w: a revolve mesh vertex states no bound on the rounding its own construction committed`, decaderr.ErrUnsupported)
				}
				deltaC = math.Max(deltaC, gapC)
				deltaR = math.Max(deltaR, gapR)
				if l == 0 {
					firstLocal, firstPlaced = local, placed
				} else if !s.OnAxis && (local == prevLocal || placed == prevPlaced) {
					return nil, nil, 0, 0, errRevolveRingCollapse
				}
				prevLocal, prevPlaced = local, placed
				s.Ring[l] = len(vertices)
				vertices = append(vertices, placed)
				if keep {
					unplaced = append(unplaced, local)
				}
			}
			// A full turn closes onto its own first vertex, so the wrap is the
			// one adjacent pair the walk above never compared.
			if full && !s.OnAxis && count > 1 && (prevLocal == firstLocal || prevPlaced == firstPlaced) {
				return nil, nil, 0, 0, errRevolveRingCollapse
			}
		}
	}
	return vertices, unplaced, deltaC, deltaR, nil
}

// ringSize is the number of vertices of s's ring: one on the axis.
func ringSize(s *RevMeridian, samples int) int {
	if s.OnAxis {
		return 1
	}
	return samples
}

// ringVertices is the number of vertices of all rings.
func ringVertices(loops [][]RevMeridian, samples int) int {
	count := 0
	for _, loop := range loops {
		for i := range loop {
			count += ringSize(&loop[i], samples)
		}
	}
	return count
}

func meridianSamples(loops [][]RevMeridian) int {
	count := 0
	for _, loop := range loops {
		count += len(loop)
	}
	return count
}

// ringAxialSum can return the owned product directly because its only
// caller reads the endpoints for IntervalFloatError.
func ringAxialSum(axial, product proofbound.RatInterval, zeroAxial bool) proofbound.RatInterval {
	if zeroAxial {
		return product
	}
	return proofbound.IntervalAdd(axial, product)
}

func oneRat() *big.Rat      { return big.NewRat(1, 1) }
func minusOneRat() *big.Rat { return big.NewRat(-1, 1) }

var errRevolveRingCollapse = fmt.Errorf(`%w: a revolve ring at a positive radius collapses onto itself at this angular count, and agent-docs/tessellation-design.md §9 forbids merging it into a pole; retry with a coarser tolerance`, decaderr.ErrUnsupported)
