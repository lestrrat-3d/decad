package massmoment

import (
	"context"
	"fmt"
	"math/big"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/measurement"
	proofarith "github.com/lestrrat-3d/decad/internal/proof"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/units"
)

// AffineInertia forms the world inertia interval and mass interval of the
// image of the local solid under the exact linear map linear (its column k
// the world image of local axis k), with the image's own density. An affine
// map scales every volume element by |det linear|, so the image's mass is
// ρ·|det|·V and its centroidal second moment is |det|·M·S·Mᵀ with S the local
// one, both exact for the image whatever linear's departure from orthonormal.
// Its inertia is ρ·(trace(S′)·1 − S′) of that second moment S′. An exactly
// orthonormal map answers the rigid rotation's tensor exactly.
func AffineInertia(m Moments, linear [3][3]*big.Rat, density units.Value) ([3][3]proofbound.RatInterval, proofbound.RatInterval, error) {
	unit, err := UnitInertiaOf(m, linear)
	if err != nil {
		return [3][3]proofbound.RatInterval{}, proofbound.RatInterval{}, err
	}
	tensor, mass := unit.weigh(density)
	return tensor, mass, nil
}

// UnitInertia is a solid's volume and its world inertia about its centroid at density one. Mass and inertia are
// proportional to the density, so one of these answers for every density.
type UnitInertia struct {
	Volume proofbound.RatInterval
	Tensor [3][3]proofbound.RatInterval
}

func (u UnitInertia) weigh(density units.Value) ([3][3]proofbound.RatInterval, proofbound.RatInterval) {
	rho := new(big.Rat).Mul(proofarith.FloatRat(density.Mag()), proofarith.FloatRat(density.Unit().Factor()))
	out := u.Tensor
	for i := range out {
		for j := range out[i] {
			out[i][j] = proofbound.IntervalScale(out[i][j], rho)
		}
	}
	return out, proofbound.IntervalScale(u.Volume, rho)
}

// Properties publishes the mass and the inertia at density.
func (u UnitInertia) Properties(ctx context.Context, center measurement.VecMeasurement, density units.Value) (MassReadings, error) {
	tensor, mass := u.weigh(density)
	return Publish(ctx, center, mass, tensor)
}

// UnitInertiaOf is AffineInertia at density one.
func UnitInertiaOf(m Moments, linear [3][3]*big.Rat) (UnitInertia, error) {
	volume, first, second := m.Volume, m.First, m.Second
	if volume.Lo.Sign() <= 0 {
		return UnitInertia{}, fmt.Errorf("%w: volume interval does not prove positive volume", decaderr.ErrUnsupported)
	}
	var centroidal [3][3]proofbound.RatInterval
	for i := range 3 {
		for j := i; j < 3; j++ {
			shift, ok := proofbound.IntervalQuo(proofbound.IntervalMul(first[i], first[j]), volume)
			if !ok {
				return UnitInertia{}, fmt.Errorf("%w: volume interval does not prove positive volume", decaderr.ErrUnsupported)
			}
			centroidal[i][j] = proofbound.IntervalSub(second[i][j], shift)
			centroidal[j][i] = centroidal[i][j]
		}
	}
	det := Determinant(linear)
	det.Abs(det)
	world := RotateTensor(linear, centroidal)
	trace := proofbound.IntervalAdd(proofbound.IntervalAdd(world[0][0], world[1][1]), world[2][2])
	var out [3][3]proofbound.RatInterval
	for i := range 3 {
		for j := range 3 {
			if i == j {
				out[i][j] = proofbound.IntervalScale(proofbound.IntervalSub(trace, world[i][i]), det)
				continue
			}
			out[i][j] = proofbound.IntervalScale(world[i][j], new(big.Rat).Neg(det))
		}
	}
	return UnitInertia{Volume: proofbound.IntervalScale(volume, det), Tensor: out}, nil
}
