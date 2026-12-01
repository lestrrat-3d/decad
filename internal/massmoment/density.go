package massmoment

import (
	"fmt"

	"github.com/lestrrat-3d/decad/internal/decaderr"
	"github.com/lestrrat-3d/decad/internal/proofbound"
	"github.com/lestrrat-3d/units"
)

// CheckDensity refuses a density that no mass reading accepts: a value that is
// not a density is ErrUnitKind, a nonfinite one ErrNotFinite, a negative one
// ErrNegativeMagnitude and zero ErrDegenerate.
func CheckDensity(density units.Value) error {
	if density.Kind() != units.Density {
		return fmt.Errorf("%w: mass density is required", decaderr.ErrUnitKind)
	}
	if proofbound.IsNonFinite(density.Mag()) || proofbound.IsNonFinite(density.Unit().Factor()) {
		return fmt.Errorf("%w: density is not finite", decaderr.ErrNotFinite)
	}
	if density.Mag() < 0 {
		return fmt.Errorf("%w: density is negative", decaderr.ErrNegativeMagnitude)
	}
	if density.Mag() == 0 {
		return fmt.Errorf("%w: density is zero", decaderr.ErrDegenerate)
	}
	return nil
}
