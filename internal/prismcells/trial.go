package prismcells

import (
	"errors"

	"github.com/lestrrat-3d/decad/internal/decaderr"
)

// TrialDeclined reports whether err is an optional exact route's own refusal,
// such as a scene over the arrangement cap or a record the build does not take.
// The routes after it may still take the pair, so its caller reads such an error
// as a miss. A cancellation is never one.
func TrialDeclined(err error) bool {
	return errors.Is(err, decaderr.ErrUnsupported) || errors.Is(err, decaderr.ErrDegenerate) ||
		errors.Is(err, decaderr.ErrUnrecordableProfile)
}
