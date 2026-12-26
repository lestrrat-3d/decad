package tessellation

import "errors"

// ExpectedError marks a valid operand whose requested chording cannot prove
// its topology. The public error still unwraps to ErrDegenerate.
type ExpectedError struct {
	err error
	// AnyChord reports that the refusal holds at every chord tolerance, because
	// no curve's chording takes part in it.
	AnyChord bool
	// Limits names the loops whose chords are too coarse and the tolerance each
	// needs next. It is nil when the refusal does not tell the loops apart.
	Limits LoopLimits
	// Clearance reports that two parts of a section lie too close for this mesher, whatever surface the body states.
	Clearance bool
}

// IsClearanceRefusal reports that err holds a refusal of a section whose parts lie too close. A body that keeps the
// mesh of its ordinary Boolean result answers from that mesh.
func IsClearanceRefusal(err error) bool {
	var refusal *ExpectedError
	return errors.As(err, &refusal) && refusal.Clearance
}

// NewExpectedError wraps a chording refusal without changing its public cause.
func NewExpectedError(err error) *ExpectedError { return &ExpectedError{err: err} }

func (e *ExpectedError) Error() string { return e.err.Error() }
func (e *ExpectedError) Unwrap() error { return e.err }
