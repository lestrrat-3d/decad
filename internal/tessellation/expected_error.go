package tessellation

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
}

// NewExpectedError wraps a chording refusal without changing its public cause.
func NewExpectedError(err error) *ExpectedError { return &ExpectedError{err: err} }

func (e *ExpectedError) Error() string { return e.err.Error() }
func (e *ExpectedError) Unwrap() error { return e.err }
