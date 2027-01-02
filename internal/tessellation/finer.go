package tessellation

import "errors"

// finerTooLargeError marks a refusal that every finer chord repeats.
type finerTooLargeError struct{ error }

func (e finerTooLargeError) Unwrap() error { return e.error }

// FinerTooLarge marks err, a refusal of a mesh for its facet count at the chord asked for, as one every finer chord
// repeats: a finer chord never takes fewer facets. The message and what err matches stay as they are.
func FinerTooLarge(err error) error { return finerTooLargeError{err} }

// IsFinerTooLarge reports that err is marked by FinerTooLarge.
func IsFinerTooLarge(err error) bool {
	_, ok := errors.AsType[finerTooLargeError](err)
	return ok
}
