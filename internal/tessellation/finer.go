package tessellation

import "errors"

// finerTooLarge marks a refusal that every finer chord repeats.
type finerTooLarge struct{ error }

func (e finerTooLarge) Unwrap() error { return e.error }

// FinerTooLarge marks err, a refusal of a mesh for its facet count at the chord asked for, as one every finer chord
// repeats: a finer chord never takes fewer facets. The message and what err matches stay as they are.
func FinerTooLarge(err error) error { return finerTooLarge{err} }

// IsFinerTooLarge reports that err is marked by FinerTooLarge.
func IsFinerTooLarge(err error) bool {
	_, ok := errors.AsType[finerTooLarge](err)
	return ok
}
